#include "gimbal_id_bench.hpp"

#include <cmath>

namespace thread::gimbal::id_bench {

namespace {
constexpr float kStartTimeoutS = 5.0f;
}

const char *StateName(State state)
{
    switch (state) {
    case State::Idle: return "idle";
    case State::Armed: return "armed";
    case State::Starting: return "starting";
    case State::Running: return "running";
    case State::Complete: return "complete";
    case State::Aborted: return "aborted";
    case State::Fault: return "fault";
    }
    return "unknown";
}

const char *FaultName(Fault fault)
{
    switch (fault) {
    case Fault::None: return "none";
    case Fault::InvalidConfig: return "invalid-config";
    case Fault::NotArmed: return "not-armed";
    case Fault::InvalidFeedback: return "invalid-feedback";
    case Fault::DriveDisabled: return "drive-disabled";
    case Fault::RemoteStop: return "remote-stop";
    case Fault::ModeChange: return "mode-change";
    case Fault::AxisLimit: return "axis-limit";
    case Fault::UserAbort: return "user-abort";
    case Fault::ArmTimeout: return "arm-timeout";
    case Fault::SendFailure: return "send-failure";
    case Fault::LogOverflow: return "log-overflow";
    case Fault::StepTimeout: return "step-timeout";
    case Fault::InternalAbort: return "internal-abort";
    }
    return "unknown";
}

bool Controller::Init(Axis axis, float torque_limit_nm)
{
    if (!std::isfinite(torque_limit_nm) || torque_limit_nm <= 0.0f) {
        state_ = State::Fault;
        fault_ = Fault::InvalidConfig;
        return false;
    }

    axis_ = axis;
    config_ = axis == Axis::Pitch ? prbs_isid_default_pitch_config()
                                  : prbs_isid_default_yaw_config();
    config_.torque_limit_nm = torque_limit_nm;
    config_.loop_reaction_reserve_nm = 0.3f * torque_limit_nm;
    config_.prbs_amp_max_nm = fminf(0.7f, 0.35f * torque_limit_nm);
    config_.prbs_amp_min_nm = fminf(0.1f, 0.5f * config_.prbs_amp_max_nm);
    config_.start_min_deg = -8.0f;
    config_.start_max_deg = 8.0f;
    config_.abort_min_deg = -16.5f;
    config_.abort_max_deg = 16.5f;
    config_.yaw_travel_max_deg = 30.0f;
    config_.arm_rate_max_rad_s = 0.5f;
    config_.abort_rate_max_rad_s = 3.0f;
    config_.arm_hold_cycles = 200U;
    config_.j_min_kg_m2 = 0.005f;
    config_.j_max_kg_m2 = 0.150f;
    config_.b_min_nm_s_rad = 0.005f;
    config_.b_max_nm_s_rad = 2.0f;
    config_.coherence_min = 0.50f;
    config_.sat_frac_max = 0.05f;
    config_.min_fit_windows = 100U;
    config_.vaf_min_percent = 80.0f;

    initialized_ = prbs_isid_init(&impl_, &config_) != 0;
    if (!initialized_) {
        state_ = State::Fault;
        fault_ = Fault::InvalidConfig;
        return false;
    }
    prbs_isid_set_enable(&impl_, 0U);
    state_ = State::Idle;
    fault_ = Fault::None;
    report_ = {};
    report_.state = state_;
    report_.fault = fault_;
    last_command_ = {};
    start_wait_s_ = 0.0f;
    saw_active_ = false;
    return true;
}

bool Controller::Arm()
{
    if (!initialized_ || state_ != State::Idle) {
        return false;
    }
    state_ = State::Armed;
    fault_ = Fault::None;
    return true;
}

bool Controller::Start(const Measurement &measurement, float dt_s)
{
    if (state_ != State::Armed || !ValidMeasurement(measurement) ||
        !std::isfinite(dt_s) || dt_s <= 0.0f || dt_s > config_.max_step_s ||
        fabsf(measurement.gyro_rad_s) > config_.arm_rate_max_rad_s) {
        return false;
    }
    if (!prbs_isid_init(&impl_, &config_)) {
        state_ = State::Fault;
        fault_ = Fault::InvalidConfig;
        return false;
    }
    initial_run_count_ = impl_.run_count;
    start_wait_s_ = 0.0f;
    saw_active_ = false;
    state_ = State::Starting;
    prbs_isid_set_enable(&impl_, 1U);
    last_command_ = {};
    last_command_.active = true;
    return true;
}

Command Controller::Apply(float base_torque_nm, const Measurement &measurement, float dt_s)
{
    last_command_ = {};
    last_command_.base_nm = base_torque_nm;
    if (HoldsZero()) {
        return last_command_;
    }
    if (state_ != State::Starting && state_ != State::Running) {
        last_command_.torque_nm = base_torque_nm;
        return last_command_;
    }
    if (!ValidMeasurement(measurement) || !std::isfinite(base_torque_nm) ||
        !std::isfinite(dt_s) || dt_s <= 0.0f || dt_s > config_.max_step_s) {
        Abort(Fault::InvalidFeedback);
        last_command_.torque_nm = 0.0f;
        return last_command_;
    }

    last_command_.torque_nm =
        prbs_isid_apply(&impl_, base_torque_nm, measurement.angle_deg,
                        measurement.gravity_nm);
    if (state_ == State::Running && prbs_isid_active(&impl_) == 0) {
        Abort(Fault::InternalAbort);
        return last_command_;
    }
    last_command_.prbs_nm = last_command_.torque_nm - base_torque_nm;
    last_command_.active = true;
    return last_command_;
}

void Controller::Update(float wire_torque_nm, const Measurement &measurement, float dt_s)
{
    if (state_ != State::Starting && state_ != State::Running) {
        return;
    }
    if (!ValidMeasurement(measurement) || !std::isfinite(wire_torque_nm) ||
        !std::isfinite(dt_s) || dt_s <= 0.0f || dt_s > config_.max_step_s) {
        Abort(Fault::InvalidFeedback);
        return;
    }

    if (state_ == State::Starting) {
        start_wait_s_ += dt_s;
        if (start_wait_s_ > kStartTimeoutS) {
            Abort(Fault::ArmTimeout);
            return;
        }
    }

    const bool expected_running = state_ == State::Running;
    prbs_isid_update(&impl_, wire_torque_nm, measurement.gyro_rad_s,
                     measurement.encoder_deg, dt_s);
    const bool now_active = prbs_isid_active(&impl_) != 0;

    if (now_active) {
        saw_active_ = true;
        state_ = State::Running;
    } else if (impl_.run_count != initial_run_count_) {
        SyncReport();
        state_ = State::Complete;
        fault_ = Fault::None;
        prbs_isid_set_enable(&impl_, 0U);
    } else if (expected_running) {
        Abort(Fault::InternalAbort);
    }
}

void Controller::Abort(Fault fault)
{
    if (initialized_) {
        prbs_isid_abort(&impl_);
        prbs_isid_set_enable(&impl_, 0U);
    }
    fault_ = fault;
    state_ = State::Aborted;
    last_command_ = {};
}

bool Controller::Reset()
{
    if (!initialized_ && !Init(axis_, config_.torque_limit_nm)) {
        return false;
    }
    if (!prbs_isid_init(&impl_, &config_)) {
        state_ = State::Fault;
        fault_ = Fault::InvalidConfig;
        return false;
    }
    prbs_isid_set_enable(&impl_, 0U);
    state_ = State::Idle;
    fault_ = Fault::None;
    report_ = {};
    report_.state = state_;
    report_.fault = fault_;
    last_command_ = {};
    start_wait_s_ = 0.0f;
    saw_active_ = false;
    return true;
}

void Controller::OnSendFailure()
{
    Abort(Fault::SendFailure);
}

bool Controller::HoldsZero() const
{
    return state_ == State::Complete || state_ == State::Aborted ||
           state_ == State::Fault;
}

Report Controller::GetReport() const
{
    Report report = report_;
    report.state = state_;
    report.fault = fault_;
    report.valid = impl_.valid != 0U;
    report.run_count = impl_.run_count;
    report.j_kg_m2 = impl_.j_kg_m2;
    report.b_nm_s_rad = impl_.b_nm_s_rad;
    report.coulomb_nm = impl_.coulomb_nm;
    report.bias_nm = impl_.bias_nm;
    report.vaf_percent = impl_.vaf_percent;
    report.frf_match_err_pct = impl_.frf_match_err_pct;
    report.coherence_mean = impl_.nonparam_coherence_mean;
    report.gyro_scale = impl_.gyro_scale;
    report.gyro_corr = impl_.gyro_corr;
    report.fail_reason = impl_.fail_reason;
    report.saturation_pct = impl_.sat_pct;
    return report;
}

bool Controller::ValidMeasurement(const Measurement &measurement) const
{
    return measurement.valid && measurement.drive_enabled &&
           std::isfinite(measurement.angle_deg) &&
           std::isfinite(measurement.gyro_rad_s) &&
           std::isfinite(measurement.encoder_deg) &&
           std::isfinite(measurement.gravity_nm);
}

void Controller::SyncReport()
{
    report_ = GetReport();
}

} // namespace thread::gimbal::id_bench
