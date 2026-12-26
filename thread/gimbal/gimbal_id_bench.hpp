#pragma once

#include "prbs_isid.h"

#include <cstdint>

namespace thread::gimbal::id_bench {

enum class Axis : uint8_t {
    Yaw,
    Pitch,
};

enum class State : uint8_t {
    Idle,
    Armed,
    Starting,
    Running,
    Complete,
    Aborted,
    Fault,
};

enum class Fault : uint8_t {
    None,
    InvalidConfig,
    NotArmed,
    InvalidFeedback,
    DriveDisabled,
    RemoteStop,
    ModeChange,
    AxisLimit,
    UserAbort,
    ArmTimeout,
    SendFailure,
    LogOverflow,
    StepTimeout,
    InternalAbort,
};

struct Measurement {
    float angle_deg = 0.0f;
    float gyro_rad_s = 0.0f;
    float encoder_deg = 0.0f;
    float gravity_nm = 0.0f;
    bool valid = false;
    bool drive_enabled = false;
};

struct Command {
    float torque_nm = 0.0f;
    float base_nm = 0.0f;
    float prbs_nm = 0.0f;
    bool active = false;
};

struct Report {
    State state = State::Idle;
    Fault fault = Fault::None;
    bool valid = false;
    uint16_t run_count = 0;
    float j_kg_m2 = 0.0f;
    float b_nm_s_rad = 0.0f;
    float coulomb_nm = 0.0f;
    float bias_nm = 0.0f;
    float vaf_percent = 0.0f;
    float frf_match_err_pct = -1.0f;
    float coherence_mean = 0.0f;
    float gyro_scale = 0.0f;
    float gyro_corr = 0.0f;
    uint8_t fail_reason = 0;
    uint8_t saturation_pct = 0;
};

const char *StateName(State state);
const char *FaultName(Fault fault);

class Controller final {
public:
    bool Init(Axis axis, float torque_limit_nm);
    bool Arm();
    bool Start(const Measurement &measurement, float dt_s);
    Command Apply(float base_torque_nm, const Measurement &measurement, float dt_s);
    void Update(float wire_torque_nm, const Measurement &measurement, float dt_s);
    void Abort(Fault fault);
    bool Reset();
    void OnSendFailure();

    State GetState() const { return state_; }
    Fault GetFault() const { return fault_; }
    Axis GetAxis() const { return axis_; }
    bool IsArmed() const { return state_ == State::Armed; }
    bool IsActive() const { return state_ == State::Starting || state_ == State::Running; }
    bool HoldsZero() const;
    bool IsLocked() const { return state_ != State::Idle; }
    Report GetReport() const;

private:
    bool ValidMeasurement(const Measurement &measurement) const;
    void SyncReport();

    Axis axis_ = Axis::Pitch;
    State state_ = State::Idle;
    Fault fault_ = Fault::None;
    PrbsIsidConfig config_ {};
    PrbsIsid impl_ {};
    Report report_ {};
    uint16_t initial_run_count_ = 0;
    float start_wait_s_ = 0.0f;
    Command last_command_ {};
    bool initialized_ = false;
    bool saw_active_ = false;
};

} // namespace thread::gimbal::id_bench
