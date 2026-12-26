/**
 * @file trd_gimbal.cpp
 * @author Rookie002-start
 * @brief 云台控制线程：双轴 LQR+ESO，1 ms 周期输出 DM 控制帧
 * @version 0.2
 * @date 2026-09-16
 *
 * @copyright Copyright (c) 2026
 */

#pragma message "Compiling Thread/Gimbal"

#include "from_head.hpp"
#include "gimbal_to.hpp"
#include "thread.hpp"
#include "Init_entry.hpp"
#include "trd_gimbal.hpp"
#include "can.hpp"
#include "lpf.hpp"
#include "notch.hpp"
#include "vofa.hpp"
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
#include "dbg.hpp"
#include "gimbal_id_bench.hpp"
#include <zephyr/sys/atomic.h>
#endif
#if defined(CONFIG_TRD_REFEREE)
#include "referee_to.hpp"
#endif
#if defined(CONFIG_WDT_SUPERVISOR)
#include "health.hpp"
#endif

#include <algorithm>
#include <errno.h>
#include <math.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/time_units.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(gimbal, LOG_LEVEL_INF);

namespace thread::gimbal {

using namespace instance::gimbal;

// ==================== 结构体与枚举 ====================
enum class FbSource : uint8_t { Encoder, Imu };
struct Feedback {
    float ang   = 0.0f;
    float omega = 0.0f;
    bool  valid = false;
};

struct AxisState {
    bool     enabled_prev  = false;
    bool     fb_valid_prev = false;
    bool     stop_prev     = false;
    bool     lost_prev     = false;
    DmErrorStatus err_prev = DmErrorStatus::Disable;
    uint32_t disable_ticks = 0;
    alg::filter::LowPassFilter omega_lpf {};
};

struct LqrTuning {
    float j;                 // kg·m²
    float b;                 // N·m·s/rad
    float tauCoulomb;        // N·m
    float coulombSmooth;     // rad/s
    float kTheta;            // N·m/rad
    float kOmega;            // N·m·s/rad
    float kI;                // N·m/(rad·s)
    float intLimit;          // rad·s
    float esoBandwidth;      // rad/s
    float esoCompGain;
    float esoCompLimit;      // N·m
    float esoBlendOmegaFull; // rad/s
    float esoBlendOmegaOff;  // rad/s
    float esoBlendErrorFull; // rad
    float esoBlendErrorOff;  // rad
    float esoBlendLpfHz;     // Hz
    bool  notchEnable;
    float notchCenterHz;     // Hz
    float notchQ;
    float notchDepthDb;      // dB
};

struct AutoAimState {
    bool  enabled  = false;
    bool  off_edge = false;
    float yaw_angle = 0.0f;
    float yaw_omega = 0.0f;
    float yaw_accl  = 0.0f;
    float pitch_angle = 0.0f;
    float pitch_omega = 0.0f;
    float pitch_accl  = 0.0f;
};

struct AimFeedforward {
    float omega = 0.0f;
    float alpha = 0.0f;
};

struct TargetState {
    float yaw_cmd    = 0.0f;
    float pitch_cmd  = 0.0f;
    float yaw_target = 0.0f;
    float pitch_target = 0.0f;
    float yaw_stick_omega_ff = 0.0f;
};

struct AxisOutput {
    float torque = 0.0f;
    float tau_base = 0.0f;
    float tau_prbs = 0.0f;
    float tau_wire = 0.0f;
    bool queued = false;
    alg::lqr_eso::Output lqr {};
};

struct CommandState {
    topic::from_head::Message msg {};
    bool online_prev = false;
    bool auto_aim_prev = false;
};

struct ImuStateCache {
    topic::from_head::Message msg {};
    uint32_t last_ms = 0;
    bool valid_prev[2] = { false, false };
};

struct RxState {
    volatile uint32_t yaw_ms = 0;
    volatile uint32_t pitch_ms = 0;
    volatile uint32_t yaw_cycles = 0;
    volatile uint32_t pitch_cycles = 0;
    volatile uint32_t yaw_seq = 0;
    volatile uint32_t pitch_seq = 0;
};

struct ChassisYawFeedforward {
    float rate = 0.0f;
    float torque = 0.0f;
    alg::filter::LowPassFilter rate_lpf {};
};

struct LoopState {
    uint32_t vofa_div = 0;
    uint32_t iters = 0;
    uint32_t overruns = 0;
    uint32_t body_max = 0;
    uint32_t last_ms = 0;
};

#if defined(CONFIG_LATENCY_TRACE)
struct LatencyTraceState {
    bool     seen = false;
    uint8_t  last_seq = 0;
    bool     pending = false;
    uint8_t  seq = 0;
    uint32_t rx_cycles = 0;
    uint32_t yaw_us = 0;
    uint32_t pitch_us = 0;
    bool     yaw_done = false;
    bool     pitch_done = false;
};
#endif

// ==================== 周期与机械参数 ====================
static constexpr uint32_t kPeriodMs = 1;
static constexpr float    kDt      = static_cast<float>(kPeriodMs) / 1000.0f;
static constexpr float kPi = 3.14159265f;
static constexpr float k2Pi = 2.0f * kPi;
static constexpr float kRadToDeg = 180.0f / kPi;

static constexpr float kPitchMin    = -0.300f;
static constexpr float kPitchMax    =  0.300f;
static constexpr float kJointRatio  = 1.0f;
static constexpr float kMotorVmax   = 30.0f;
static constexpr float kMotorTmax   = 10.0f;
static constexpr float kTorqueLimit = 6.0f;
static_assert(kTorqueLimit <= kMotorTmax, "torque limit exceeds motor TMAX");
static constexpr float kMaxOmegaRef = kMotorVmax / kJointRatio;
static constexpr uint32_t kEnableResendTicks = 200;
static constexpr uint32_t kLostTimeoutMs = 50;
static constexpr uint32_t kImuTimeoutMs = 20;
static constexpr uint8_t  kTxPerTickMax = 8;
static constexpr uint32_t kDropLogPeriod = 1000;
static constexpr uint32_t kVofaDiv = 5;

// ==================== 方向与反馈源 ====================
static constexpr int8_t kYawAutoSign    = -1;
static constexpr int8_t kPitchAutoSign  = +1;
static constexpr int8_t kYawMotorSign   = +1;
// 枪管与底盘正前方对齐时的电机读数，对应 infantry_node 的 yaw_zero_rad。
static constexpr float kYawZeroRad = -0.855f;
static constexpr int8_t kPitchMotorSign = -1;
#if CONFIG_TRD_GIMBAL_FB_IMU
static constexpr int8_t kYawImuSign     = -1;
static constexpr int8_t kPitchImuSign   = +1;
#endif

static constexpr FbSource kYawPosFb    = FbSource::Imu;
static constexpr FbSource kYawRateFb   = FbSource::Imu;
static constexpr FbSource kPitchPosFb  = FbSource::Imu;
static constexpr FbSource kPitchRateFb = FbSource::Imu;

#if !CONFIG_TRD_GIMBAL_FB_IMU
static_assert(kYawPosFb == FbSource::Encoder && kYawRateFb == FbSource::Encoder &&
              kPitchPosFb == FbSource::Encoder && kPitchRateFb == FbSource::Encoder,
              "IMU feedback selected without CONFIG_TRD_GIMBAL_FB_IMU");
#endif

// ==================== LQR+ESO 参数 ====================
// 双轴控制结构相同，参数独立整定。
static constexpr LqrTuning kYawLqr {
    .j = 0.040f,
    .b = 0.04f,
    .tauCoulomb = 0.0f,
    .coulombSmooth = 0.03f,
    .kTheta = 24.0f,
    .kOmega = 1.8f,
    .kI = 0.0f,
    .intLimit = 0.4f,
    .esoBandwidth = 30.0f,
    .esoCompGain = 0.3f,
    .esoCompLimit = 1.0f,
    .esoBlendOmegaFull = 0.20f,
    .esoBlendOmegaOff = 0.80f,
    .esoBlendErrorFull = 0.01f,
    .esoBlendErrorOff = 0.05f,
    .esoBlendLpfHz = 20.0f,
    .notchEnable = true,
    .notchCenterHz = 9.0f,
    .notchQ = 4.5f,
    .notchDepthDb = 6.0f,
};

static constexpr LqrTuning kPitchLqr {
    .j = 0.029841888f,
    .b = 0.035f,
    .tauCoulomb = 0.0f,
    .coulombSmooth = 0.03f,
    .kTheta = 27.0f,
    .kOmega = 1.5f,
    .kI = 10.0f,
    .intLimit = 0.05f,
    .esoBandwidth = 20.0f,
    .esoCompGain = 1.0f,
    .esoCompLimit = 0.2f,
    .esoBlendOmegaFull = 0.20f,
    .esoBlendOmegaOff = 0.80f,
    .esoBlendErrorFull = 0.01f,
    .esoBlendErrorOff = 0.05f,
    .esoBlendLpfHz = 20.0f,
    .notchEnable = false,
    .notchCenterHz = 8.5f,
    .notchQ = 5.0f,
    .notchDepthDb = 6.0f,
};

// ==================== 反馈滤波 ====================
static constexpr float kYawOmegaLpfHz = 100.0f;
static constexpr float kPitchOmegaLpfHz = 0.0f;

// ==================== 前馈参数 ====================
// 双轴前馈诊断开关；关闭后仅保留 LQR、ESO 和反馈闭环。
static constexpr bool kYawFeedforwardEnable = true;
static constexpr bool kPitchFeedforwardEnable = true;
static constexpr float kYawChassisRateFfGain =
    (kYawPosFb == FbSource::Imu && kYawRateFb == FbSource::Encoder) ? -1.0f : 0.0f;
static constexpr float kYawChassisTorqueFfGain = 0.0f;
static constexpr float kYawChassisRateLpfHz = 50.0f;

static constexpr float kYawSensitivity = 0.008f;
static constexpr float kYawStickRateFfGain = 0.0f;
static constexpr float kYawStickRateGain = kYawStickRateFfGain * kYawSensitivity / kDt;

static constexpr float kAimYawOmegaFfGain = 1.0f;
static constexpr float kAimYawAlphaFfGain = 0.5f;
static constexpr float kAimPitchOmegaFfGain = 1.0f;
static constexpr float kAimPitchAlphaFfGain = 0.7f;

static constexpr float kPitchAimAlphaLpfHz = 50.0f;
static constexpr bool  kPitchAimAlphaNotchEnable = false;
static constexpr float kPitchAimAlphaNotchCenterHz = 12.0f;
static constexpr float kPitchAimAlphaNotchQ = 3.0f;
static constexpr float kPitchAimAlphaNotchDepthDb = 8.0f;

static constexpr float kPitchGravGain = -0.785f;
static constexpr float kPitchGravCos =  1.277f;
static constexpr float kPitchGravSin = -0.122f;

// 默认导出 yaw 自瞄诊断。
static constexpr bool kVofaYawPublish = true;

// ==================== 运行状态 ====================
static Thread<2048> thread_ {};
static Can can3 {};
static AxisState g_yaw_state {};
static AxisState g_pitch_state {};
static TargetState g_target {};
static AutoAimState g_auto_aim {};
static AimFeedforward g_yaw_aim_ff {};
static AimFeedforward g_pitch_aim_ff {};
static AxisOutput g_yaw_output {};
static AxisOutput g_pitch_output {};
static bool gimbal_stop = false;

static CommandState g_command {};
static ImuStateCache g_imu_cache {};
static RxState g_rx {};
static LoopState g_loop {};
static uint32_t g_gimbal_version = 0;
static uint32_t g_drop = 0;
static uint32_t g_tx_fail = 0;

#if defined(CONFIG_LATENCY_TRACE)
static LatencyTraceState g_trace {};
#endif

static ChassisYawFeedforward g_chassis_yaw {};
static alg::filter::LowPassFilter g_pitch_aim_alpha_lpf {};
static alg::filter::NotchFilter g_pitch_aim_alpha_notch {};

#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
namespace idb = thread::gimbal::id_bench;

enum class IdShellAction : uint8_t {
    None,
    Arm,
    Start,
    Abort,
    Reset,
};

static idb::Controller g_id_bench {};
static atomic_t g_id_shell_action;
static atomic_t g_id_tx_done;
static atomic_t g_id_tx_error;
static alg::lqr_eso::Config g_id_yaw_config {};
static alg::lqr_eso::Config g_id_pitch_config {};
static bool g_id_controller_saved = false;
static bool g_id_target_locked = false;
static bool g_id_targets_valid = false;
static float g_id_yaw_hold = 0.0f;
static float g_id_pitch_hold = 0.0f;
static uint32_t g_id_last_tx_done = 0;
static uint32_t g_id_tx_idle_ticks = 0;
static uint32_t g_id_log_start_ms = 0;
static uint32_t g_id_last_drop = 0;
static int64_t g_id_armed_at_ms = 0;

static constexpr float kIdTorqueLimit =
    static_cast<float>(CONFIG_GIMBAL_ID_TORQUE_LIMIT_MNM) * 0.001f;
static constexpr uint32_t kIdArmTimeoutMs = 10000U;

static bool IdAxisIsYaw()
{
#if defined(CONFIG_GIMBAL_ID_AXIS_YAW)
    return true;
#else
    return false;
#endif
}

static bool IdTargetsLocked()
{
    return g_id_target_locked && g_id_bench.IsLocked();
}
#else
static bool IdTargetsLocked()
{
    return false;
}
#endif

// ==================== 工具函数 ====================
static float NormalizeAngle(float angle)
{
    angle = fmodf(angle, k2Pi);
    if (angle > kPi) {
        angle -= k2Pi;
    }
    if (angle < -kPi) {
        angle += k2Pi;
    }
    return angle;
}

static float RdFloat(const uint8_t *data)
{
    float value {};
    memcpy(&value, data, sizeof value);
    return value;
}

static const char *FbName(FbSource source)
{
    return source == FbSource::Imu ? "IMU" : "ENC";
}

/// pitch 重力前馈（关节系 N·m，抬头为正）
static float PitchGravityFeedforward(float angle)
{
    return kPitchGravGain *
           (kPitchGravCos * cosf(angle) + kPitchGravSin * sinf(angle));
}

/// 读取上板指令；链路失效时停机并清除速率前馈。
static void ReadCommand()
{
    auto &msg = g_command.msg;
    g_auto_aim.off_edge = false;

    if (zbus_chan_read(&pub_from_head, &msg, K_NO_WAIT) != 0) {
        return;
    }

    const bool head_alive = msg.online;
    const bool remote_ok = inter_cmd::CommLinkOk(msg.comm);
    const bool cmd_ok     = head_alive && remote_ok;

    if (!cmd_ok) {
        if (g_command.online_prev) {
            LOG_WRN("gimbal command lost (head=%u link=%u flags=0x%02x) -> stop, torque 0",
                    head_alive ? 1u : 0u, remote_ok ? 1u : 0u,
                    static_cast<unsigned>(msg.comm.flags));
        }
        gimbal_stop = true;
        g_target.yaw_stick_omega_ff = 0.0f;
        g_command.online_prev = false;
        return;
    }

    if (!g_command.online_prev) {
        LOG_INF("gimbal command online");
        g_command.online_prev = true;
    }

    const bool stop_now =
        (static_cast<inter_cmd::SpinMode>(msg.comm.chassis_spin) == inter_cmd::SpinMode::Stop);
    if (stop_now != gimbal_stop) {
        LOG_INF("gimbal stop %s (torque 0, still enabled)", stop_now ? "ON" : "OFF");
    }
    gimbal_stop = stop_now;

    g_auto_aim.enabled =
        (msg.comm.Switch.AutoAim != 0u) && inter_cmd::CommVisionOk(msg.comm);
    g_auto_aim.yaw_angle = kYawAutoSign * RdFloat(msg.autoaim.yaw_angle);
    g_auto_aim.yaw_omega = kYawAutoSign * RdFloat(msg.autoaim.yaw_omega);
    g_auto_aim.yaw_accl = kYawAutoSign * RdFloat(msg.autoaim.yaw_accl);
    g_auto_aim.pitch_angle = kPitchAutoSign * RdFloat(msg.autoaim.pitch_angle);
    g_auto_aim.pitch_omega = kPitchAutoSign * RdFloat(msg.autoaim.pitch_omega);
    g_auto_aim.pitch_accl = kPitchAutoSign * RdFloat(msg.autoaim.pitch_accl);

    const bool auto_aim_now = g_auto_aim.enabled;
    g_auto_aim.off_edge = g_command.auto_aim_prev && !auto_aim_now;
    g_command.auto_aim_prev = auto_aim_now;

#if defined(CONFIG_LATENCY_TRACE)
    const uint8_t trace_seq = inter_cmd::CommTraceSeq(msg.comm);
    if (auto_aim_now && msg.trace_rx_cycles != 0u &&
        (!g_trace.seen || trace_seq != g_trace.last_seq)) {
        g_trace.seen = true;
        g_trace.last_seq = trace_seq;
        g_trace.seq = trace_seq;
        g_trace.rx_cycles = msg.trace_rx_cycles;
        g_trace.pending = true;
        g_trace.yaw_done = false;
        g_trace.pitch_done = false;
    } else if (!auto_aim_now) {
        g_trace.pending = false;
    }
#endif

    if (!IdTargetsLocked()) {
        if (auto_aim_now) {
            g_target.yaw_stick_omega_ff = 0.0f;
        } else {
            g_target.yaw_cmd += msg.comm.yaw_angle * kYawSensitivity;
            g_target.yaw_stick_omega_ff = msg.comm.yaw_angle * kYawStickRateGain;
            g_target.pitch_cmd = msg.comm.pitch_angle;
            g_target.pitch_cmd *= g_target.pitch_cmd < 0.0f ? -kPitchMin : kPitchMax;
            g_target.pitch_cmd = -g_target.pitch_cmd;
        }
    } else {
        g_target.yaw_stick_omega_ff = 0.0f;
    }
}

/// 由指令生成位置目标；yaw 为累计角，pitch 为绝对角。
static void UpdateTarget()
{
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
    if (IdTargetsLocked() && g_id_targets_valid) {
        g_target.yaw_target = g_id_yaw_hold;
        g_target.pitch_target = g_id_pitch_hold;
        g_target.yaw_stick_omega_ff = 0.0f;
        return;
    }
#endif
    if (g_auto_aim.enabled) {
        g_target.yaw_target = g_auto_aim.yaw_angle;
        g_target.pitch_target =
            std::clamp(g_auto_aim.pitch_angle, kPitchMin, kPitchMax);
    } else {
        g_target.yaw_target = g_target.yaw_cmd;
        g_target.pitch_target =
            std::clamp(g_target.pitch_cmd, kPitchMin, kPitchMax);
    }
}

// ==================== 角度反馈 ====================

#if CONFIG_TRD_GIMBAL_FB_IMU
/// 读取上板 IMU；帧超时或上板 IMU 失效时返回无效反馈。
static Feedback ReadImuFeedback(bool yaw_axis)
{
    auto &msg = g_imu_cache.msg;

    if (zbus_chan_read(&pub_from_head, &msg, K_NO_WAIT) == 0) {
        const bool ok = msg.online && inter_cmd::CommImuOk(msg.comm) &&
                        (msg.age_ms <= kImuTimeoutMs);
        g_imu_cache.last_ms = ok ? k_uptime_get_32() : 0u;
    }

    Feedback fb {};
    if (yaw_axis) {
        // 累计偏航可跨圈，不绕回；角速度取同一帧的陀螺 z 轴（上板已填到 yaw_omega）
        fb.ang   = kYawImuSign * RdFloat(msg.imu.total_yaw_angle);
        fb.omega = kYawImuSign * RdFloat(msg.imu.yaw_omega);
    } else {
        fb.ang   = kPitchImuSign * RdFloat(msg.imu.pitch_angle);
        fb.omega = kPitchImuSign * RdFloat(msg.imu.pitch_omega);
    }
    fb.valid = (g_imu_cache.last_ms != 0u) &&
               ((k_uptime_get_32() - g_imu_cache.last_ms) <= kImuTimeoutMs);

    const uint8_t idx = yaw_axis ? 0u : 1u;
    if (fb.valid != g_imu_cache.valid_prev[idx]) {
        g_imu_cache.valid_prev[idx] = fb.valid;
        LOG_INF("gimbal %s IMU feedback (upper board) %s",
                yaw_axis ? "yaw" : "pitch", fb.valid ? "online" : "STALE");
    }
    return fb;
}
#endif

/// 未启用 IMU 配置时返回空反馈。
static Feedback ReadImuFeedbackOrNone(bool yaw_axis)
{
#if CONFIG_TRD_GIMBAL_FB_IMU
    return ReadImuFeedback(yaw_axis);
#else
    (void)yaw_axis;
    return Feedback {};
#endif
}

/// 按配置选择 IMU 或编码器反馈，并统一到物理坐标系。
static Feedback ReadFeedback(const DmMotor::Snapshot &snap, const Feedback &imu_fb, bool yaw_axis)
{
    const FbSource pos_src  = yaw_axis ? kYawPosFb   : kPitchPosFb;
    const FbSource rate_src = yaw_axis ? kYawRateFb  : kPitchRateFb;
    const int8_t   sign     = yaw_axis ? kYawMotorSign : kPitchMotorSign;

    Feedback fb {};
    fb.ang   = (pos_src == FbSource::Imu)
                   ? imu_fb.ang
                   : static_cast<float>(sign) * snap.radian / kJointRatio;
    fb.omega = (rate_src == FbSource::Imu)
                   ? imu_fb.omega
                   : static_cast<float>(sign) * snap.omega / kJointRatio;
    fb.valid = (pos_src == FbSource::Imu || rate_src == FbSource::Imu) ? imu_fb.valid : true;
    return fb;
}

/// 估计底盘 yaw 角速度：世界系陀螺角速度减关节角速度。
static void UpdateChassisYawRate(const Feedback &yaw_imu_fb,
                                 const DmMotor::Snapshot &yaw_snap,
                                 bool yaw_lost)
{
    const bool ok = yaw_imu_fb.valid && !yaw_lost &&
                    (yaw_snap.err == DmErrorStatus::Enable);
    if (!ok) {
        g_chassis_yaw.rate = 0.0f;
        g_chassis_yaw.rate_lpf.Reset(0.0f);
        return;
    }

    const float omega_joint =
        static_cast<float>(kYawMotorSign) * yaw_snap.omega / kJointRatio;
    g_chassis_yaw.rate =
        g_chassis_yaw.rate_lpf.Update(yaw_imu_fb.omega - omega_joint);
}

// ==================== CAN 发送 ====================

static bool QueueFrame(Axis &axis, bool cmd)
{
    topic::to_can_tx::Message msg {};
    msg.tx_id = axis.motor.GetTxId();

    if (cmd) {
        axis.motor.PackCmdFrame(msg.data, DmMotor::Cmd::Enable);
    } else {
        axis.motor.PackCtrlFrame(msg.data);
    }

    if (k_msgq_put(gimbal_tx, &msg, K_NO_WAIT) != 0) {
        if ((++g_drop % kDropLogPeriod) == 1u) {
            LOG_WRN("gimbal tx queue full: %u frames dropped",
                    static_cast<unsigned>(g_drop));
        }
        return false;
    }
    return true;
}

/// 发送一帧使能命令。
static void RequestEnable(Axis &axis)
{
    (void)QueueFrame(axis, true);
}

#if defined(CONFIG_LATENCY_TRACE)
/// 在真正调用云台电机 CAN 发送前记录本轴本地耗时分母。
static void TraceBeforeMotorSend(uint16_t tx_id)
{
    if (!g_trace.pending) {
        return;
    }

    const uint32_t elapsed =
        k_cyc_to_us_floor32(k_cycle_get_32() - g_trace.rx_cycles);
    if (tx_id == kYawCanId && !g_trace.yaw_done) {
        g_trace.yaw_us = elapsed;
        g_trace.yaw_done = true;
    } else if (tx_id == kPitchCanId && !g_trace.pitch_done) {
        g_trace.pitch_us = elapsed;
        g_trace.pitch_done = true;
    }

    if (g_trace.yaw_done && g_trace.pitch_done) {
        inter_cmd::TraceState trace{};
        trace.seq        = g_trace.seq;
        trace.valid_mask = static_cast<uint8_t>(inter_cmd::kTraceValidYaw |
                                                inter_cmd::kTraceValidPitch);
        trace.yaw_us     = g_trace.yaw_us;
        trace.pitch_us   = g_trace.pitch_us;
        inter_cmd::PostFrame(inter_cmd::FrameType::StateTrace, trace);
        g_trace.pending = false;
    }
}
#endif

/// 外发 user_can3 队列。
static void FlushTx()
{
    topic::to_can_tx::Message msg {};
    uint8_t sent = 0;

    while (sent < kTxPerTickMax && k_msgq_get(gimbal_tx, &msg, K_NO_WAIT) == 0)
    {
        // 契约固定 8 字节载荷（不能用 sizeof(tx.data)：CAN FD 模式下是 64 字节）
        can_frame tx {};
        tx.id  = msg.tx_id;
        tx.dlc = 8;
        memcpy(tx.data, msg.data, sizeof(msg.data));

#if defined(CONFIG_LATENCY_TRACE)
        TraceBeforeMotorSend(msg.tx_id);
#endif
        if (!can3.Send(&tx)) {
            if ((++g_tx_fail % kDropLogPeriod) == 1u) {
                LOG_WRN("can3 send fail id=0x%02x (total %u)",
                        static_cast<unsigned>(msg.tx_id), static_cast<unsigned>(g_tx_fail));
            }
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
            atomic_set(&g_id_tx_error, -EIO);
#endif
        }
        ++sent;
    }
}

// ==================== 电机状态检测 ====================

/// 超过 kLostTimeoutMs 未收到反馈即判定掉线。
static bool RxLost(volatile uint32_t &rx_ms)
{
    return (k_uptime_get_32() - rx_ms) > kLostTimeoutMs;
}

/// 故障码转日志文本。
static const char *ErrName(DmErrorStatus e)
{
    switch (e) {
    case DmErrorStatus::Disable:        return "disabled";
    case DmErrorStatus::Enable:         return "enabled";
    case DmErrorStatus::EncoderUncalib: return "encoder-uncalibrated";
    case DmErrorStatus::OverVoltage:    return "over-voltage";
    case DmErrorStatus::UnderVoltage:   return "under-voltage";
    case DmErrorStatus::OverCurrent:    return "over-current";
    case DmErrorStatus::MosOvertemp:    return "mos-overtemp";
    case DmErrorStatus::CoilOvertemp:   return "coil-overtemp";
    case DmErrorStatus::CommLost:       return "comm-lost";
    case DmErrorStatus::Overload:       return "overload";
    }
    return "unknown";
}

// ==================== 自瞄参考前馈 ====================
static AimFeedforward YawAutoAimFeedforward()
{
    if (!g_auto_aim.enabled) {
        return {};
    }

    return {
        .omega = kAimYawOmegaFfGain * g_auto_aim.yaw_omega,
        .alpha = kAimYawAlphaFfGain * g_auto_aim.yaw_accl,
    };
}

static AimFeedforward PitchAutoAimFeedforward()
{
    if (!g_auto_aim.enabled) {
        g_pitch_aim_alpha_lpf.Reset(0.0f);
        g_pitch_aim_alpha_notch.Reset(0.0f);
        return {};
    }

    const float alpha =
        g_pitch_aim_alpha_lpf.Update(kAimPitchAlphaFfGain * g_auto_aim.pitch_accl);
    return {
        .omega = kAimPitchOmegaFfGain * g_auto_aim.pitch_omega,
        .alpha = g_pitch_aim_alpha_notch.Update(alpha),
    };
}

static float YawOmegaFeedforward()
{
    return kYawChassisRateFfGain * g_chassis_yaw.rate +
           g_target.yaw_stick_omega_ff;
}

static float YawChassisTorqueFeedforward()
{
    return -kYawChassisTorqueFfGain * kYawLqr.b * g_chassis_yaw.rate;
}

#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
static idb::Measurement IdMeasurement(const DmMotor::Snapshot &snap,
                                     const Feedback &fb, int8_t sign,
                                     bool lost, float gravity)
{
    return {
        .angle_deg = static_cast<float>(sign) * snap.radian / kJointRatio * kRadToDeg,
        .gyro_rad_s = fb.omega,
        .encoder_deg = static_cast<float>(sign) * snap.radian / kJointRatio * kRadToDeg,
        .gravity_nm = gravity,
        .valid = fb.valid && !lost && (snap.err == DmErrorStatus::Enable),
        .drive_enabled = (snap.err == DmErrorStatus::Enable),
    };
}

static void IdReplyReport()
{
    const idb::Report r = g_id_bench.GetReport();
    dbg::Reply("id state=%s fault=%s valid=%u runs=%u gate=%u",
               idb::StateName(r.state), idb::FaultName(r.fault),
               r.valid ? 1U : 0U, static_cast<unsigned>(r.run_count),
               static_cast<unsigned>(r.fail_reason));
    dbg::Reply("id J=%.6f B=%.6f C=%.6f d=%.6f",
               static_cast<double>(r.j_kg_m2), static_cast<double>(r.b_nm_s_rad),
               static_cast<double>(r.coulomb_nm), static_cast<double>(r.bias_nm));
    dbg::Reply("id VAF=%.2f%% FRFerr=%.2f%% coh=%.4f gyro=%.3f/%.3f sat=%u%%",
               static_cast<double>(r.vaf_percent),
               static_cast<double>(r.frf_match_err_pct),
               static_cast<double>(r.coherence_mean),
               static_cast<double>(r.gyro_scale),
               static_cast<double>(r.gyro_corr),
               static_cast<unsigned>(r.saturation_pct));
}

static bool IdShellCommand(int argc, char **argv, void *)
{
    if (argc == 0 || strcmp(argv[0], "help") == 0) {
        dbg::Reply("id arm | id start | id abort | id reset | id status");
        dbg::Reply("arm locks both axes; start injects only after verification");
        return true;
    }
    if (strcmp(argv[0], "status") == 0) {
        IdReplyReport();
        return true;
    }

    IdShellAction action = IdShellAction::None;
    if (strcmp(argv[0], "arm") == 0) {
        action = IdShellAction::Arm;
    } else if (strcmp(argv[0], "start") == 0) {
        action = IdShellAction::Start;
    } else if (strcmp(argv[0], "abort") == 0) {
        action = IdShellAction::Abort;
    } else if (strcmp(argv[0], "reset") == 0) {
        action = IdShellAction::Reset;
    } else {
        dbg::Reply("unknown id command '%s'", argv[0]);
        return true;
    }
    atomic_set(&g_id_shell_action, static_cast<atomic_val_t>(action));
    dbg::Reply("id %s queued", argv[0]);
    return true;
}

static void IdTxComplete(const device *, int error, void *)
{
    if (error != 0) {
        atomic_set(&g_id_tx_error, error);
    }
    atomic_inc(&g_id_tx_done);
}

static void IdSaveControllerConfig()
{
    if (g_id_controller_saved) {
        return;
    }
    g_id_yaw_config = yaw_.controller.GetConfig();
    g_id_pitch_config = pitch_.controller.GetConfig();
    g_id_controller_saved = true;
}

static void IdSetControllerConfig(alg::lqr_eso::Config &cfg)
{
    cfg.kI = 0.0f;
    cfg.tauCoulomb = 0.0f;
    cfg.tauBiasKi = 0.0f;
    cfg.esoCompGain = 0.0f;
    cfg.esoCompEnable = false;
    cfg.notchEnable = false;
}

static void IdApplyControllerConfig(const Feedback &yaw_fb,
                                    const Feedback &pitch_fb)
{
    IdSaveControllerConfig();
    alg::lqr_eso::Config yaw_cfg = g_id_yaw_config;
    alg::lqr_eso::Config pitch_cfg = g_id_pitch_config;
    IdSetControllerConfig(yaw_cfg);
    IdSetControllerConfig(pitch_cfg);
    yaw_.controller.SetConfig(yaw_cfg);
    pitch_.controller.SetConfig(pitch_cfg);
    yaw_.controller.Reset(yaw_fb.ang, yaw_fb.omega);
    pitch_.controller.Reset(pitch_fb.ang, pitch_fb.omega);
}

static void IdRestoreControllerConfig(const Feedback &yaw_fb,
                                      const Feedback &pitch_fb)
{
    if (!g_id_controller_saved) {
        return;
    }
    yaw_.controller.SetConfig(g_id_yaw_config);
    pitch_.controller.SetConfig(g_id_pitch_config);
    yaw_.controller.Reset(yaw_fb.ang, yaw_fb.omega);
    pitch_.controller.Reset(pitch_fb.ang, pitch_fb.omega);
    g_id_controller_saved = false;
}

static void IdLockTargets(const Feedback &yaw_fb, const Feedback &pitch_fb)
{
    g_id_yaw_hold = yaw_fb.ang;
    g_id_pitch_hold = pitch_fb.ang;
    g_target.yaw_target = g_id_yaw_hold;
    g_target.pitch_target = g_id_pitch_hold;
    g_target.yaw_cmd = g_id_yaw_hold;
    g_target.pitch_cmd = g_id_pitch_hold;
    g_target.yaw_stick_omega_ff = 0.0f;
    g_id_targets_valid = true;
    g_id_target_locked = true;
}

static void IdUnlockTargets(const Feedback &yaw_fb, const Feedback &pitch_fb)
{
    g_id_target_locked = false;
    g_id_targets_valid = false;
    g_target.yaw_cmd = yaw_fb.ang;
    g_target.pitch_cmd = pitch_fb.ang;
    g_target.yaw_target = yaw_fb.ang;
    g_target.pitch_target = pitch_fb.ang;
}

static idb::Measurement IdSelectedMeasurement(const DmMotor::Snapshot &yaw_snap,
                                              const DmMotor::Snapshot &pitch_snap,
                                              const Feedback &yaw_fb,
                                              const Feedback &pitch_fb,
                                              bool yaw_lost, bool pitch_lost,
                                              float pitch_gravity)
{
    return IdAxisIsYaw()
               ? IdMeasurement(yaw_snap, yaw_fb, kYawMotorSign, yaw_lost, 0.0f)
               : IdMeasurement(pitch_snap, pitch_fb, kPitchMotorSign, pitch_lost,
                               pitch_gravity);
}

static void IdHandleShell(const DmMotor::Snapshot &yaw_snap,
                          const DmMotor::Snapshot &pitch_snap,
                          const Feedback &yaw_fb, const Feedback &pitch_fb,
                          bool yaw_lost, bool pitch_lost, float pitch_gravity,
                          float dt_s)
{
    const auto action =
        static_cast<IdShellAction>(atomic_set(&g_id_shell_action,
                                              static_cast<atomic_val_t>(
                                                  IdShellAction::None)));
    const idb::Measurement selected =
        IdSelectedMeasurement(yaw_snap, pitch_snap, yaw_fb, pitch_fb,
                              yaw_lost, pitch_lost, pitch_gravity);
    const bool both_ready =
        yaw_fb.valid && pitch_fb.valid && !yaw_lost && !pitch_lost &&
        yaw_snap.err == DmErrorStatus::Enable &&
        pitch_snap.err == DmErrorStatus::Enable;
    switch (action) {
    case IdShellAction::Arm:
        if (gimbal_stop || g_auto_aim.enabled || !selected.valid || !both_ready) {
            dbg::Reply("id arm refused: stop/auto-aim/feedback not safe");
            break;
        }
        if (g_id_bench.Arm()) {
            IdLockTargets(yaw_fb, pitch_fb);
            g_id_armed_at_ms = k_uptime_get();
            dbg::Reply("id armed; verify axis limits, then send 'id start'");
        } else {
            dbg::Reply("id arm refused: state=%s",
                       idb::StateName(g_id_bench.GetState()));
        }
        break;
    case IdShellAction::Start:
        if (!selected.valid || !both_ready || gimbal_stop || g_auto_aim.enabled) {
            g_id_bench.Abort(idb::Fault::InvalidFeedback);
            dbg::Reply("id start refused: safety gate failed");
            break;
        }
        IdApplyControllerConfig(yaw_fb, pitch_fb);
        if (g_id_bench.Start(selected, dt_s)) {
            atomic_set(&g_id_tx_error, 0);
            g_id_last_tx_done = atomic_get(&g_id_tx_done);
            g_id_tx_idle_ticks = 0;
            g_id_log_start_ms = k_uptime_get_32();
            g_id_last_drop = vofa::DropCount();
            dbg::Reply("id starting: 40 ms PRBS, limit %.3f N.m",
                       static_cast<double>(kIdTorqueLimit));
        } else {
            g_id_bench.Abort(idb::Fault::InvalidFeedback);
            IdRestoreControllerConfig(yaw_fb, pitch_fb);
            dbg::Reply("id start refused: run stability/rate gate failed");
        }
        break;
    case IdShellAction::Abort:
        g_id_bench.Abort(idb::Fault::UserAbort);
        IdRestoreControllerConfig(yaw_fb, pitch_fb);
        dbg::Reply("id aborted; both axes held at zero");
        break;
    case IdShellAction::Reset:
        if (g_id_bench.IsActive()) {
            g_id_bench.Abort(idb::Fault::UserAbort);
        }
        IdRestoreControllerConfig(yaw_fb, pitch_fb);
        (void)g_id_bench.Reset();
        IdUnlockTargets(yaw_fb, pitch_fb);
        yaw_.controller.Reset(yaw_fb.ang, yaw_fb.omega);
        pitch_.controller.Reset(pitch_fb.ang, pitch_fb.omega);
        dbg::Reply("id reset; normal control restored");
        break;
    case IdShellAction::None:
        break;
    }

    if ((g_id_bench.IsActive() || g_id_bench.IsArmed()) && gimbal_stop) {
        g_id_bench.Abort(idb::Fault::RemoteStop);
        IdRestoreControllerConfig(yaw_fb, pitch_fb);
        LOG_ERR("gimbal identification aborted by remote stop");
    }
    if ((g_id_bench.IsActive() || g_id_bench.IsArmed()) && g_auto_aim.enabled) {
        g_id_bench.Abort(idb::Fault::ModeChange);
        IdRestoreControllerConfig(yaw_fb, pitch_fb);
        LOG_ERR("gimbal identification aborted by auto-aim mode");
    }
    if (g_id_bench.IsActive() && !both_ready) {
        g_id_bench.Abort(idb::Fault::InvalidFeedback);
        IdRestoreControllerConfig(yaw_fb, pitch_fb);
        LOG_ERR("gimbal identification aborted by feedback/drive fault");
    }
    if (g_id_bench.IsArmed() &&
        k_uptime_get() - g_id_armed_at_ms > kIdArmTimeoutMs) {
        g_id_bench.Abort(idb::Fault::ArmTimeout);
        dbg::Reply("id armed timeout; send 'id reset'");
    }
}
#endif

/// 单轴状态管理、LQR 计算与电机输出。
static void ProcessAxis(Axis &axis, AxisState &st, int8_t sign,
                        float &target_angle, const Feedback &fb,
                        bool stop, bool lost, bool auto_aim_off,
                        const DmMotor::Snapshot &snap,
                        bool yaw_axis, AxisOutput &output,
                        float omega_ff = 0.0f,
                        float alpha_ff = 0.0f,
                        float tau_ff = 0.0f,
                        float dt = 0.001f)
{
    const bool enabled = (snap.err == DmErrorStatus::Enable);

    // 电机状态仅在上报沿打印。
    if (snap.err != st.err_prev) {
        st.err_prev = snap.err;
        if (enabled) {
            LOG_INF("gimbal axis enabled");
        } else if (snap.err == DmErrorStatus::Disable) {
            LOG_WRN("gimbal axis disabled -> requesting enable");
        } else {
            LOG_ERR("gimbal axis fault: %s (0x%x)", ErrName(snap.err),
                    static_cast<unsigned>(snap.err));
        }
    }

    const bool lost_release = st.lost_prev && !lost;
    if (lost != st.lost_prev) {
        st.lost_prev = lost;
        if (lost) {
            LOG_ERR("gimbal axis feedback LOST (%ums) -> hold, 0 torque",
                    static_cast<unsigned>(kLostTimeoutMs));
        } else {
            LOG_INF("gimbal axis feedback recovered");
        }
    }
    const bool stop_release = st.stop_prev && !stop;
    const bool align_edge = !IdTargetsLocked() &&
                            ((enabled && !st.enabled_prev) ||
                            (enabled && fb.valid &&
                             (!st.fb_valid_prev || stop_release || lost_release || auto_aim_off)));
    if (align_edge) {
        if (fb.valid) {
            target_angle = fb.ang;
            if (yaw_axis) {
                g_target.yaw_cmd = fb.ang;
            }
            axis.controller.Reset(fb.ang, fb.omega);
            st.omega_lpf.Reset(fb.omega);
            const char *why = stop_release ? "stop released"
                                           : (auto_aim_off ? "auto-aim released"
                                                           : (lost_release ? "feedback recovered"
                                                                           : "ready"));
            if (yaw_axis) {
                LOG_INF("gimbal yaw: %s, virtual angle re-anchored to %d mrad",
                        why, static_cast<int>(fb.ang * 1000.0f));
            } else {
                LOG_INF("gimbal pitch: %s (absolute command: follows stick next tick)", why);
            }
        } else {
            LOG_WRN("gimbal %s ready but feedback invalid -> hold", yaw_axis ? "yaw" : "pitch");
        }
    }
    st.enabled_prev = enabled;
    st.fb_valid_prev = fb.valid;
    st.stop_prev = stop;

    // 失能/掉线时保持 CAN 喂狗，必要时补发使能帧。
    if (!enabled || lost)
    {
        output = {};
        const bool resend = ((st.disable_ticks++ % kEnableResendTicks) == 0u);
        if ((snap.err == DmErrorStatus::Disable || lost) && resend) {
            RequestEnable(axis);
        } else if (!lost) {
            axis.motor.SetTargetTorque(0.0f);   // 0 力矩控制帧：纯喂狗，不驱动
            output.tau_wire = axis.motor.QuantizeTorqueNm(0.0f);
            (void)QueueFrame(axis, false);
        }
        return;
    }

    st.disable_ticks = 0;

    if (!fb.valid || stop)
    {
        output = {};
        axis.motor.SetTargetTorque(0.0f);
        output.tau_wire = axis.motor.QuantizeTorqueNm(0.0f);
        output.queued = QueueFrame(axis, false);
        return;
    }

    const float omega_fb = st.omega_lpf.Update(fb.omega);
    const alg::lqr_eso::Feedback lqr_fb {
        .theta = fb.ang,
        .omega = omega_fb,
        .tauMeas = static_cast<float>(sign) * snap.torque,
        .valid = true,
    };
    const alg::lqr_eso::Reference lqr_ref {
        .theta = target_angle,
        .omega = std::clamp(omega_ff, -kMaxOmegaRef, kMaxOmegaRef),
        .alpha = alpha_ff,
        .tauFf = tau_ff,
    };
    output.lqr = axis.controller.Calc(lqr_fb, lqr_ref, dt);
    output.torque = static_cast<float>(sign) * output.lqr.tauCmd;
    output.tau_base = output.torque;
    output.tau_prbs = 0.0f;
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
    if ((IdAxisIsYaw() == yaw_axis) && g_id_bench.IsActive()) {
        const idb::Measurement measurement =
            IdMeasurement(snap, fb, sign, lost, tau_ff);
        const idb::Command command =
            g_id_bench.Apply(output.tau_base, measurement, dt);
        output.torque = std::clamp(command.torque_nm, -kIdTorqueLimit, kIdTorqueLimit);
        output.tau_prbs = output.torque - output.tau_base;
    }
#endif

    axis.motor.SetTargetTorque(output.torque);
    output.tau_wire = axis.motor.QuantizeTorqueNm(output.torque);
    output.queued = QueueFrame(axis, false);
}

// ==================== 对外发布 ====================

/// 发布相对 yaw 和双轴反馈角。
static void PublishAngles(const Feedback &yaw_fb, const Feedback &pitch_fb,
                          float yaw_relative, bool online)
{
    topic::gimbal_to::Message g {};
    g.version      = ++g_gimbal_version;
    g.timestamp_ms = k_uptime_get_32();
    g.yaw_rad      = NormalizeAngle(yaw_relative);
    g.yaw_fb_rad   = yaw_fb.ang;          // 上板要的云台反馈 yaw（模式相关：IMU 绝对角 / 编码器关节角）
    g.pitch_fb_rad = pitch_fb.ang;        // 上板要的云台反馈 pitch
    g.online       = online;
    (void)zbus_chan_pub(&pub_gimbal_to, &g, K_NO_WAIT);
}

static void VofaPublish(const DmMotor::Snapshot &snap,
                        const Feedback &fb, float sign,
                        const AxisOutput &output, const AxisState &state,
                        float gravity, bool yaw_axis)
{
    if (++g_loop.vofa_div != kVofaDiv)
    {
        return;
    }
    g_loop.vofa_div = 0;

    const float tau_measured = sign * snap.torque;
    float shot_seq = 0.0f;
#if defined(CONFIG_TRD_REFEREE)
    static topic::referee_to::ShootMessage shot {};
    if (zbus_chan_read(&pub_referee_shoot_data, &shot, K_NO_WAIT) == 0 &&
        shot.valid) {
        shot_seq = static_cast<float>(shot.shot_seq);
    }
#endif

    // bit0 AutoAim 开关, bit1 VisionOk, bit2 自瞄使能, bit3 VisionFire,
    // bit4 遥控链路, bit5 gimbal_stop, bit6 上板在线。
    const auto &comm = g_command.msg.comm;
    const uint8_t autoaim_flags =
        static_cast<uint8_t>(
            (comm.Switch.AutoAim != 0u ? 0x01u : 0u) |
            (inter_cmd::CommVisionOk(comm) ? 0x02u : 0u) |
            (g_auto_aim.enabled ? 0x04u : 0u) |
            (inter_cmd::CommVisionFire(comm) ? 0x08u : 0u) |
            (inter_cmd::CommLinkOk(comm) ? 0x10u : 0u) |
            (gimbal_stop ? 0x20u : 0u) |
            (g_command.msg.online ? 0x40u : 0u));

    // 控制器限幅/工作状态位。
    // bit0 反馈有效, bit1 电机掉线, bit2 电机使能, bit3 ESO接入,
    // bit4 软限幅, bit5 硬限幅, bit6 斜率限幅。
    const uint8_t controller_flags =
        static_cast<uint8_t>(
            (fb.valid ? 0x01u : 0u) |
            (state.lost_prev ? 0x02u : 0u) |
            (state.enabled_prev ? 0x04u : 0u) |
            (output.lqr.esoActive ? 0x08u : 0u) |
            (output.lqr.softLimit ? 0x10u : 0u) |
            (output.lqr.hardLimit ? 0x20u : 0u) |
            (output.lqr.slewLimit ? 0x40u : 0u));

    // 自瞄单轴跟随诊断（yaw 或 pitch）。角度/deg，角速度/deg/s，
    // 角加速度/deg/s²，力矩/N·m，时间/s。
    // ch0..24: 时间, 视觉原始目标角, LQR参考角, IMU实测角, 电机编码器角,
    // 角误差, 视觉原始角速度, LQR参考角速度, IMU角速度, 编码器角速度,
    // 视觉原始角加速度, LQR参考角加速度, 重力前馈, 总前馈力矩,
    // LQR修正力矩, 积分力矩, ESO补偿, 偏置补偿, 最终输出力矩, 电机反馈力矩,
    // 自瞄状态位, 控制器状态位, 本秒环超时数, 本秒最大执行tick
    const float vision_angle =
        yaw_axis ? g_auto_aim.yaw_angle : g_auto_aim.pitch_angle;
    const float vision_omega =
        yaw_axis ? g_auto_aim.yaw_omega : g_auto_aim.pitch_omega;
    const float vision_accl =
        yaw_axis ? g_auto_aim.yaw_accl : g_auto_aim.pitch_accl;
    const float frame[] = {
        static_cast<float>(k_uptime_get_32()) * 1e-3f,
        vision_angle * kRadToDeg,
        output.lqr.thetaRef * kRadToDeg,
        fb.ang * kRadToDeg,
        sign * snap.radian / kJointRatio * kRadToDeg,
        (output.lqr.thetaRef - fb.ang) * kRadToDeg,
        vision_omega * kRadToDeg,
        output.lqr.omegaRef * kRadToDeg,
        fb.omega * kRadToDeg,
        sign * snap.omega / kJointRatio * kRadToDeg,
        vision_accl * kRadToDeg,
        output.lqr.alphaRef * kRadToDeg,
        gravity,
        output.lqr.tauFf,
        output.lqr.tauLqr - output.lqr.tauFf,
        output.lqr.tauI,
        output.lqr.tauEso,
        output.lqr.tauBias,
        output.torque,
        tau_measured,
        static_cast<float>(autoaim_flags),
        static_cast<float>(controller_flags),
        static_cast<float>(g_loop.overruns),
        static_cast<float>(g_loop.body_max),
        shot_seq,
    };
    static_assert(sizeof(frame) / sizeof(frame[0]) == 25,
                  "diagnostic VOFA frame must contain exactly 25 channels");

    vofa::Send(frame, sizeof(frame) / sizeof(frame[0]));
}

#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
static void IdVofaPublish(const DmMotor::Snapshot &snap,
                          const idb::Measurement &measurement,
                          const AxisOutput &output, float sign, float dt_s,
                          float feedback_age_us, float feedback_seq)
{
    const idb::Report report = g_id_bench.GetReport();
    const float time_s =
        static_cast<float>(k_uptime_get_32() - g_id_log_start_ms) * 1e-3f;
    const float frame[] = {
        time_s,
        measurement.angle_deg,
        measurement.gyro_rad_s,
        measurement.encoder_deg,
        sign * static_cast<float>(snap.torque),
        output.tau_base,
        output.tau_prbs,
        output.torque,
        output.tau_wire,
        measurement.gravity_nm,
        dt_s * 1e6f,
        static_cast<float>(g_id_bench.GetState()),
        static_cast<float>(g_id_bench.GetFault()),
        report.coherence_mean,
        static_cast<float>(report.saturation_pct),
        feedback_age_us,
        feedback_seq,
    };
    static_assert(sizeof(frame) / sizeof(frame[0]) == 17,
                  "identification log schema must remain 17 channels");
    vofa::Send(frame, sizeof(frame) / sizeof(frame[0]));
}
#endif

/// 1 ms 固定周期主循环，按绝对截止时刻调度。
static void Task(void*, void*, void*)
{
    const int64_t period = k_ms_to_ticks_ceil64(kPeriodMs);
    int64_t deadline = k_uptime_ticks() + period;   // 下一个周期的绝对截止 tick
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
    uint32_t last_cycles = k_cycle_get_32();
#endif

    for (;;)
    {
#if defined(CONFIG_WDT_SUPERVISOR)
        wdg_health::Mark(wdg_health::Service::Gimbal);
#endif
        const int64_t body_t0 = k_uptime_ticks();
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
        const uint32_t now_cycles = k_cycle_get_32();
        const uint32_t dt_us = k_cyc_to_us_floor32(now_cycles - last_cycles);
        last_cycles = now_cycles;
        const float measured_dt = static_cast<float>(dt_us > 0U ? dt_us : 1U) * 1e-6f;
        const float control_dt = measured_dt;
#else
        constexpr float control_dt = kDt;
#endif

        ++g_loop.iters;
        if (k_uptime_get_32() - g_loop.last_ms >= 1000u) {
            g_loop.last_ms = k_uptime_get_32();
            g_loop.iters = 0;
            g_loop.overruns = 0;
            g_loop.body_max = 0;
        }

        ReadCommand();

        const auto yaw_snap   = yaw_.motor.ReadAll();
        const auto pitch_snap = pitch_.motor.ReadAll();

        const Feedback yaw_imu_fb   = ReadImuFeedbackOrNone(true);
        const Feedback pitch_imu_fb = ReadImuFeedbackOrNone(false);

        const Feedback yaw_fb   = ReadFeedback(yaw_snap,   yaw_imu_fb,   true);
        const Feedback pitch_fb = ReadFeedback(pitch_snap, pitch_imu_fb, false);

        const bool yaw_lost   = RxLost(g_rx.yaw_ms);
        const bool pitch_lost = RxLost(g_rx.pitch_ms);

        UpdateChassisYawRate(yaw_imu_fb, yaw_snap, yaw_lost);
        g_chassis_yaw.torque = YawChassisTorqueFeedforward();

        g_yaw_aim_ff = YawAutoAimFeedforward();
        g_pitch_aim_ff = PitchAutoAimFeedforward();

        const float yaw_omega_ff =
            kYawFeedforwardEnable ? YawOmegaFeedforward() + g_yaw_aim_ff.omega : 0.0f;
        const float yaw_alpha_ff =
            kYawFeedforwardEnable ? g_yaw_aim_ff.alpha : 0.0f;
        const float yaw_tau_ff =
            kYawFeedforwardEnable ? g_chassis_yaw.torque : 0.0f;
        const float pitch_omega_ff =
            kPitchFeedforwardEnable ? g_pitch_aim_ff.omega : 0.0f;
        const float pitch_alpha_ff =
            kPitchFeedforwardEnable ? g_pitch_aim_ff.alpha : 0.0f;
        const float pitch_gravity = PitchGravityFeedforward(pitch_fb.ang);
        const float pitch_tau_ff = kPitchFeedforwardEnable ? pitch_gravity : 0.0f;

        bool id_zero = false;
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
        bool id_was_active = false;
        IdHandleShell(yaw_snap, pitch_snap, yaw_fb, pitch_fb, yaw_lost,
                      pitch_lost, pitch_gravity, control_dt);
        id_was_active = g_id_bench.IsActive();
        id_zero = g_id_bench.HoldsZero();
#endif

        UpdateTarget();

        const bool control_stop = gimbal_stop || id_zero;
        bool yaw_control_stop = control_stop;
        bool pitch_control_stop = control_stop;
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
        if (g_id_bench.IsActive()) {
            yaw_control_stop = control_stop || !IdAxisIsYaw();
            pitch_control_stop = control_stop || IdAxisIsYaw();
        }
#endif
        ProcessAxis(yaw_, g_yaw_state, kYawMotorSign,
                    g_target.yaw_target, yaw_fb, yaw_control_stop, yaw_lost,
                    g_auto_aim.off_edge, yaw_snap, true, g_yaw_output,
                    yaw_omega_ff, yaw_alpha_ff, yaw_tau_ff, control_dt);
        ProcessAxis(pitch_, g_pitch_state, kPitchMotorSign,
                    g_target.pitch_target, pitch_fb, pitch_control_stop, pitch_lost,
                    g_auto_aim.off_edge, pitch_snap, false, g_pitch_output,
                    pitch_omega_ff, pitch_alpha_ff, pitch_tau_ff, control_dt);

        FlushTx();

#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
        const idb::Measurement id_measurement =
            IdSelectedMeasurement(yaw_snap, pitch_snap, yaw_fb, pitch_fb,
                                  yaw_lost, pitch_lost, pitch_gravity);
        const AxisOutput &id_output = IdAxisIsYaw() ? g_yaw_output : g_pitch_output;
        if (g_id_bench.IsActive()) {
            const uint32_t tx_done = atomic_get(&g_id_tx_done);
            if (tx_done != g_id_last_tx_done) {
                g_id_last_tx_done = tx_done;
                g_id_tx_idle_ticks = 0;
            } else if (++g_id_tx_idle_ticks >= 2U) {
                g_id_bench.Abort(idb::Fault::StepTimeout);
            }

            const int tx_error = atomic_get(&g_id_tx_error);
            if (!g_yaw_output.queued || !g_pitch_output.queued || tx_error != 0) {
                g_id_bench.Abort(idb::Fault::SendFailure);
            } else if (g_id_bench.IsActive()) {
                g_id_bench.Update(id_output.tau_wire, id_measurement, control_dt);
            }
        }

        if (g_id_bench.GetState() == idb::State::Complete ||
            g_id_bench.GetState() == idb::State::Aborted ||
            g_id_bench.GetState() == idb::State::Fault) {
            IdRestoreControllerConfig(yaw_fb, pitch_fb);
            if (id_was_active) {
                const idb::Report report = g_id_bench.GetReport();
                LOG_INF("gimbal id end state=%s fault=%s valid=%u J=%.6f B=%.6f "
                        "C=%.6f VAF=%.2f%% FRFerr=%.2f%% gate=%u",
                        idb::StateName(report.state), idb::FaultName(report.fault),
                        report.valid ? 1U : 0U,
                        static_cast<double>(report.j_kg_m2),
                        static_cast<double>(report.b_nm_s_rad),
                        static_cast<double>(report.coulomb_nm),
                        static_cast<double>(report.vaf_percent),
                        static_cast<double>(report.frf_match_err_pct),
                        static_cast<unsigned>(report.fail_reason));
                LOG_INF("gimbal id quality coh=%.4f gyro=%.3f corr=%.3f sat=%u%%",
                        static_cast<double>(report.coherence_mean),
                        static_cast<double>(report.gyro_scale),
                        static_cast<double>(report.gyro_corr),
                        static_cast<unsigned>(report.saturation_pct));
            }
        }

        const uint32_t drops = vofa::DropCount();
        if (g_id_bench.IsActive() && drops != g_id_last_drop) {
            g_id_bench.Abort(idb::Fault::LogOverflow);
            IdRestoreControllerConfig(yaw_fb, pitch_fb);
        }
        g_id_last_drop = drops;

        if (id_was_active || g_id_bench.IsActive()) {
            IdVofaPublish(IdAxisIsYaw() ? yaw_snap : pitch_snap,
                          id_measurement, id_output,
                          static_cast<float>(IdAxisIsYaw() ? kYawMotorSign
                                                          : kPitchMotorSign),
                          control_dt,
                          static_cast<float>(k_cyc_to_us_floor32(
                              now_cycles -
                              (IdAxisIsYaw() ? g_rx.yaw_cycles : g_rx.pitch_cycles))),
                          static_cast<float>(IdAxisIsYaw() ? g_rx.yaw_seq
                                                          : g_rx.pitch_seq));
        }
#endif

        if (
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
            (id_was_active || g_id_bench.IsActive()) ? false :
#endif
            kVofaYawPublish
        ) {
            VofaPublish(yaw_snap, yaw_fb, static_cast<float>(kYawMotorSign),
                        g_yaw_output, g_yaw_state, 0.0f, true);
#if !defined(CONFIG_TRD_GIMBAL_ID_BENCH)
        } else {
            VofaPublish(pitch_snap, pitch_fb, static_cast<float>(kPitchMotorSign),
                        g_pitch_output, g_pitch_state, pitch_gravity, false);
#else
        } else if (!id_was_active && !g_id_bench.IsActive()) {
            VofaPublish(pitch_snap, pitch_fb, static_cast<float>(kPitchMotorSign),
                        g_pitch_output, g_pitch_state, pitch_gravity, false);
#endif
        }

        const float yaw_relative =
            kYawMotorSign * (yaw_snap.radian - kYawZeroRad) / kJointRatio;
        PublishAngles(yaw_fb, pitch_fb, yaw_relative,
                      (yaw_snap.err == DmErrorStatus::Enable) && !yaw_lost);

        const uint32_t body = static_cast<uint32_t>(k_uptime_ticks() - body_t0);
        if (body > g_loop.body_max) {
            g_loop.body_max = body;
        }

        // 超时不追赶，直接重排下一拍截止时刻。
        if (k_uptime_ticks() < deadline) {
            k_sleep(K_TIMEOUT_ABS_TICKS(deadline));
        } else {
            ++g_loop.overruns;
            deadline = k_uptime_ticks();
        }
        deadline += period;
    }
}

/// 初始化 DM 电机，闭环全部在板端完成。
static void InitMotor(Axis &axis, uint16_t can_id, uint16_t master_id)
{
    DmMotor::Config cfg {};
    cfg.ctrl_met      = ControlMethon::Mit;
    cfg.can_id        = can_id;
    cfg.master_id     = master_id;
    cfg.gearbox_ratio = kJointRatio;
    cfg.wheel_r       = 1.0f;               // 云台不做线速度换算
    cfg.kp            = 0.0f;               // 电机内置位置环关闭：闭环在板端
    cfg.kd            = 0.0f;
    cfg.PMAX          = 12.5f;
    cfg.VMAX          = kMotorVmax;
    cfg.TMAX          = kMotorTmax;         // 协议标定，不随内环限幅改动

    axis.motor.Init(cfg);
}

static alg::lqr_eso::Config MakeLqrConfig(const LqrTuning &tuning)
{
    alg::lqr_eso::Config cfg {};
    cfg.j = tuning.j;
    cfg.b = tuning.b;
    cfg.tauCoulomb = tuning.tauCoulomb;
    cfg.coulombSmooth = tuning.coulombSmooth;
    cfg.kTheta = tuning.kTheta;
    cfg.kOmega = tuning.kOmega;
    cfg.kI = tuning.kI;
    cfg.intLimit = tuning.intLimit;
    cfg.esoBandwidth = tuning.esoBandwidth;
    cfg.esoCompGain = tuning.esoCompGain;
    cfg.esoCompLimit = tuning.esoCompLimit;
    cfg.esoBlendOmegaFull = tuning.esoBlendOmegaFull;
    cfg.esoBlendOmegaOff = tuning.esoBlendOmegaOff;
    cfg.esoBlendErrorFull = tuning.esoBlendErrorFull;
    cfg.esoBlendErrorOff = tuning.esoBlendErrorOff;
    cfg.esoBlendLpfHz = tuning.esoBlendLpfHz;
    cfg.notchEnable = tuning.notchEnable;
    cfg.notchCenterHz = tuning.notchCenterHz;
    cfg.notchQ = tuning.notchQ;
    cfg.notchDepthDb = tuning.notchDepthDb;
    cfg.tauMeasLpf = 0.1f;
    cfg.softLimit = kTorqueLimit;
    cfg.tauMin = -kTorqueLimit;
    cfg.tauMax = kTorqueLimit;
    return cfg;
}

bool thread_init()
{
    const device *dev = DEVICE_DT_GET(DT_ALIAS(user_can3));
    if (!device_is_ready(dev)) {
        LOG_ERR("user_can3 not ready");
        return false;
    }

    const can_filter filter { .id = 0, .mask = 0, .flags = 0 };
    if (!can3.Init(dev, filter)) {
        LOG_ERR("user_can3 init fail");
        return false;
    }
    can3.SetRxCallback(user_can3_rx_callback);
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
    atomic_set(&g_id_shell_action, static_cast<atomic_val_t>(IdShellAction::None));
    atomic_set(&g_id_tx_done, 0);
    atomic_set(&g_id_tx_error, 0);
    can3.SetTxCallback(IdTxComplete);
    if (!g_id_bench.Init(IdAxisIsYaw() ? idb::Axis::Yaw : idb::Axis::Pitch,
                         kIdTorqueLimit) ||
        !dbg::RegisterCommand("id", IdShellCommand)) {
        LOG_ERR("gimbal identification bench init failed");
        return false;
    }
#endif

    InitMotor(yaw_, kYawCanId, kYawMasterId);
    yaw_.controller.Init(MakeLqrConfig(kYawLqr));

    InitMotor(pitch_, kPitchCanId, kPitchMasterId);
    pitch_.controller.Init(MakeLqrConfig(kPitchLqr));

    g_yaw_state.omega_lpf.Init(kYawOmegaLpfHz, kDt);
    g_pitch_state.omega_lpf.Init(kPitchOmegaLpfHz, kDt);
    g_chassis_yaw.rate_lpf.Init(kYawChassisRateLpfHz, kDt);

    g_pitch_aim_alpha_lpf.Init(kPitchAimAlphaLpfHz, kDt);
    const alg::filter::NotchFilter::Config pitch_aim_alpha_notch_cfg {
        .enable   = kPitchAimAlphaNotchEnable,
        .centerHz = kPitchAimAlphaNotchCenterHz,
        .q        = kPitchAimAlphaNotchQ,
        .depthDb  = kPitchAimAlphaNotchDepthDb,
    };
    g_pitch_aim_alpha_notch.Init(pitch_aim_alpha_notch_cfg, 1.0f / kDt);

    RequestEnable(yaw_);
    RequestEnable(pitch_);

    LOG_INF("gimbal ready: yaw 0x%02x/0x%02x pitch 0x%02x/0x%02x, "
            "feedback yaw %s/%s pitch %s/%s (pos/rate), %u ms",
            static_cast<unsigned>(kYawCanId), static_cast<unsigned>(kYawMasterId),
            static_cast<unsigned>(kPitchCanId), static_cast<unsigned>(kPitchMasterId),
            FbName(kYawPosFb), FbName(kYawRateFb), FbName(kPitchPosFb), FbName(kPitchRateFb),
            static_cast<unsigned>(kPeriodMs));
#if defined(CONFIG_TRD_GIMBAL_ID_BENCH)
    LOG_WRN("hardware identification bench enabled: %s, limit %.3f N.m; "
            "use RTT commands id arm/start/abort/reset",
            IdAxisIsYaw() ? "yaw" : "pitch",
            static_cast<double>(kIdTorqueLimit));
#endif
    return true;
}

bool thread_start()
{
    thread_.Start(Task, ThreadPrio::High);
    return true;
}

// CAN 中断先记录帧到达时刻，再交给电机驱动解析。
CAN_RX_HANDLER(GIMBAL_RX, kYawMasterId, [](uint8_t *data) {
    g_rx.yaw_cycles = k_cycle_get_32();
    ++g_rx.yaw_seq;
    g_rx.yaw_ms = k_uptime_get_32();
    yaw_.motor.CanCpltRxCallback(data);
}, yaw);
CAN_RX_HANDLER(GIMBAL_RX, kPitchMasterId, [](uint8_t *data) {
    g_rx.pitch_cycles = k_cycle_get_32();
    ++g_rx.pitch_seq;
    g_rx.pitch_ms = k_uptime_get_32();
    pitch_.motor.CanCpltRxCallback(data);
}, pitch);

REGISTER_INIT  (thread_init,  MidInit,   High, "gimbal_init");
REGISTER_THREAD(thread_start, MidThread, High, "gimbal_start");

} // namespace thread::gimbal
