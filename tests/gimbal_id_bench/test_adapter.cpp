#include "gimbal_id_bench.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

using thread::gimbal::id_bench::Axis;
using thread::gimbal::id_bench::Command;
using thread::gimbal::id_bench::Controller;
using thread::gimbal::id_bench::Fault;
using thread::gimbal::id_bench::Measurement;
using thread::gimbal::id_bench::State;

namespace {

Measurement Ready()
{
    Measurement measurement;
    measurement.valid = true;
    measurement.drive_enabled = true;
    return measurement;
}

void TestAuthorizationAndInvalidInput()
{
    Controller id;
    Measurement measurement = Ready();
    assert(id.Init(Axis::Pitch, 2.0f));
    assert(!id.Start(measurement, 0.001f));
    assert(id.GetState() == State::Idle);
    assert(id.Arm());
    assert(id.Apply(0.3f, measurement, 0.001f).torque_nm == 0.3f);

    measurement.valid = false;
    assert(!id.Start(measurement, 0.001f));
    measurement = Ready();
    measurement.gyro_rad_s = 1.0f;
    assert(!id.Start(measurement, 0.001f));
    measurement = Ready();
    assert(!id.Start(measurement, 0.020f));
}

void TestAbortHoldsZero()
{
    Controller id;
    Measurement measurement = Ready();
    assert(id.Init(Axis::Yaw, 1.5f));
    assert(id.Arm());
    assert(id.Start(measurement, 0.001f));
    assert(id.IsActive());
    id.OnSendFailure();
    assert(id.GetState() == State::Aborted);
    assert(id.GetFault() == Fault::SendFailure);
    assert(id.HoldsZero());
    assert(id.Apply(1.0f, measurement, 0.001f).torque_nm == 0.0f);
    assert(id.Reset());
    assert(id.GetState() == State::Idle);
    assert(!id.HoldsZero());
}

void TestStepTimeoutAborts()
{
    Controller id;
    Measurement measurement = Ready();
    assert(id.Init(Axis::Pitch, 2.0f));
    assert(id.Arm());
    assert(id.Start(measurement, 0.001f));
    (void)id.Apply(0.0f, measurement, 0.001f);
    id.Update(0.0f, measurement, 0.020f);
    assert(id.GetState() == State::Aborted);
    assert(id.GetFault() == Fault::InvalidFeedback);
    assert(id.HoldsZero());
}

void TestAxisLimitAbortsBeforeNextCommand()
{
    Controller id;
    Measurement measurement = Ready();
    assert(id.Init(Axis::Pitch, 2.0f));
    assert(id.Arm());
    assert(id.Start(measurement, 0.001f));
    for (unsigned tick = 0U; tick < 220U; ++tick) {
        const Command command = id.Apply(0.0f, measurement, 0.001f);
        id.Update(command.torque_nm, measurement, 0.001f);
    }
    assert(id.GetState() == State::Running);

    measurement.angle_deg = 20.0f;
    measurement.encoder_deg = 20.0f;
    assert(id.Apply(0.5f, measurement, 0.001f).torque_nm == 0.0f);
    assert(id.GetState() == State::Aborted);
    assert(id.GetFault() == Fault::InternalAbort);
    assert(id.HoldsZero());
}

void TestStartStabilityTimeout()
{
    Controller id;
    Measurement measurement = Ready();
    measurement.angle_deg = 12.0f;
    measurement.encoder_deg = 12.0f;
    assert(id.Init(Axis::Pitch, 2.0f));
    assert(id.Arm());
    assert(id.Start(measurement, 0.001f));
    for (unsigned tick = 0U; tick < 6000U && !id.HoldsZero(); ++tick) {
        const Command command = id.Apply(0.0f, measurement, 0.001f);
        id.Update(command.torque_nm, measurement, 0.001f);
    }
    assert(id.GetState() == State::Aborted);
    assert(id.GetFault() == Fault::ArmTimeout);
}

void TestCompleteClosedLoopRun()
{
    Controller id;
    constexpr float j = 0.035f;
    constexpr float b = 0.20f;
    float angle_rad = 0.0f;
    float omega = 0.0f;
    Measurement measurement = Ready();
    assert(id.Init(Axis::Pitch, 2.0f));
    assert(id.Arm());
    assert(id.Start(measurement, 0.001f));

    for (unsigned tick = 0U; tick < 30000U && !id.HoldsZero(); ++tick) {
        measurement.angle_deg = angle_rad * 57.2957795f;
        measurement.encoder_deg = measurement.angle_deg;
        measurement.gyro_rad_s = omega;
        const float base = -20.0f * angle_rad - 1.2f * omega;
        const Command command = id.Apply(base, measurement, 0.001f);
        omega += 0.001f * (command.torque_nm - b * omega) / j;
        angle_rad += 0.001f * omega;
        id.Update(command.torque_nm, measurement, 0.001f);
    }

    assert(id.GetState() == State::Complete);
    assert(id.GetFault() == Fault::None);
    const auto report = id.GetReport();
    assert(report.run_count >= 1U);
    assert(report.valid);
    assert(report.coherence_mean > 0.50f);
    assert(std::fabs(report.j_kg_m2 - j) / j < 0.05f);
    assert(std::fabs(report.b_nm_s_rad - b) / b < 0.20f);
    assert(id.Apply(1.0f, measurement, 0.001f).torque_nm == 0.0f);
}

} // namespace

int main()
{
    TestAuthorizationAndInvalidInput();
    TestAbortHoldsZero();
    TestStepTimeoutAborts();
    TestAxisLimitAbortsBeforeNextCommand();
    TestStartStabilityTimeout();
    TestCompleteClosedLoopRun();
    std::puts("gimbal_id_bench host tests passed");
    return 0;
}
