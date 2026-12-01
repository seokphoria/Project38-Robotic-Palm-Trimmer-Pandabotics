#include "fixtures.h"
#include "step_metrics.h"
#include <cstdio>
#include <vector>

// SCRUM-36 scenario 1. Illustrative first-order plant, not physical robot validation.
// Plant: dy/dt = (u-y)/tau, tau=0.5 seconds, simulated at 20 ms.
void test_scrum36_scenario1_position_step_meets_performance_limits() {
    SmoothPID pid(samplePID());
    const double targetMm = 10.0;
    const double dt = 0.02;
    const double plantTauSec = 0.5;
    double y = 0.0;
    std::vector<StepPoint> trace;
    trace.push_back({0, y, 0.0, false});
    for (unsigned i = 1; i <= 250; ++i) {
        const PIDUpdate update = pid.update(
            reading(y, PIDUnit::Millimeters, i * 20), targetMm,
            PIDUnit::Millimeters, dt, true);
        TEST_ASSERT_EQUAL_INT((int)PIDStatus::Applied, (int)update.status);
        TEST_ASSERT_TRUE(update.shouldApply);
        TEST_ASSERT_TRUE(update.output >= -20.0 && update.output <= 20.0);
        y += (dt / plantTauSec) * (update.output - y);
        trace.push_back({i * 20, y, update.output, update.saturated});
    }
    StepMetrics metrics;
    TEST_ASSERT_TRUE(calculateStepMetrics(trace, 0.0, targetMm, 0.2, &metrics));
    std::printf("SCRUM-36 STEP: rise=%lums settle=%lums overshoot=%.3f%% final_error=%.4fmm saturated=%lums\n",
        (unsigned long)metrics.riseTimeMs, (unsigned long)metrics.settlingTimeMs,
        metrics.overshootPercent, metrics.finalAbsoluteError,
        (unsigned long)metrics.saturationDurationMs);

    // Illustrative acceptance limits; replace with approved plant limits.
    TEST_ASSERT_TRUE(metrics.reached10Percent && metrics.reached90Percent);
    TEST_ASSERT_TRUE(metrics.settled);
    TEST_ASSERT_TRUE(metrics.riseTimeMs <= 1800);
    TEST_ASSERT_TRUE(metrics.settlingTimeMs <= 3500);
    TEST_ASSERT_TRUE(metrics.overshootPercent <= 10.0);
    TEST_ASSERT_TRUE(metrics.finalAbsoluteError <= 0.1);
}

void test_scrum36_scenario1_force_pressure_units_and_derivative_setpoint_step() {
    const PIDConfig forceConfig = samplePID(PIDVariable::Force, PIDUnit::Newtons);
    SmoothPID force(forceConfig);
    TEST_ASSERT_TRUE(force.configValid());
    const PIDUpdate first = force.update(reading(10.0, PIDUnit::Newtons),
                                         10.0, PIDUnit::Newtons, 0.02, true);
    TEST_ASSERT_TRUE(first.shouldApply);
    const PIDUpdate step = force.update(reading(10.0, PIDUnit::Newtons, 1020),
                                        11.0, PIDUnit::Newtons, 0.02, true);
    TEST_ASSERT_TRUE(step.shouldApply);
    // Measurement unchanged; derivative-on-measurement must not spike on setpoint step.
    TEST_ASSERT_FLOAT_WITHIN(1e-8, 2.08, step.requestedOutput);

    SmoothPID pressure(samplePID(PIDVariable::Pressure, PIDUnit::Kilopascals));
    TEST_ASSERT_TRUE(pressure.configValid());
    TEST_ASSERT_TRUE(pressure.update(reading(50.0, PIDUnit::Kilopascals),
                                     55.0, PIDUnit::Kilopascals, 0.01, true).shouldApply);
}
