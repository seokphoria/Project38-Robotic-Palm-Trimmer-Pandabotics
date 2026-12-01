#include "fixtures.h"

void test_scrum36_scenario3_rejects_nonpositive_dt_and_invalid_reading_without_state_change() {
    SmoothPID a(samplePID());
    SmoothPID reference(samplePID());
    const PIDReading start = reading(4.0, PIDUnit::Millimeters, 1000);
    TEST_ASSERT_TRUE(a.update(start, 5.0, PIDUnit::Millimeters, 0.02, true).shouldApply);
    TEST_ASSERT_TRUE(reference.update(start, 5.0, PIDUnit::Millimeters, 0.02, true).shouldApply);
    const double originalOutput = a.lastAppliedOutput();
    const double originalIntegral = a.integralContribution();
    const double invalidDt[] = {0.0, -0.01,
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()};
    for (unsigned i = 0; i < 4; ++i) {
        const PIDUpdate u = a.update(reading(12.0, PIDUnit::Millimeters, 1020),
                                      6.0, PIDUnit::Millimeters, invalidDt[i], true);
        TEST_ASSERT_EQUAL_INT((int)PIDStatus::InvalidInterval, (int)u.status);
        TEST_ASSERT_FALSE(u.shouldApply);
        TEST_ASSERT_TRUE(std::isnan(u.output));
    }
    const PIDUpdate missing = a.update(reading(12.0, PIDUnit::Millimeters, 1020, false),
                                        6.0, PIDUnit::Millimeters, 0.02, true);
    TEST_ASSERT_EQUAL_INT((int)PIDStatus::InvalidReading, (int)missing.status);
    TEST_ASSERT_FALSE(missing.shouldApply);
    const PIDUpdate badNumber = a.update(reading(std::numeric_limits<double>::quiet_NaN()),
                                         6.0, PIDUnit::Millimeters, 0.02, true);
    TEST_ASSERT_EQUAL_INT((int)PIDStatus::InvalidReading, (int)badNumber.status);
    TEST_ASSERT_FLOAT_WITHIN(1e-12, originalOutput, a.lastAppliedOutput());
    TEST_ASSERT_FLOAT_WITHIN(1e-12, originalIntegral, a.integralContribution());

    const PIDReading next = reading(4.5, PIDUnit::Millimeters, 1040);
    const PIDUpdate recovered = a.update(next, 5.0, PIDUnit::Millimeters, 0.02, true);
    const PIDUpdate baseline = reference.update(next, 5.0, PIDUnit::Millimeters, 0.02, true);
    TEST_ASSERT_TRUE(recovered.shouldApply);
    TEST_ASSERT_FLOAT_WITHIN(1e-12, baseline.output, recovered.output);
    TEST_ASSERT_FLOAT_WITHIN(1e-12, baseline.integralContribution, recovered.integralContribution);
}

void test_scrum36_scenario3_rejects_configuration_units_target_and_safety() {
    PIDConfig invalid = samplePID(PIDVariable::Pressure, PIDUnit::Millimeters);
    SmoothPID bad(invalid);
    TEST_ASSERT_FALSE(bad.configValid());
    TEST_ASSERT_EQUAL_INT((int)PIDStatus::InvalidConfiguration,
                          (int)bad.update(reading(10), 20, PIDUnit::Millimeters, 0.02, true).status);

    SmoothPID pid(samplePID());
    const PIDUpdate wrongUnit = pid.update(reading(1.0, PIDUnit::Newtons),
                                           5.0, PIDUnit::Millimeters, 0.02, true);
    TEST_ASSERT_EQUAL_INT((int)PIDStatus::UnitMismatch, (int)wrongUnit.status);
    TEST_ASSERT_FALSE(wrongUnit.shouldApply);
    const PIDUpdate invalidTarget = pid.update(reading(1.0),
                        std::numeric_limits<double>::infinity(), PIDUnit::Millimeters, 0.02, true);
    TEST_ASSERT_EQUAL_INT((int)PIDStatus::InvalidTarget, (int)invalidTarget.status);
    const PIDUpdate blocked = pid.update(reading(1.0), 5.0, PIDUnit::Millimeters, 0.02, false);
    TEST_ASSERT_EQUAL_INT((int)PIDStatus::SafetyBlocked, (int)blocked.status);
    TEST_ASSERT_FALSE(pid.hasOutput());
}

void test_scrum36_scenario3_numeric_overflow_does_not_look_like_saturation() {
    PIDConfig config = samplePID();
    config.kp = 1e308;
    config.ki = 1e308;
    config.kd = 0.0;
    SmoothPID pid(config);
    TEST_ASSERT_TRUE(pid.configValid());
    const PIDUpdate u = pid.update(reading(-1e308), 1e308,
                                    PIDUnit::Millimeters, 0.02, true);
    TEST_ASSERT_EQUAL_INT((int)PIDStatus::NonFiniteComputation, (int)u.status);
    TEST_ASSERT_FALSE(u.shouldApply);
    TEST_ASSERT_FALSE(pid.hasOutput());
    TEST_ASSERT_FLOAT_WITHIN(1e-12, 0.0, pid.integralContribution());
}
