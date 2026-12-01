#include "fixtures.h"

void test_scrum36_scenario2_output_clamp_and_anti_windup() {
    PIDConfig config = samplePID();
    config.kp = 5.0;
    config.ki = 12.0;
    config.kd = 0.0;
    config.outputMin = -1.0;
    config.outputMax = 1.0;
    config.integralMin = -3.0;
    config.integralMax = 3.0;
    SmoothPID pid(config);
    unsigned saturatedSteps = 0;
    for (unsigned i = 1; i <= 200; ++i) {
        const PIDUpdate update = pid.update(reading(0.0, PIDUnit::Millimeters, i * 20),
                                            100.0, PIDUnit::Millimeters, 0.02, true);
        TEST_ASSERT_TRUE(update.shouldApply);
        TEST_ASSERT_TRUE(update.output <= config.outputMax);
        TEST_ASSERT_TRUE(update.output >= config.outputMin);
        TEST_ASSERT_TRUE(update.integralHeld);
        if (update.saturated) ++saturatedSteps;
    }
    TEST_ASSERT_EQUAL_INT(200, (int)saturatedSteps);
    TEST_ASSERT_FLOAT_WITHIN(1e-10, 0.0, pid.integralContribution());
    TEST_ASSERT_TRUE(pid.integralContribution() <= config.integralMax);
    TEST_ASSERT_TRUE(pid.integralContribution() >= config.integralMin);
}

void test_scrum36_scenario2_recovers_when_error_reverses() {
    PIDConfig c = samplePID();
    c.kp = 0.2;
    c.ki = 3.0;
    c.kd = 0.0;
    c.outputMin = -2.0;
    c.outputMax = 2.0;
    c.integralMin = -1.5;
    c.integralMax = 1.5;
    SmoothPID pid(c);

    for (unsigned i = 1; i <= 200; ++i) {
        const PIDUpdate u = pid.update(reading(0.0, PIDUnit::Millimeters, 1000+i*10),
                                       20.0, PIDUnit::Millimeters, 0.01, true);
        TEST_ASSERT_TRUE(u.shouldApply);
        TEST_ASSERT_TRUE(std::fabs(pid.integralContribution()) <= 1.5);
    }
    // After saturation, changing target across the observation can reverse output
    // immediately, rather than waiting for a large accumulated integral to unwind.
    const PIDUpdate reverse = pid.update(reading(0.0, PIDUnit::Millimeters, 3010),
                                         -20.0, PIDUnit::Millimeters, 0.01, true);
    TEST_ASSERT_TRUE(reverse.shouldApply);
    TEST_ASSERT_TRUE(reverse.output < 0.0);
    TEST_ASSERT_TRUE(reverse.output >= c.outputMin);
    TEST_ASSERT_TRUE(std::fabs(pid.integralContribution()) <= 1.5);
}
