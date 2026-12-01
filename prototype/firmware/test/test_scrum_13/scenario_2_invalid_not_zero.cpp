#include "fixtures.h"

void test_scrum13_scenario2_invalid_not_zero() {
    ControlLogger logger;
    char line[512];
    ControlSnapshot s = sample(1100, RobotState::Climbing);
    s.centering.quality = FieldQuality::Unavailable;
    s.centering.value = 0;
    s.pidOutput.quality = FieldQuality::Invalid;
    s.pidOutput.value = 0;
    TEST_ASSERT_TRUE(logger.encode(s, line, sizeof(line)));
    const auto row = columns(line);
    TEST_ASSERT_EQUAL_STRING("UNAVAILABLE", row[15].c_str());
    TEST_ASSERT_TRUE(row[16].empty());
    TEST_ASSERT_EQUAL_STRING("INVALID", row[20].c_str());
    TEST_ASSERT_TRUE(row[21].empty());
    ControlSnapshot nonfinite = sample(1200, RobotState::Fault);
    nonfinite.load.value = std::numeric_limits<double>::quiet_NaN();
    TEST_ASSERT_TRUE(logger.encode(nonfinite, line, sizeof(line)));
    const auto row2 = columns(line);
    TEST_ASSERT_EQUAL_STRING("INVALID", row2[10].c_str());
    TEST_ASSERT_TRUE(row2[11].empty());
}
