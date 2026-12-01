#include "fixtures.h"

void test_scrum13_scenario1_complete_record() {
    ControlLogger logger;
    char line[512];
    TEST_ASSERT_TRUE(logger.encode(sample(1000, RobotState::Idle), line, sizeof(line)));
    const auto header = columns(ControlLogger::csvHeader());
    const auto row = columns(line);
    TEST_ASSERT_EQUAL_UINT32(26, header.size());
    TEST_ASSERT_EQUAL_UINT32(header.size(), row.size());
    TEST_ASSERT_EQUAL_STRING("1", row[0].c_str());
    TEST_ASSERT_EQUAL_STRING("upper_position", row[2].c_str());
    TEST_ASSERT_EQUAL_STRING("mm", row[3].c_str());
    TEST_ASSERT_EQUAL_STRING("N", row[8].c_str());
    TEST_ASSERT_EQUAL_STRING("IDLE", row[22].c_str());
    TEST_ASSERT_EQUAL_STRING("1", row[23].c_str());
}
