#include "fixtures.h"

void test_scrum13_scenario3_state_fault_order_and_drops() {
    ControlLogger logger;
    char line[512];
    TEST_ASSERT_TRUE(logger.encode(sample(1000, RobotState::Idle), line, sizeof(line)));
    TEST_ASSERT_TRUE(logger.encode(sample(1100, RobotState::Climbing), line, sizeof(line)));
    TEST_ASSERT_EQUAL_UINT32(100, logger.lastSampleIntervalMs());
    logger.markDropped(); // Missed recording cycle.
    ControlSnapshot fault = sample(1200, RobotState::Fault);
    fault.faultCode = "LOAD_SENSOR_INVALID";
    TEST_ASSERT_TRUE(logger.encode(fault, line, sizeof(line)));
    const auto row = columns(line);
    TEST_ASSERT_EQUAL_STRING("3", row[0].c_str());
    TEST_ASSERT_EQUAL_STRING("FAULT", row[22].c_str());
    TEST_ASSERT_EQUAL_STRING("1", row[23].c_str());
    TEST_ASSERT_EQUAL_STRING("LOAD_SENSOR_INVALID", row[24].c_str());
    TEST_ASSERT_EQUAL_STRING("1", row[25].c_str());
    char tiny[8];
    TEST_ASSERT_FALSE(logger.encode(fault, tiny, sizeof(tiny)));
    TEST_ASSERT_EQUAL_UINT32(2, logger.droppedSamples());
    TEST_ASSERT_EQUAL_UINT32(3, logger.recordedSamples());
    TEST_ASSERT_TRUE(logger.encodedBytes() > 0);
}
