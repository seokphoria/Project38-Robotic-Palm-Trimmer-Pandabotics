#include <unity.h>
#include "ControlLogger.h"
#include "SensorCalibration.h"
#include <cmath>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using namespace palm;

void setUp(void) {}
void tearDown(void) {}

static ControlSnapshot sample(std::uint32_t tick, RobotState state) {
    return {tick,
            {"upper_position", "mm", tick, 42.75, FieldQuality::Valid},
            {"lower_load", "N", tick, 185.5, FieldQuality::Valid},
            {"centering", "mm", tick, -1.25, FieldQuality::Valid},
            {"translation_pid", "pwm", tick, 63, FieldQuality::Valid},
            state, ""};
}

static std::vector<std::string> columns(const std::string& line) {
    std::vector<std::string> result;
    std::stringstream stream(line);
    std::string cell;
    while (std::getline(stream, cell, ',')) result.push_back(cell);
    return result;
}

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

void test_scrum10_to_scrum13_calibrated_reading_in_csv() {
    SensorCalibration pos({SensorUnit::Millimeters, 0, 1023, 0, 100, 0.5});
    const ReferencePoint refs[] = {{0, 0}, {511.5, 50}, {1023, 100}};
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::Valid, (int)pos.calibrate(refs, 3));
    const Measurement measurement = pos.convert(511.5, 5555);
    TEST_ASSERT_TRUE(measurement.valid());
    ControlSnapshot s = sample(5555, RobotState::Idle);
    s.position.value = measurement.value;
    s.position.timestampMs = measurement.timestampMs;
    s.position.unit = unitName(measurement.unit);
    s.position.quality = measurement.valid() ? FieldQuality::Valid : FieldQuality::Invalid;
    ControlLogger logger;
    char line[512];
    TEST_ASSERT_TRUE(logger.encode(s, line, sizeof(line)));
    const auto row = columns(line);
    TEST_ASSERT_EQUAL_STRING("5555", row[4].c_str());
    TEST_ASSERT_EQUAL_STRING("VALID", row[5].c_str());
    TEST_ASSERT_EQUAL_STRING("50.000000", row[6].c_str());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_scrum13_scenario1_complete_record);
    RUN_TEST(test_scrum13_scenario2_invalid_not_zero);
    RUN_TEST(test_scrum13_scenario3_state_fault_order_and_drops);
    RUN_TEST(test_scrum10_to_scrum13_calibrated_reading_in_csv);
    return UNITY_END();
}
