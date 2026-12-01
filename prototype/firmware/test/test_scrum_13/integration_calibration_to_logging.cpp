#include "fixtures.h"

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
