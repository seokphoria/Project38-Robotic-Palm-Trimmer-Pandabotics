#include "fixtures.h"
#include "ControlLogger.h"
#include <string>

void test_scrum22_integration_invalid_position_is_logged_as_fault_not_zero() {
    SensorCalibration position(positionConfig());
    calibratePosition(position);
    const PositionChannelConfig configs[] = {{"upper_translation", &position, 50, true}};
    PositionSensorArray array(configs, 1);
    const RawPositionSample sample[] = {{"upper_translation", 500, 1000, true}};
    PositionReading readings[1];
    TEST_ASSERT_TRUE(array.snapshot(sample, 1, 1060, readings, 1));
    TEST_ASSERT_FALSE(array.requiredChannelsUsable(readings, 1));
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::Stale, (int)readings[0].quality);

    // Integration is illustrative only: the actual safety supervisor must
    // independently enforce actuator inhibit on physical hardware.
    const ControlSnapshot logSample = {
        1060,
        {readings[0].channelId, "mm", readings[0].timestampMs,
         readings[0].positionMm, FieldQuality::Invalid},
        {"lower_load", "N", 1060, 100.0, FieldQuality::Valid},
        {"centering", "mm", 1060, 0.0, FieldQuality::Unavailable},
        {"translation_pid", "pwm", 1060, 0.0, FieldQuality::Unavailable},
        RobotState::Fault,
        "POSITION_STALE"
    };
    ControlLogger logger;
    char csv[512];
    TEST_ASSERT_TRUE(logger.encode(logSample, csv, sizeof(csv)));
    const std::string line(csv);
    TEST_ASSERT_TRUE(line.find("upper_translation,mm,1000,INVALID,") != std::string::npos);
    TEST_ASSERT_TRUE(line.find("FAULT") != std::string::npos);
    TEST_ASSERT_TRUE(line.find("POSITION_STALE") != std::string::npos);
}
