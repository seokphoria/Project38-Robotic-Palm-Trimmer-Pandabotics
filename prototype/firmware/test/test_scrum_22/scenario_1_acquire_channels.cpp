#include "fixtures.h"

void test_scrum22_scenario1_all_configured_channels_with_units_time_quality() {
    SensorCalibration upper(positionConfig());
    SensorCalibration lower(positionConfig());
    calibratePosition(upper);
    calibratePosition(lower);
    const PositionChannelConfig configs[] = {
        {"upper_translation", &upper, 50, true},
        {"lower_translation", &lower, 50, true}
    };
    PositionSensorArray array(configs, 2);
    // Raw order deliberately differs from config order.
    const RawPositionSample samples[] = {
        {"lower_translation", 300, 998, true},
        {"upper_translation", 250, 997, true}
    };
    PositionReading readings[2];
    TEST_ASSERT_TRUE(array.snapshot(samples, 2, 1000, readings, 2));
    TEST_ASSERT_EQUAL_STRING("upper_translation", readings[0].channelId);
    TEST_ASSERT_EQUAL_STRING("lower_translation", readings[1].channelId);
    TEST_ASSERT_EQUAL_STRING("mm", unitName(readings[0].unit));
    TEST_ASSERT_EQUAL_UINT32(997, readings[0].timestampMs);
    TEST_ASSERT_EQUAL_UINT32(998, readings[1].timestampMs);
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::Valid, (int)readings[0].quality);
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::Valid, (int)readings[1].quality);
    TEST_ASSERT_FLOAT_WITHIN(0.0001, 25.0, readings[0].positionMm);
    TEST_ASSERT_FLOAT_WITHIN(0.0001, 30.0, readings[1].positionMm);
    TEST_ASSERT_TRUE(array.requiredChannelsUsable(readings, 2));
    TEST_ASSERT_FALSE(array.snapshot(samples, 2, 1000, readings, 1));
}
