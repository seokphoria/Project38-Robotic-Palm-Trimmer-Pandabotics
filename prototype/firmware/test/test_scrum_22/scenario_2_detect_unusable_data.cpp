#include "fixtures.h"

void test_scrum22_scenario2_unusable_data_blocks_dependent_control() {
    SensorCalibration position(positionConfig());
    calibratePosition(position);
    const PositionChannelConfig configs[] = {{"upper_translation", &position, 50, true}};
    PositionSensorArray array(configs, 1);
    PositionReading reading[1];
    PositionValidationMetrics metrics;
    const RawPositionSample good[] = {{"upper_translation", 500, 1000, true}};
    TEST_ASSERT_TRUE(array.snapshot(good, 1, 1050, reading, 1)); // T_sensor boundary valid.
    TEST_ASSERT_TRUE(array.requiredChannelsUsable(reading, 1));
    metrics.observe(reading, 1, 1050);

    // First validation cycle after T_sensor is exceeded: STALE, not valid zero.
    TEST_ASSERT_TRUE(array.snapshot(good, 1, 1051, reading, 1));
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::Stale, (int)reading[0].quality);
    TEST_ASSERT_TRUE(std::isnan(reading[0].positionMm));
    TEST_ASSERT_FALSE(array.requiredChannelsUsable(reading, 1));
    metrics.observe(reading, 1, 1051);
    TEST_ASSERT_EQUAL_UINT32(1, metrics.lastUpdateIntervalMs);
    TEST_ASSERT_EQUAL_UINT32(1051, metrics.firstInvalidDetectedAtMs);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.5, metrics.validSampleFraction());
    // Known stale onset at 1051, detected in that cycle: 0 ms simulation latency.
    TEST_ASSERT_EQUAL_UINT32(0, metrics.firstInvalidDetectedAtMs - 1051);

    const RawPositionSample disconnected[] = {{"upper_translation", 500, 1060, false}};
    TEST_ASSERT_TRUE(array.snapshot(disconnected, 1, 1060, reading, 1));
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::Disconnected, (int)reading[0].quality);
    TEST_ASSERT_FALSE(array.requiredChannelsUsable(reading, 1));

    const RawPositionSample outOfRange[] = {{"upper_translation", 1100, 1070, true}};
    TEST_ASSERT_TRUE(array.snapshot(outOfRange, 1, 1070, reading, 1));
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::OutOfRange, (int)reading[0].quality);
    TEST_ASSERT_FALSE(array.requiredChannelsUsable(reading, 1));

    TEST_ASSERT_TRUE(array.snapshot(nullptr, 0, 1080, reading, 1));
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::Missing, (int)reading[0].quality);
    TEST_ASSERT_FALSE(array.requiredChannelsUsable(reading, 1));

    const RawPositionSample duplicate[] = {
        {"upper_translation", 500, 1090, true},
        {"upper_translation", 501, 1090, true}
    };
    TEST_ASSERT_TRUE(array.snapshot(duplicate, 2, 1090, reading, 1));
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::DuplicateSample, (int)reading[0].quality);
    TEST_ASSERT_FALSE(array.requiredChannelsUsable(reading, 1));
}

void test_scrum22_scenario2_invalid_calibration_and_optional_channel() {
    SensorCalibration position(positionConfig());
    const PositionChannelConfig required[] = {{"required", &position, 50, true}};
    PositionSensorArray a(required, 1);
    const RawPositionSample sample[] = {{"required", 500, 100, true}};
    PositionReading readings[1];
    TEST_ASSERT_TRUE(a.snapshot(sample, 1, 101, readings, 1));
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::Uncalibrated, (int)readings[0].quality);
    TEST_ASSERT_FALSE(a.requiredChannelsUsable(readings, 1));
    calibratePosition(position);

    const PositionChannelConfig optional[] = {
        {"required", &position, 50, true}, {"optional", &position, 50, false}
    };
    PositionSensorArray b(optional, 2);
    PositionReading both[2];
    TEST_ASSERT_TRUE(b.snapshot(sample, 1, 101, both, 2));
    TEST_ASSERT_TRUE(both[0].valid());
    TEST_ASSERT_EQUAL_INT((int)PositionQuality::Missing, (int)both[1].quality);
    TEST_ASSERT_TRUE(b.requiredChannelsUsable(both, 2));
}
