#include "fixtures.h"

void test_scrum10_scenario3_convert_with_quality_and_timestamp() {
    SensorCalibration sensor(positionConfig());
    const ReferencePoint refs[] = {{0, 0}, {511.5, 50}, {1023, 100}};
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::Valid, (int)sensor.calibrate(refs, 3));
    const Measurement ok = sensor.convert(511.5, 12345);
    TEST_ASSERT_TRUE(ok.valid());
    TEST_ASSERT_EQUAL_UINT32(12345, ok.timestampMs);
    TEST_ASSERT_EQUAL_STRING("mm", unitName(ok.unit));
    TEST_ASSERT_TRUE(std::fabs(ok.value - 50) < 0.001);

    const Measurement out = sensor.convert(1100, 12346);
    TEST_ASSERT_FALSE(out.valid());
    TEST_ASSERT_EQUAL_INT((int)MeasurementQuality::RawOutOfRange, (int)out.quality);
    TEST_ASSERT_TRUE(std::isnan(out.value));
    const Measurement invalid = sensor.convert(std::numeric_limits<double>::quiet_NaN(), 12347);
    TEST_ASSERT_EQUAL_INT((int)MeasurementQuality::InvalidRaw, (int)invalid.quality);
}
