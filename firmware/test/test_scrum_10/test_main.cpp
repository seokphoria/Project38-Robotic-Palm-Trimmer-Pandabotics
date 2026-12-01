#include <unity.h>
#include "SensorCalibration.h"
#include <cmath>
#include <limits>

using namespace palm;

void setUp(void) {}
void tearDown(void) {}

static CalibrationConfig positionConfig() {
    return {SensorUnit::Millimeters, 0, 1023, 0, 100, 0.5};
}

void test_scrum10_scenario1_calibrate_references() {
    SensorCalibration sensor(positionConfig());
    TEST_ASSERT_FALSE(sensor.mayUseForAutomaticControl());
    const ReferencePoint refs[] = {{0, 0}, {511.5, 50}, {1023, 100}};
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::Valid,
                          (int)sensor.calibrate(refs, 3));
    TEST_ASSERT_TRUE(sensor.mayUseForAutomaticControl());
    TEST_ASSERT_EQUAL_STRING("mm", unitName(sensor.unit()));
    TEST_ASSERT_TRUE(sensor.maxObservedResidual() <= 0.5);
    TEST_ASSERT_TRUE(std::fabs(sensor.slope() * 511.5 + sensor.offset() - 50) < 0.001);

    const CalibrationConfig forceConfig = {SensorUnit::Newtons, 0, 10000, 0, 500, 2};
    SensorCalibration force(forceConfig);
    const ReferencePoint forceRefs[] = {{100, 10}, {200, 20}, {300, 30}};
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::Valid,
                          (int)force.calibrate(forceRefs, 3));
    TEST_ASSERT_EQUAL_STRING("N", unitName(force.unit()));
}

void test_scrum10_scenario2_reject_bad_references() {
    SensorCalibration sensor(positionConfig());
    const ReferencePoint refs[] = {{0, 0}, {511.5, 50}, {1023, 100}};
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::Valid, (int)sensor.calibrate(refs, 3));
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::MissingReferences,
                          (int)sensor.calibrate(nullptr, 0));
    TEST_ASSERT_FALSE(sensor.mayUseForAutomaticControl());
    const ReferencePoint inconsistent[] = {{0, 0}, {511.5, 10}, {1023, 100}};
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::ExcessResidual,
                          (int)sensor.calibrate(inconsistent, 3));
    const ReferencePoint outside[] = {{0, 0}, {511.5, 50}, {1100, 100}};
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::ReferenceOutOfRange,
                          (int)sensor.calibrate(outside, 3));
    TEST_ASSERT_EQUAL_UINT32(3, sensor.rejectionCount());
    TEST_ASSERT_FALSE(sensor.mayUseForAutomaticControl());
}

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

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_scrum10_scenario1_calibrate_references);
    RUN_TEST(test_scrum10_scenario2_reject_bad_references);
    RUN_TEST(test_scrum10_scenario3_convert_with_quality_and_timestamp);
    return UNITY_END();
}
