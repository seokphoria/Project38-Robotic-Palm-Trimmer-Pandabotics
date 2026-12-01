#include "fixtures.h"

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
