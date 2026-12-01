#include "fixtures.h"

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
