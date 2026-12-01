#pragma once
#include <unity.h>
#include "PositionMeasurement.h"
#include <cmath>
#include <limits>
using namespace palm;

inline CalibrationConfig positionConfig() {
    return {SensorUnit::Millimeters, 0, 1000, 0, 100, 0.5};
}
inline void calibratePosition(SensorCalibration& calibration) {
    const ReferencePoint refs[] = {{0, 0}, {500, 50}, {1000, 100}};
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::Valid,
                          (int)calibration.calibrate(refs, 3));
}
