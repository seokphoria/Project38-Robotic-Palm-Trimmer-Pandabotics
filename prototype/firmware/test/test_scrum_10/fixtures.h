#pragma once
#include <unity.h>
#include "SensorCalibration.h"
#include <cmath>
#include <limits>

using namespace palm;


static CalibrationConfig positionConfig() {
    return {SensorUnit::Millimeters, 0, 1023, 0, 100, 0.5};
}

