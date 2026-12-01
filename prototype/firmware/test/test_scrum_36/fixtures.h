#pragma once
#include <unity.h>
#include "SmoothPID.h"
#include <cmath>
#include <limits>

using namespace palm;

inline PIDConfig samplePID(PIDVariable variable = PIDVariable::Position,
                           PIDUnit unit = PIDUnit::Millimeters) {
    return { variable, unit, 2.0, 4.0, 0.15,
             -20.0, 20.0, -12.0, 12.0, 0.05 };
}

inline PIDReading reading(double value, PIDUnit unit = PIDUnit::Millimeters,
                          std::uint32_t t = 1000, bool valid = true) {
    return {value, unit, t, valid};
}
