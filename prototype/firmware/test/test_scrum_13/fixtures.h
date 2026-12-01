#pragma once
#include <unity.h>
#include "ControlLogger.h"
#include "SensorCalibration.h"
#include <cmath>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using namespace palm;


static ControlSnapshot sample(std::uint32_t tick, RobotState state) {
    return {tick,
            {"upper_position", "mm", tick, 42.75, FieldQuality::Valid},
            {"lower_load", "N", tick, 185.5, FieldQuality::Valid},
            {"centering", "mm", tick, -1.25, FieldQuality::Valid},
            {"translation_pid", "pwm", tick, 63, FieldQuality::Valid},
            state, ""};
}

static std::vector<std::string> columns(const std::string& line) {
    std::vector<std::string> result;
    std::stringstream stream(line);
    std::string cell;
    while (std::getline(stream, cell, ',')) result.push_back(cell);
    return result;
}

