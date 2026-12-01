// PC-only simulation. Does NOT operate motors or read physical sensors.
// PlatformIO Native: pio run -e native -t exec
#include "SensorCalibration.h"
#include "ControlLogger.h"

#include <iostream>
#include <limits>

using namespace palm;

#ifndef PIO_UNIT_TESTING
int main() {
    const CalibrationConfig posCfg =
        {SensorUnit::Millimeters, 0.0, 1023.0, 0.0, 100.0, 0.5};
    const CalibrationConfig loadCfg =
        {SensorUnit::Newtons, 0.0, 10000.0, 0.0, 500.0, 2.0};
    SensorCalibration position(posCfg);
    SensorCalibration load(loadCfg);
    const ReferencePoint posRefs[] = {{0, 0}, {511.5, 50}, {1023, 100}};
    const ReferencePoint loadRefs[] = {{100, 10}, {200, 20}, {300, 30}};
    if (position.calibrate(posRefs, 3) != CalibrationStatus::Valid ||
        load.calibrate(loadRefs, 3) != CalibrationStatus::Valid) {
        std::cerr << "Calibration rejected; no automatic control allowed.\n";
        return 1;
    }

    ControlLogger logger;
    std::cout << ControlLogger::csvHeader() << '\n';
    for (std::uint32_t i = 0; i < 3; ++i) {
        const std::uint32_t tick = 1000 + i * 100;
        const Measurement pos = position.convert(i == 2 ? 2000 : 511.5 + i * 10, tick);
        const Measurement force = load.convert(200 + i * 25, tick);
        const bool sensorReady = position.mayUseForAutomaticControl() &&
                                 load.mayUseForAutomaticControl() &&
                                 pos.valid() && force.valid();
        // Simulated state only: this is NOT an actuator control authorization.
        const RobotState state = !sensorReady ? RobotState::Fault :
                                 (i == 0 ? RobotState::Idle : RobotState::Climbing);
        const ControlSnapshot sample = {
            tick,
            {"upper_position", unitName(pos.unit), tick, pos.value,
             pos.valid() ? FieldQuality::Valid : FieldQuality::Invalid},
            {"lower_load", unitName(force.unit), tick, force.value,
             force.valid() ? FieldQuality::Valid : FieldQuality::Invalid},
            {"centering", "mm", tick,
             sensorReady ? -0.75 : std::numeric_limits<double>::quiet_NaN(),
             sensorReady ? FieldQuality::Valid : FieldQuality::Unavailable},
            {"translation_pid", "pwm", tick,
             sensorReady ? 12.0 : std::numeric_limits<double>::quiet_NaN(),
             sensorReady ? FieldQuality::Valid : FieldQuality::Unavailable},
            state,
            sensorReady ? "" : "SIMULATED_POSITION_OUT_OF_RANGE"
        };
        char line[512];
        if (!logger.encode(sample, line, sizeof(line))) {
            std::cerr << "CSV encoding failed\n";
            return 2;
        }
        std::cout << line << '\n';
        if (!std::cout) { logger.markDropped(); return 3; }
    }
    return 0;
}
#endif
