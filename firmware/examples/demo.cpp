#include "ControlLogger.h"
#include "SensorCalibration.h"

#include <fstream>
#include <iostream>
#include <limits>

using namespace palm;

int main(int argc, char** argv) {
    const char* filename = argc > 1 ? argv[1] : "sample_run.csv";
    std::ofstream csv(filename);
    if (!csv) {
        std::cerr << "Could not open output file: " << filename << '\n';
        return 1;
    }
    ControlLogger logger;
    csv << ControlLogger::csvHeader() << '\n';

    const CalibrationConfig cfg = {
        SensorUnit::Millimeters, 0.0, 1000.0, 0.0, 100.0, 0.5};
    SensorCalibration position(cfg);
    const ReferencePoint refs[] = {{0.0, 0.0}, {500.0, 50.0}, {1000.0, 100.0}};
    if (position.calibrate(refs, 3) != CalibrationStatus::Valid) return 2;

    for (unsigned i = 0; i < 4; ++i) {
        const std::uint32_t tick = 1000 + i * 100;
        const Measurement measurement = position.convert(200.0 + i * 10, tick);
        ControlSnapshot snapshot = {
            tick,
            {"upper_position", unitName(measurement.unit), measurement.timestampMs,
             measurement.value, measurement.valid() ? FieldQuality::Valid : FieldQuality::Invalid},
            {"lower_load", "N", tick, 200.0 + i * 2.0, FieldQuality::Valid},
            {"centering", "mm", tick, i == 2 ? 0.0 : -1.0,
             i == 2 ? FieldQuality::Unavailable : FieldQuality::Valid},
            {"translation_pid", "pwm", tick, 10.0 + i, FieldQuality::Valid},
            i == 3 ? RobotState::Fault : (i == 0 ? RobotState::Idle : RobotState::Climbing),
            i == 3 ? "SIMULATED_SENSOR_FAULT" : ""};
        if (i == 2) logger.markDropped(); // Simulate one missed sample cycle.
        char line[512];
        if (!logger.encode(snapshot, line, sizeof(line))) return 3;
        csv << line << '\n';
        if (!csv) {
            logger.markDropped();
            std::cerr << "CSV write failed\n";
            return 4;
        }
    }
    csv.close();
    if (!csv) return 5;
    std::cout << "Created " << filename << " with " << logger.recordedSamples()
              << " records, " << logger.droppedSamples() << " simulated dropped cycle.\n";
}
