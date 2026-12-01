#include "fixtures.h"

void test_scrum22_scenario3_reference_accuracy_max_rms_and_rejection() {
    SensorCalibration position(positionConfig());
    calibratePosition(position);
    const PositionChannelConfig configs[] = {{"upper_translation", &position, 50, true}};
    PositionSensorArray array(configs, 1);
    const double raw[] = {0, 250, 500, 750, 1000};
    const double referenceMm[] = {0, 25, 50, 75, 100};
    PositionAccuracyPoint points[5];
    for (std::size_t i = 0; i < 5; ++i) {
        const RawPositionSample sample[] = {{"upper_translation", raw[i],
                                             static_cast<std::uint32_t>(1000 + i * 10), true}};
        PositionReading reading[1];
        TEST_ASSERT_TRUE(array.snapshot(sample, 1, sample[0].timestampMs, reading, 1));
        points[i] = {reading[0], referenceMm[i]};
    }
    PositionAccuracyMetrics stats;
    const double E_position = 0.5; // Example tolerance only; hardware team must approve.
    TEST_ASSERT_TRUE(checkPositionReferenceAccuracy(points, 5, E_position, &stats));
    TEST_ASSERT_EQUAL_UINT32(5, stats.testPoints);
    TEST_ASSERT_EQUAL_UINT32(5, stats.validPoints);
    TEST_ASSERT_FLOAT_WITHIN(0.0001, 0, stats.maxAbsoluteErrorMm);
    TEST_ASSERT_FLOAT_WITHIN(0.0001, 0, stats.rmsErrorMm);
    TEST_ASSERT_FLOAT_WITHIN(0.0001, 1, stats.validSampleFraction);

    // Add simulated reference error of 1.0 mm at one point: must fail E_position.
    points[2].referenceMm += 1.0;
    TEST_ASSERT_FALSE(checkPositionReferenceAccuracy(points, 5, E_position, &stats));
    TEST_ASSERT_FLOAT_WITHIN(0.0001, 1.0, stats.maxAbsoluteErrorMm);
    TEST_ASSERT_FLOAT_WITHIN(0.0001, std::sqrt(1.0 / 5.0), stats.rmsErrorMm);
    TEST_ASSERT_FALSE(stats.allWithinTolerance);

    // Invalid readings must not count as zero-mm accurate observations.
    points[2].measured.quality = PositionQuality::Disconnected;
    points[2].measured.positionMm = std::numeric_limits<double>::quiet_NaN();
    TEST_ASSERT_FALSE(checkPositionReferenceAccuracy(points, 5, E_position, &stats));
    TEST_ASSERT_EQUAL_UINT32(4, stats.validPoints);
    TEST_ASSERT_FLOAT_WITHIN(0.0001, 0.8, stats.validSampleFraction);
}
