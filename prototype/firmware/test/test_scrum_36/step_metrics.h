#pragma once
#include <cmath>
#include <cstdint>
#include <vector>

// Desktop acceptance-test helper. Not linked into production firmware.
struct StepPoint {
    std::uint32_t elapsedMs;
    double observed;
    double output;
    bool saturated;
};

struct StepMetrics {
    bool reached10Percent;
    bool reached90Percent;
    bool settled;
    std::uint32_t riseTimeMs;          // First 90% crossing minus first 10% crossing
    std::uint32_t settlingTimeMs;      // First sample after LAST exit of tolerance band
    double overshootPercent;
    double finalAbsoluteError;
    std::uint32_t saturationDurationMs;
};

inline bool calculateStepMetrics(const std::vector<StepPoint>& points,
                                 double initialValue, double target,
                                 double settleTolerance,
                                 StepMetrics* result) {
    if (!result || points.size() < 2 || !std::isfinite(initialValue) ||
        !std::isfinite(target) || std::fabs(target - initialValue) < 1e-9 ||
        !std::isfinite(settleTolerance) || settleTolerance <= 0.0) return false;

    const double amplitude = target - initialValue;
    const double sign = amplitude > 0.0 ? 1.0 : -1.0;
    const double absAmplitude = std::fabs(amplitude);
    const double threshold10 = 0.10 * absAmplitude;
    const double threshold90 = 0.90 * absAmplitude;
    bool has10 = false;
    bool has90 = false;
    std::uint32_t first10 = 0;
    std::uint32_t first90 = 0;
    std::size_t lastOutside = 0;
    bool anyOutside = false;
    double peakOvershoot = 0.0;
    std::uint32_t saturatedMs = 0;

    for (std::size_t i = 0; i < points.size(); ++i) {
        const StepPoint& p = points[i];
        if (!std::isfinite(p.observed) || !std::isfinite(p.output) ||
            (i > 0 && points[i-1].elapsedMs >= p.elapsedMs)) return false;
        const double progress = (p.observed - initialValue) * sign;
        if (!has10 && progress >= threshold10) { has10 = true; first10 = p.elapsedMs; }
        if (!has90 && progress >= threshold90) { has90 = true; first90 = p.elapsedMs; }
        const double over = (p.observed - target) * sign;
        if (over > peakOvershoot) peakOvershoot = over;
        if (std::fabs(target - p.observed) > settleTolerance) {
            anyOutside = true;
            lastOutside = i;
        }
        if (i > 0 && points[i-1].saturated)
            saturatedMs += (p.elapsedMs - points[i-1].elapsedMs);
    }
    const bool settled = !anyOutside || (lastOutside + 1 < points.size());
    *result = {has10, has90, settled,
               (has10 && has90 && first90 >= first10) ? first90 - first10 : 0u,
               settled ? (anyOutside ? points[lastOutside + 1].elapsedMs : 0u) : 0u,
               100.0 * peakOvershoot / absAmplitude,
               std::fabs(target - points.back().observed), saturatedMs};
    return true;
}
