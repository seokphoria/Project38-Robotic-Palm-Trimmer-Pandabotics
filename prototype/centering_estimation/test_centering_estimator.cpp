#include "centering_estimator.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace palm::centering;
using Samples = std::array<Reading, 3>;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

// Independent forward model: intersect each inward sensor ray with a known circle.
// The implementation under test reconstructs a circumcircle from surface points.
Samples fixture(Vec2 center, double radius, double mount = 200.0) {
    Samples out{};
    const double pi = std::acos(-1.0);
    for (std::size_t i = 0; i < 3; ++i) {
        const double angle = 2*pi*static_cast<double>(i)/3;
        const Vec2 u{std::cos(angle), std::sin(angle)};
        const double projection = center.x*u.x + center.y*u.y;
        const double discriminant = radius*radius -
            (center.x*center.x + center.y*center.y - projection*projection);
        if (discriminant < 0) throw std::runtime_error("fixture ray misses trunk");
        const double near_surface_radial = projection + std::sqrt(discriminant);
        out[i] = {mount - near_surface_radial, 1000, true, true};
    }
    return out;
}

int main() {
    int passed = 0, failed = 0, reference_cases = 0, false_centered = 0;
    double max_center_error = 0, max_radius_error = 0;
    const auto test = [&](const std::string& name, auto body) {
        try { body(); ++passed; std::cout << "PASS: " << name << '\n'; }
        catch (const std::exception& e) {
            ++failed; std::cout << "FAIL: " << name << ": " << e.what() << '\n';
        }
    };

    test("hand-calculated equal 100 mm gaps yield centered 100 mm radius", [] {
        Samples readings{};
        for (auto& r : readings) r = {100.0, 1000, true, true};
        const auto out = CenteringEstimator().evaluate(readings, 1000);
        require(out.estimate.has_value(), "valid estimate missing");
        require(out.estimate->error_mm < 1e-9 && out.estimate->within_deadband, "not centered");
        require(std::abs(out.estimate->trunk_radius_mm - 100.0) < 1e-9, "wrong radius");
    });

    const Vec2 centers[] = {{0,0},{10,0},{-10,0},{0,10},{0,-10},
        {12,16},{-12,16},{12,-16},{-12,-16}};
    for (double radius : {60.0, 90.0, 120.0}) {
        for (const auto center : centers) {
            test("known circle R=" + std::to_string(radius) + " center=(" +
                 std::to_string(center.x) + "," + std::to_string(center.y) + ")", [&] {
                const auto out = CenteringEstimator().evaluate(fixture(center, radius), 1000);
                require(out.status == Status::Valid && out.estimate.has_value(), "reference rejected");
                const auto& e = *out.estimate;
                ++reference_cases;
                const double err = std::hypot(e.trunk_center_mm.x-center.x, e.trunk_center_mm.y-center.y);
                max_center_error = std::max(max_center_error, err);
                max_radius_error = std::max(max_radius_error, std::abs(e.trunk_radius_mm-radius));
                require(err < 1e-9 && std::abs(e.trunk_radius_mm-radius) < 1e-9, "reference mismatch");
                const double magnitude = std::hypot(center.x, center.y);
                if (magnitude > 0.5 && e.within_deadband) ++false_centered;
                require(e.within_deadband == (magnitude <= 0.5), "deadband classification wrong");
                require(e.correction_needed == !e.within_deadband, "correction flag wrong");
                if (magnitude > 0.5) {
                    require(std::abs(e.robot_correction_direction.x-center.x/magnitude) < 1e-9 &&
                            std::abs(e.robot_correction_direction.y-center.y/magnitude) < 1e-9,
                            "robot correction direction has wrong sign or magnitude");
                } else require(e.robot_correction_direction.x == 0 && e.robot_correction_direction.y == 0,
                               "deadband did not suppress correction");
            });
        }
    }

    test("inside deadband requests no motion", [] {
        const auto out = CenteringEstimator().evaluate(fixture({0.49,0},100),1000);
        require(out.estimate && out.estimate->within_deadband && !out.estimate->correction_needed,
                "inside deadband requested correction");
        require(out.estimate->robot_correction_direction.x == 0 &&
                out.estimate->robot_correction_direction.y == 0, "nonzero deadband output");
    });
    test("outside deadband requests correction", [] {
        const auto out = CenteringEstimator().evaluate(fixture({0.51,0},100),1000);
        require(out.estimate && out.estimate->correction_needed, "outside deadband ignored");
    });
    test("deadband boundary is inclusive for computed magnitude", [] {
        const auto data = fixture({0.5,0},100);
        const auto initial = CenteringEstimator().evaluate(data,1000);
        require(initial.estimate.has_value(), "missing initial estimate");
        Config c; c.deadband_mm = initial.estimate->error_mm;
        const auto out = CenteringEstimator(c).evaluate(data,1000);
        require(out.estimate && out.estimate->within_deadband && !out.estimate->correction_needed,
                "exact computed boundary rejected");
    });

    const auto invalid = [&](const std::string& name, auto mutate, Status expected) {
        test(name,[&] {
            auto data = fixture({0,0},100); mutate(data);
            const auto out = CenteringEstimator().evaluate(data,1000);
            require(out.status == expected && !out.estimate, "invalid data produced estimate or wrong status");
        });
    };
    for (std::size_t index=0; index<3; ++index) {
        invalid("missing channel " + std::to_string(index), [=](Samples& s) { s[index].gap_mm.reset(); }, Status::Missing);
        invalid("invalid quality channel " + std::to_string(index), [=](Samples& s) { s[index].quality_valid=false; }, Status::InvalidQuality);
        invalid("uncalibrated channel " + std::to_string(index), [=](Samples& s) { s[index].calibrated=false; }, Status::Uncalibrated);
    }
    invalid("NaN range", [](Samples& s) { s[0].gap_mm=std::numeric_limits<double>::quiet_NaN(); }, Status::NonFinite);
    invalid("infinite range", [](Samples& s) { s[0].gap_mm=std::numeric_limits<double>::infinity(); }, Status::NonFinite);
    invalid("negative gap", [](Samples& s) { s[0].gap_mm=-1; }, Status::OutOfRange);
    invalid("gap exceeds mount radius", [](Samples& s) { s[0].gap_mm=201; }, Status::OutOfRange);
    invalid("negative timestamp", [](Samples& s) { s[0].timestamp_ms=-1; }, Status::InvalidTimestamp);
    invalid("future timestamp", [](Samples& s) { s[0].timestamp_ms=1001; }, Status::InvalidTimestamp);
    invalid("stale sample", [](Samples& s) { s[0].timestamp_ms=899; }, Status::Stale);
    invalid("timestamp skew exceeds limit", [](Samples& s) { s[0].timestamp_ms=989; }, Status::Unsynchronized);
    invalid("collapsed surface points", [](Samples& s) { for(auto& r:s) r.gap_mm=200; }, Status::DegenerateGeometry);

    test("negative evaluation time rejected", [] {
        const auto out=CenteringEstimator().evaluate(fixture({0,0},100),-1);
        require(out.status==Status::InvalidTimestamp && !out.estimate, "negative time accepted");
    });
    test("maximum sample age accepted", [] {
        const auto out=CenteringEstimator().evaluate(fixture({0,0},100),1100);
        require(out.estimate.has_value(), "age boundary rejected");
    });
    test("sample skew boundary accepted", [] {
        auto data=fixture({0,0},100); data[0].timestamp_ms=990;
        require(CenteringEstimator().evaluate(data,1000).estimate.has_value(), "skew boundary rejected");
    });
    test("fitted radius outside allowed model rejected", [] {
        const auto out=CenteringEstimator().evaluate(fixture({0,0},150),1000);
        require(out.status==Status::OutsideModelLimits && !out.estimate, "large radius accepted");
    });
    test("fitted offset outside allowed model rejected", [] {
        const auto out=CenteringEstimator().evaluate(fixture({55,0},100),1000);
        require(out.status==Status::OutsideModelLimits && !out.estimate, "large offset accepted");
    });
    test("configured mount radius used", [] {
        Config c; c.mount_radius_mm=300;
        const auto out=CenteringEstimator(c).evaluate(fixture({10,0},100,300),1000);
        require(out.estimate && std::abs(out.estimate->trunk_center_mm.x-10)<1e-9, "mount radius ignored");
    });

    const auto bad_config=[&](const std::string& name, auto mutate) {
        test(name,[&] {
            Config c; mutate(c); bool threw=false;
            try { CenteringEstimator estimator(c); }
            catch(const std::invalid_argument&) { threw=true; }
            require(threw,"invalid model configuration accepted");
        });
    };
    bad_config("reject zero mount radius",[](Config& c){c.mount_radius_mm=0;});
    bad_config("reject non-finite mount radius",[](Config& c){c.mount_radius_mm=std::numeric_limits<double>::infinity();});
    bad_config("reject negative deadband",[](Config& c){c.deadband_mm=-1;});
    bad_config("reject non-finite deadband",[](Config& c){c.deadband_mm=std::numeric_limits<double>::quiet_NaN();});
    bad_config("reject invalid radius limits",[](Config& c){c.min_trunk_radius_mm=150;});
    bad_config("reject circle envelope reaching sensors",[](Config& c){c.max_trunk_radius_mm=160;});
    bad_config("reject nonpositive offset bound",[](Config& c){c.max_offset_mm=0;});
    bad_config("reject deadband beyond model offset",[](Config& c){c.deadband_mm=51;});
    bad_config("reject nonpositive geometry threshold",[](Config& c){c.min_twice_area_mm2=0;});
    bad_config("reject nonpositive freshness limit",[](Config& c){c.max_age_ms=0;});
    bad_config("reject negative skew limit",[](Config& c){c.max_skew_ms=-1;});
    bad_config("reject skew larger than freshness limit",[](Config& c){c.max_skew_ms=101;});

    std::cout << "\nKnown circle fixtures: " << reference_cases
              << "\nMaximum center reference error (mm): " << max_center_error
              << "\nMaximum radius reference error (mm): " << max_radius_error
              << "\nFalse-centered classifications in fixtures: " << false_centered
              << '\n' << passed << " passed, " << failed << " failed\n";
    return failed==0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
