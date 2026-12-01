#include "contact.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace palm::contact;

// Illustrative simulation values, NOT approved robot limits.
Config config() { return {"load_1", Unit::Newton, 0.0, 100.0, 20.0, 80.0, 100}; }
Reading reading(double value = 50.0) {
    return {"load_1", Unit::Newton, value, 1000, true, true};
}
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

int main() {
    int passed = 0;
    int failed = 0;
    int boundary_cases = 0;
    int boundary_errors = 0;
    double max_value_error = 0.0;
    const auto test = [&](const std::string& name, auto body) {
        try {
            body(); ++passed;
            std::cout << "PASS: " << name << '\n';
        } catch (const std::exception& error) {
            ++failed;
            std::cout << "FAIL: " << name << ": " << error.what() << '\n';
        }
    };

    test("calibrated value and metadata preserved", [&] {
        ContactMonitor monitor(config());
        const auto input = reading(42.5);
        const auto out = monitor.evaluate(input, 1000);
        require(out.measurement_valid && out.contact_ok, "valid contact rejected");
        require(out.reading.value.has_value(), "measurement lost");
        max_value_error = std::abs(*out.reading.value - 42.5);
        require(max_value_error == 0.0, "calibrated input changed");
        require(out.reading.channel_id == input.channel_id &&
                out.reading.unit == input.unit && out.reading.timestamp_ms == input.timestamp_ms &&
                out.reading.quality_valid && out.reading.calibrated, "metadata changed");
    });

    struct Boundary { double value; Status status; bool valid; bool ok; };
    const Boundary boundaries[] = {
        {-0.1, Status::OutOfSensorRange, false, false},
        {0.0, Status::InsufficientContact, true, false},
        {19.9, Status::InsufficientContact, true, false},
        {20.0, Status::Acceptable, true, true},
        {20.1, Status::Acceptable, true, true},
        {50.0, Status::Acceptable, true, true},
        {79.9, Status::Acceptable, true, true},
        {80.0, Status::Acceptable, true, true},
        {80.1, Status::ExcessiveLoad, true, false},
        {100.0, Status::ExcessiveLoad, true, false},
        {100.1, Status::OutOfSensorRange, false, false}
    };
    for (const auto& b : boundaries) {
        test("boundary input " + std::to_string(b.value), [&] {
            const auto out = ContactMonitor(config()).evaluate(reading(b.value), 1000);
            ++boundary_cases;
            const bool correct = out.status == b.status &&
                out.measurement_valid == b.valid && out.contact_ok == b.ok;
            if (!correct) ++boundary_errors;
            require(correct, "incorrect status, measurement validity, or contact decision");
        });
    }

    const auto invalid = [&](const std::string& name, auto mutate, Status expected) {
        test(name, [&] {
            auto r = reading(); mutate(r);
            const auto out = ContactMonitor(config()).evaluate(r, 1000);
            require(out.status == expected, "wrong invalid status");
            require(!out.measurement_valid && !out.contact_ok, "invalid feedback counted as contact");
        });
    };
    invalid("missing reading is not zero", [](Reading& r) { r.value.reset(); }, Status::Missing);
    invalid("invalid quality rejected", [](Reading& r) { r.quality_valid = false; }, Status::InvalidQuality);
    invalid("uncalibrated input rejected", [](Reading& r) { r.calibrated = false; }, Status::Uncalibrated);
    invalid("NaN rejected", [](Reading& r) { r.value = std::numeric_limits<double>::quiet_NaN(); }, Status::NonFinite);
    invalid("positive infinity rejected", [](Reading& r) { r.value = std::numeric_limits<double>::infinity(); }, Status::NonFinite);
    invalid("negative infinity rejected", [](Reading& r) { r.value = -std::numeric_limits<double>::infinity(); }, Status::NonFinite);
    invalid("wrong channel rejected", [](Reading& r) { r.channel_id = "load_2"; }, Status::WrongChannel);
    invalid("wrong unit rejected", [](Reading& r) { r.unit = Unit::Kilopascal; }, Status::WrongUnit);
    invalid("negative timestamp rejected", [](Reading& r) { r.timestamp_ms = -1; }, Status::InvalidTimestamp);
    invalid("future timestamp rejected", [](Reading& r) { r.timestamp_ms = 1001; }, Status::InvalidTimestamp);

    test("negative evaluation time rejected", [] {
        const auto out = ContactMonitor(config()).evaluate(reading(), -1);
        require(out.status == Status::InvalidTimestamp && !out.contact_ok, "negative now accepted");
    });
    test("exact freshness limit accepted", [] {
        const auto out = ContactMonitor(config()).evaluate(reading(), 1100);
        require(out.contact_ok, "freshness boundary rejected");
    });
    test("stale reading rejected one millisecond beyond limit", [] {
        const auto out = ContactMonitor(config()).evaluate(reading(), 1101);
        require(out.status == Status::Stale && !out.measurement_valid && !out.contact_ok,
                "stale reading permitted");
    });
    test("large monotonic time does not overflow age calculation", [] {
        auto r = reading(); r.timestamp_ms = 0;
        const auto out = ContactMonitor(config()).evaluate(r, std::numeric_limits<std::int64_t>::max());
        require(out.status == Status::Stale && !out.contact_ok, "large age mishandled");
    });
    test("pressure channel evaluated without force conversion", [] {
        auto c = config(); c.channel_id = "pressure_1"; c.unit = Unit::Kilopascal;
        auto r = reading(); r.channel_id = c.channel_id; r.unit = c.unit;
        const auto out = ContactMonitor(c).evaluate(r, 1000);
        require(out.contact_ok && out.reading.unit == Unit::Kilopascal, "pressure channel failed");
        require(*out.reading.value == 50.0, "pressure input unexpectedly converted");
    });
    test("independent channels do not overwrite each other", [] {
        auto c = config(); c.channel_id = "load_2";
        auto r = reading(10.0); r.channel_id = c.channel_id;
        const auto a = ContactMonitor(config()).evaluate(reading(), 1000);
        const auto b = ContactMonitor(c).evaluate(r, 1000);
        require(a.contact_ok && !b.contact_ok && b.status == Status::InsufficientContact, "channels mixed");
    });
    test("valid zero measurement remains distinct from missing data", [] {
        const auto out = ContactMonitor(config()).evaluate(reading(0.0), 1000);
        require(out.measurement_valid && out.reading.value.has_value() &&
                out.status == Status::InsufficientContact && !out.contact_ok, "zero treated as missing");
    });
    test("new valid reading updates stateless result without clearing upstream faults", [] {
        ContactMonitor m(config());
        require(!m.evaluate(reading(), 1101).contact_ok, "stale data accepted");
        auto fresh = reading(); fresh.timestamp_ms = 1101;
        require(m.evaluate(fresh, 1101).contact_ok, "fresh data rejected");
        // This monitor owns no motion state or fault latch; recovery belongs upstream.
    });

    const auto bad_config = [&](const std::string& name, auto mutate) {
        test(name, [&] {
            auto c = config(); mutate(c);
            bool threw = false;
            try { ContactMonitor monitor(c); }
            catch (const std::invalid_argument&) { threw = true; }
            require(threw, "invalid configuration accepted");
        });
    };
    bad_config("reject empty channel", [](Config& c) { c.channel_id.clear(); });
    bad_config("reject unknown unit", [](Config& c) { c.unit = static_cast<Unit>(99); });
    bad_config("reject reversed sensor range", [](Config& c) { c.sensor_min = 101; });
    bad_config("reject zero sensor span", [](Config& c) { c.sensor_max = 0; });
    bad_config("reject reversed operating limits", [](Config& c) { c.contact_min = 81; });
    bad_config("reject zero operating span", [](Config& c) { c.contact_min = 80; });
    bad_config("reject operating minimum below sensor range", [](Config& c) { c.contact_min = -1; });
    bad_config("reject operating maximum above sensor range", [](Config& c) { c.contact_max = 101; });
    bad_config("reject zero freshness limit", [](Config& c) { c.max_age_ms = 0; });
    bad_config("reject negative freshness limit", [](Config& c) { c.max_age_ms = -1; });
    bad_config("reject non-finite sensor minimum", [](Config& c) { c.sensor_min = std::numeric_limits<double>::quiet_NaN(); });
    bad_config("reject non-finite sensor maximum", [](Config& c) { c.sensor_max = std::numeric_limits<double>::infinity(); });
    bad_config("reject non-finite operating minimum", [](Config& c) { c.contact_min = std::numeric_limits<double>::quiet_NaN(); });
    bad_config("reject non-finite operating maximum", [](Config& c) { c.contact_max = std::numeric_limits<double>::infinity(); });

    std::cout << "\nBoundary cases: " << boundary_cases
              << "; incorrect decisions: " << boundary_errors
              << "\nCalibrated-input preservation error (N): " << max_value_error
              << "\nFreshness test: accepted at age 100 ms; stale at 101 ms"
              << "\n" << passed << " passed, " << failed << " failed\n";
    return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
