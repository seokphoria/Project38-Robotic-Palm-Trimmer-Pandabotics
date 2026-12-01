#include "descent.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace palm::descent;

struct FakeBackend final : MotionBackend {
    bool travelling = false;
    bool support_retained = false;
    double speed_mm_s = 0.0;
    int start_calls = 0;
    int hold_calls = 0;
    void start_descent(double speed) noexcept override {
        travelling = true;
        speed_mm_s = speed;
        ++start_calls;
    }
    void hold() noexcept override {
        travelling = false;
        speed_mm_s = 0.0;
        support_retained = true;
        ++hold_calls;
    }
};

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
Readiness ready() { return {true, true, true, true, false, false}; }
// Illustrative simulation settings only; these are not approved robot limits.
constexpr double max_speed = 10.0;
constexpr double speed = 5.0;

struct FailureCase {
    const char* name;
    bool Readiness::* field;
    bool bad_value;
    Reason expected;
};
const FailureCase failures[] = {
    {"communication loss", &Readiness::communication_ok, false, Reason::CommunicationLost},
    {"insufficient contact", &Readiness::support_ok, false, Reason::InsufficientSupport},
    {"invalid sensors", &Readiness::sensors_valid, false, Reason::InvalidSensors},
    {"lower travel boundary", &Readiness::descent_allowed, false, Reason::TravelLimit},
    {"active fault", &Readiness::active_fault, true, Reason::ActiveFault},
    {"emergency stop", &Readiness::emergency_stop, true, Reason::EmergencyStop}
};

int main() {
    int passed = 0;
    int failed = 0;
    const auto test = [&](const std::string& name, auto body) {
        try {
            body(); ++passed;
            std::cout << "PASS: " << name << '\n';
        } catch (const std::exception& error) {
            ++failed;
            std::cout << "FAIL: " << name << ": " << error.what() << '\n';
        }
    };

    test("startup requests hold", [] {
        FakeBackend b; DescentController c(b, max_speed);
        require(c.state() == State::Hold && !b.travelling, "startup moved");
        require(b.support_retained && b.hold_calls == 1, "hold not requested");
    });
    test("valid descent sends bounded positive speed", [] {
        FakeBackend b; DescentController c(b, max_speed);
        const auto result = c.request_descent(ready(), speed);
        require(result.accepted && result.reason == Reason::None, "valid request rejected");
        require(c.state() == State::Descending && b.travelling, "descent not started");
        require(b.speed_mm_s == speed && c.commanded_speed_mm_s() == speed, "wrong speed");
    });
    test("maximum permitted speed is accepted", [] {
        FakeBackend b; DescentController c(b, max_speed);
        require(c.request_descent(ready(), max_speed).accepted, "maximum rejected");
        require(b.speed_mm_s == max_speed, "maximum changed");
    });
    test("stop synchronously requests hold and does not restart", [] {
        FakeBackend b; DescentController c(b, max_speed);
        c.request_descent(ready(), speed); c.request_stop();
        require(c.state() == State::Hold && !b.travelling && b.support_retained, "stop failed");
        require(b.speed_mm_s == 0.0 && c.commanded_speed_mm_s() == 0.0, "speed not cleared");
        c.tick(ready());
        require(!b.travelling && b.start_calls == 1, "tick restarted travel");
    });
    test("repeated stop is allowed", [] {
        FakeBackend b; DescentController c(b, max_speed);
        c.request_stop(); c.request_stop();
        require(c.state() == State::Hold && !b.travelling, "stop changed state");
    });
    test("duplicate request does not resend start", [] {
        FakeBackend b; DescentController c(b, max_speed);
        c.request_descent(ready(), speed); c.request_descent(ready(), speed);
        require(b.start_calls == 1, "duplicate start");
    });
    test("permitted speed change reaches backend", [] {
        FakeBackend b; DescentController c(b, max_speed);
        c.request_descent(ready(), speed); c.request_descent(ready(), 2.0);
        require(b.start_calls == 2 && b.speed_mm_s == 2.0, "speed change missing");
    });

    for (const auto& f : failures) {
        test(std::string("reject descent: ") + f.name, [&] {
            FakeBackend b; DescentController c(b, max_speed);
            auto in = ready(); in.*(f.field) = f.bad_value;
            const auto result = c.request_descent(in, speed);
            require(!result.accepted && result.reason == f.expected, "wrong rejection");
            require(b.start_calls == 0 && !b.travelling && b.support_retained, "unsafe start");
            require(c.state() == State::Fault && c.reason() == f.expected, "fault missing");
        });
        test(std::string("stop ongoing descent: ") + f.name, [&] {
            FakeBackend b; DescentController c(b, max_speed);
            c.request_descent(ready(), speed);
            auto in = ready(); in.*(f.field) = f.bad_value;
            c.tick(in);
            require(!b.travelling && b.support_retained, "hold missing");
            require(c.state() == State::Fault && c.reason() == f.expected, "wrong fault");
            require(c.commanded_speed_mm_s() == 0.0, "speed not cleared");
            c.tick(ready());
            require(c.state() == State::Fault && b.start_calls == 1, "automatic recovery");
            require(!c.request_descent(ready(), speed).accepted, "latched fault allowed start");
            c.request_stop();
            require(c.state() == State::Fault && c.reason() == f.expected, "stop cleared fault");
            require(!c.reset_fault(in).accepted, "unsafe reset accepted");
            require(c.reset_fault(ready()).accepted, "valid reset rejected");
            require(c.state() == State::Hold && !b.travelling, "reset restarted motion");
            require(c.request_descent(ready(), speed).accepted, "fresh request rejected");
        });
    }

    const double bad_speeds[] = {0.0, -1.0, 10.1,
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()};
    int index = 0;
    for (double invalid_speed : bad_speeds) {
        test("reject invalid speed case " + std::to_string(++index), [=] {
            FakeBackend b; DescentController c(b, max_speed);
            c.request_descent(ready(), speed);
            const auto result = c.request_descent(ready(), invalid_speed);
            require(!result.accepted && result.reason == Reason::InvalidSpeed, "bad speed accepted");
            require(!b.travelling && c.state() == State::Fault, "bad request left travel active");
            require(c.commanded_speed_mm_s() == 0.0, "command not cleared");
        });
    }
    const double bad_limits[] = {0.0, -1.0,
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()};
    index = 0;
    for (double limit : bad_limits) {
        test("reject invalid speed configuration case " + std::to_string(++index), [=] {
            FakeBackend b;
            bool threw = false;
            try { DescentController c(b, limit); }
            catch (const std::invalid_argument&) { threw = true; }
            require(threw && !b.travelling && b.support_retained, "bad configuration not rejected with hold");
        });
    }
    test("idle not-ready snapshot cannot start descent", [] {
        FakeBackend b; DescentController c(b, max_speed);
        c.tick(Readiness{});
        require(c.state() == State::Hold && !b.travelling, "idle behavior incorrect");
    });
    test("emergency stop takes priority over other failures", [] {
        FakeBackend b; DescentController c(b, max_speed);
        Readiness in{}; in.emergency_stop = true; in.active_fault = true;
        c.tick(in);
        require(c.state() == State::Fault && c.reason() == Reason::EmergencyStop, "wrong priority");
    });
    test("unsafe duplicate descent request stops current travel", [] {
        FakeBackend b; DescentController c(b, max_speed);
        c.request_descent(ready(), speed);
        auto in = ready(); in.descent_allowed = false;
        require(!c.request_descent(in, speed).accepted && !b.travelling, "boundary bypassed");
    });
    std::cout << '\n' << passed << " passed, " << failed << " failed\n";
    return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
