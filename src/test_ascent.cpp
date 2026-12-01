#include "ascent.hpp"
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace palm;

// Test double: records the commands rather than driving real hardware.
struct FakeBackend final : MotionBackend {
    bool travelling = false;
    bool support_retained = false;
    int start_calls = 0;
    int hold_calls = 0;
    void start_ascent() noexcept override {
        travelling = true;
        ++start_calls;
    }
    void hold() noexcept override {
        travelling = false;
        support_retained = true;
        ++hold_calls;
    }
};

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

Readiness ready() { return {true, true, true, true, false, false}; }

struct FailureCase {
    const char* name;
    bool Readiness::* field;
    bool bad_value;
    Reason expected;
};

const FailureCase failures[] = {
    {"communication loss", &Readiness::communication_ok, false, Reason::CommunicationLost},
    {"insufficient support", &Readiness::support_ok, false, Reason::InsufficientSupport},
    {"invalid sensors", &Readiness::sensors_valid, false, Reason::InvalidSensors},
    {"travel boundary", &Readiness::ascent_allowed, false, Reason::TravelLimit},
    {"active fault", &Readiness::active_fault, true, Reason::ActiveFault},
    {"emergency stop", &Readiness::emergency_stop, true, Reason::EmergencyStop}
};

int main() {
    int passed = 0;
    int failed = 0;
    const auto test = [&](const std::string& name, auto body) {
        try {
            body();
            ++passed;
            std::cout << "PASS: " << name << '\n';
        } catch (const std::exception& error) {
            ++failed;
            std::cout << "FAIL: " << name << ": " << error.what() << '\n';
        }
    };

    test("startup commands hold", [] {
        FakeBackend b; AscentController c(b);
        require(c.state() == State::Hold && !b.travelling, "startup must not travel");
        require(b.support_retained && b.hold_calls == 1, "startup must request hold");
    });
    test("valid start commands ascent", [] {
        FakeBackend b; AscentController c(b);
        auto result = c.request_ascent(ready());
        require(result.accepted && result.reason == Reason::None, "start rejected");
        require(c.state() == State::Ascending && b.travelling, "ascent not commanded");
        require(b.start_calls == 1, "wrong start count");
    });
    test("stop commands hold synchronously and does not restart", [] {
        FakeBackend b; AscentController c(b);
        c.request_ascent(ready());
        c.request_stop();
        require(!b.travelling && b.support_retained, "stop must request support-preserving hold");
        require(c.state() == State::Hold, "state must be HOLD");
        c.tick(ready());
        require(!b.travelling && b.start_calls == 1, "tick restarted motion");
    });
    test("repeated stop is allowed", [] {
        FakeBackend b; AscentController c(b);
        c.request_stop(); c.request_stop();
        require(c.state() == State::Hold && !b.travelling, "repeated stop changed state");
    });
    test("repeated valid ascent request does not duplicate start", [] {
        FakeBackend b; AscentController c(b);
        c.request_ascent(ready()); c.request_ascent(ready());
        require(b.start_calls == 1, "duplicate start command");
    });

    for (const auto& f : failures) {
        test(std::string("reject start: ") + f.name, [&] {
            FakeBackend b; AscentController c(b);
            auto in = ready(); in.*(f.field) = f.bad_value;
            auto result = c.request_ascent(in);
            require(!result.accepted && result.reason == f.expected, "wrong rejection");
            require(b.start_calls == 0 && !b.travelling, "unsafe start occurred");
            require(c.state() == State::Fault && b.support_retained, "fault/hold missing");
        });
        test(std::string("stop active ascent: ") + f.name, [&] {
            FakeBackend b; AscentController c(b);
            c.request_ascent(ready());
            auto in = ready(); in.*(f.field) = f.bad_value;
            c.tick(in);
            require(!b.travelling && b.support_retained, "fault did not request hold");
            require(c.state() == State::Fault && c.reason() == f.expected, "wrong fault");
            c.tick(ready());
            require(c.state() == State::Fault && b.start_calls == 1, "fault recovered automatically");
            require(!c.request_ascent(ready()).accepted, "latched fault allowed start");
            c.request_stop();
            require(c.state() == State::Fault && c.reason() == f.expected, "stop cleared fault");
            require(!c.reset_fault(in).accepted, "unsafe reset accepted");
            require(c.reset_fault(ready()).accepted, "valid reset rejected");
            require(c.state() == State::Hold && !b.travelling, "reset restarted travel");
            require(c.request_ascent(ready()).accepted && b.start_calls == 2, "fresh restart failed");
        });
    }
    test("unsafe duplicate start also stops current motion", [] {
        FakeBackend b; AscentController c(b);
        c.request_ascent(ready());
        auto in = ready(); in.support_ok = false;
        require(!c.request_ascent(in).accepted, "unsafe request accepted");
        require(!b.travelling && c.state() == State::Fault, "existing ascent continued");
    });
    test("idle not-ready input does not move or latch ordinary startup failure", [] {
        FakeBackend b; AscentController c(b);
        c.tick(Readiness{});
        require(c.state() == State::Hold && !b.travelling, "invalid idle behavior");
    });
    test("emergency stop takes priority over other failures", [] {
        FakeBackend b; AscentController c(b);
        Readiness in{}; in.emergency_stop = true; in.active_fault = true;
        c.tick(in);
        require(c.state() == State::Fault && c.reason() == Reason::EmergencyStop,
                "emergency stop not prioritized");
    });
    std::cout << "\n" << passed << " passed, " << failed << " failed\n";
    return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
