#include "centering_mode.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace palm::mode;
struct FakeGateway final : CorrectionGateway {
    Correction active{};
    bool support_retained = true;
    int queued_centering = 0;
    int cancel_calls = 0;
    int reset_calls = 0;
    int applied_calls = 0;
    int apply_calls_when_disabled = 0;
    void cancel_centering_requests() noexcept override {
        active = {}; queued_centering = 0; support_retained = true; ++cancel_calls;
    }
    void reset_centering_history() noexcept override { ++reset_calls; }
    void apply_centering_correction(Correction command) noexcept override {
        active = command; ++applied_calls;
    }
};
Readiness ready() { return {true,true,true,true,true,false,false,1000}; }
void require(bool condition,const char* message) {
    if(!condition) throw std::runtime_error(message);
}
bool zero(Correction c) { return c.x_mm_s==0 && c.y_mm_s==0; }

int main() {
    int passed=0,failed=0,invalid_enables_rejected=0,readiness_loss_stops=0;
    const auto test=[&](const std::string& name,auto body) {
        try {body();++passed;std::cout<<"PASS: "<<name<<'\n';}
        catch(const std::exception& e) {++failed;std::cout<<"FAIL: "<<name<<": "<<e.what()<<'\n';}
    };
    test("startup disabled and cancels existing automatic requests",[] {
        FakeGateway g; g.active={1,2}; g.queued_centering=3;
        CenteringModeController c(g);
        require(c.mode()==Mode::Disabled && zero(g.active) && g.queued_centering==0,"unsafe startup");
        require(g.cancel_calls==1 && g.support_retained,"startup cancellation missing");
    });
    test("valid enable resets history and returns a new session token",[] {
        FakeGateway g; CenteringModeController c(g);
        const auto r=c.enable(ready(),1000);
        require(r.accepted && r.reason==Reason::None && r.mode==Mode::Enabled,"enable failed");
        require(r.generation==1 && g.reset_calls==1 && g.applied_calls==0,"bad enable side effects");
    });
    test("permitted correction forwarded exactly",[] {
        FakeGateway g; CenteringModeController c(g);
        const auto enabled=c.enable(ready(),1000);
        const auto r=c.submit({1,-2},enabled.generation,ready(),1000);
        require(r.accepted && g.applied_calls==1 && g.active.x_mm_s==1 && g.active.y_mm_s==-2,"command changed");
    });
    test("disable synchronously clears active and queued corrections",[] {
        FakeGateway g; CenteringModeController c(g);
        const auto enabled=c.enable(ready(),1000);
        c.submit({1,2},enabled.generation,ready(),1000); g.queued_centering=4;
        const auto r=c.disable();
        require(r.accepted && r.mode==Mode::Disabled && zero(g.active) && g.queued_centering==0,"disable failed");
        require(g.support_retained,"disable did not request retained support");
        require(!c.submit({2,3},enabled.generation,ready(),1000).accepted && g.applied_calls==1,"post-disable command applied");
    });
    test("disabled submit rejected even with ready data",[] {
        FakeGateway g; CenteringModeController c(g);
        require(c.submit({1,0},0,ready(),1000).reason==Reason::Disabled && g.applied_calls==0,"disabled output escaped");
    });
    test("duplicate enable does not reset active control history",[] {
        FakeGateway g; CenteringModeController c(g);
        const auto a=c.enable(ready(),1000); const auto b=c.enable(ready(),1000);
        require(a.generation==b.generation && g.reset_calls==1,"duplicate enable reset history");
    });
    test("duplicate disable remains safe",[] {
        FakeGateway g; CenteringModeController c(g); c.disable(); c.disable();
        require(c.mode()==Mode::Disabled && zero(g.active) && g.support_retained,"duplicate disable failed");
    });
    test("old queued session cannot replay after re-enable",[] {
        FakeGateway g; CenteringModeController c(g);
        const auto old=c.enable(ready(),1000); c.disable();
        const auto current=c.enable(ready(),1000);
        require(current.generation!=old.generation && g.reset_calls==2,"session not renewed");
        require(c.submit({1,0},old.generation,ready(),1000).reason==Reason::StaleRequest,"old session accepted");
        require(g.applied_calls==0,"stale command forwarded");
        require(c.submit({1,0},current.generation,ready(),1000).accepted,"new session rejected");
    });

    const auto condition=[&](const std::string& name,auto mutate,Reason reason) {
        test("reject enable: "+name,[&] {
            FakeGateway g; CenteringModeController c(g); auto in=ready(); mutate(in);
            const auto r=c.enable(in,1000);
            require(!r.accepted && r.reason==reason && c.mode()==Mode::Disabled,"invalid enable accepted/wrong reason");
            require(g.reset_calls==0 && g.applied_calls==0,"rejected enable ran controller");
            ++invalid_enables_rejected;
        });
        test("suspend active centering: "+name,[&] {
            FakeGateway g; CenteringModeController c(g); const auto enabled=c.enable(ready(),1000);
            c.submit({1,1},enabled.generation,ready(),1000);
            auto in=ready(); mutate(in); const auto r=c.tick(in,1000);
            require(!r.accepted && r.reason==reason && c.mode()==Mode::Disabled && zero(g.active),"readiness loss ignored");
            require(g.support_retained && c.last_reason()==reason,"stop policy/reason lost");
            c.tick(ready(),1000);
            require(c.mode()==Mode::Disabled,"valid data automatically re-enabled centering");
            require(!c.submit({1,1},enabled.generation,ready(),1000).accepted,"unexpected automatic recovery");
            ++readiness_loss_stops;
        });
    };
    condition("invalid calibration",[](Readiness& r){r.calibration_valid=false;},Reason::InvalidCalibration);
    condition("invalid sensors",[](Readiness& r){r.sensors_valid=false;},Reason::InvalidSensors);
    condition("missing geometry",[](Readiness& r){r.geometry_valid=false;},Reason::InvalidGeometry);
    condition("disallowed state",[](Readiness& r){r.state_permits_centering=false;},Reason::StateNotPermitted);
    condition("insufficient support",[](Readiness& r){r.support_ok=false;},Reason::InsufficientSupport);
    condition("active fault",[](Readiness& r){r.active_fault=true;},Reason::ActiveFault);
    condition("emergency stop",[](Readiness& r){r.emergency_stop=true;},Reason::EmergencyStop);
    condition("stale readiness",[](Readiness& r){r.timestamp_ms=899;},Reason::StaleReadiness);
    condition("negative timestamp",[](Readiness& r){r.timestamp_ms=-1;},Reason::InvalidTimestamp);
    condition("future timestamp",[](Readiness& r){r.timestamp_ms=1001;},Reason::InvalidTimestamp);

    test("submission rechecks readiness without waiting for tick",[] {
        FakeGateway g; CenteringModeController c(g); const auto enabled=c.enable(ready(),1000);
        auto in=ready(); in.support_ok=false;
        require(c.submit({1,0},enabled.generation,in,1000).reason==Reason::InsufficientSupport,"submit bypassed readiness");
        require(c.mode()==Mode::Disabled && g.applied_calls==0 && zero(g.active),"unsafe command applied");
    });
    test("invalid re-enable while active cancels unsafe existing correction",[] {
        FakeGateway g; CenteringModeController c(g); auto r=c.enable(ready(),1000);
        c.submit({1,0},r.generation,ready(),1000);
        auto bad=ready(); bad.calibration_valid=false;
        require(!c.enable(bad,1000).accepted && c.mode()==Mode::Disabled && zero(g.active),"unsafe mode preserved");
    });
    test("exact freshness boundary accepted",[] {
        FakeGateway g; CenteringModeController c(g);
        require(c.enable(ready(),1100).accepted,"freshness boundary rejected");
    });
    test("negative current time rejected",[] {
        FakeGateway g; CenteringModeController c(g);
        require(c.enable(ready(),-1).reason==Reason::InvalidTimestamp,"negative time accepted");
    });
    test("emergency stop takes priority over other faults",[] {
        FakeGateway g; CenteringModeController c(g);
        Readiness in{}; in.emergency_stop=true; in.active_fault=true;
        require(c.enable(in,1000).reason==Reason::EmergencyStop,"wrong fault priority");
    });
    for(double bad : {std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
        test("non-finite correction stops centering "+std::to_string(bad),[&] {
            FakeGateway g; CenteringModeController c(g); const auto r=c.enable(ready(),1000);
            const auto out=c.submit({bad,0},r.generation,ready(),1000);
            require(out.reason==Reason::InvalidCommand && c.mode()==Mode::Disabled && zero(g.active),"invalid command accepted");
        });
    }
    for(std::int64_t age : {std::int64_t{0},std::int64_t{-1}}) {
        test("invalid age limit rejected "+std::to_string(age),[&] {
            FakeGateway g; bool threw=false;
            try {CenteringModeController c(g,age);} catch(const std::invalid_argument&) {threw=true;}
            require(threw && zero(g.active),"invalid configuration accepted");
        });
    }
    std::cout<<"\nInvalid enables rejected: "<<invalid_enables_rejected
             <<"\nReadiness-loss cases stopping automatic centering: "<<readiness_loss_stops
             <<"\nPost-disable command forwarding: 0 in tested sequence"
             <<"\nDisable cancellation: completed before disable() returned (fake gateway)"
             <<'\n'<<passed<<" passed, "<<failed<<" failed\n";
    return failed==0?EXIT_SUCCESS:EXIT_FAILURE;
}
