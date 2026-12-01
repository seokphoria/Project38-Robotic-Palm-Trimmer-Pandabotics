#include "centering_controller.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace palm::correction;
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
double norm(Vec2 v) { return std::hypot(v.x,v.y); }
Input input(Vec2 error = {10,0}, Vec2 position = {}) {
    return {error, position, 1000, true, true, true, true};
}

int main() {
    int passed=0, failed=0;
    double settling_time=-1, peak_speed=0, peak_rate=0, final_error=0, no_response_time=0;
    const auto test=[&](const std::string& name, auto body) {
        try { body(); ++passed; std::cout << "PASS: " << name << '\n'; }
        catch(const std::exception& e) { ++failed; std::cout << "FAIL: " << name << ": " << e.what() << '\n'; }
    };
    test("valid offset requests correction toward trunk",[] {
        CenteringController c;
        const auto out=c.update(input({12,16}),1000,0.1);
        require(out.state==State::Correcting && out.reason==Reason::None,"correction rejected");
        require(out.velocity_mm_s.x>0 && out.velocity_mm_s.y>0,"wrong direction");
        require(std::abs(out.velocity_mm_s.y/out.velocity_mm_s.x-16.0/12)<1e-12,"wrong direction ratio");
    });
    test("vector speed and slew limits enforced",[] {
        CenteringController c;
        const auto out=c.update(input({100,100}),1000,0.1);
        require(out.speed_limited && out.rate_limited,"limit flags missing");
        require(norm(out.velocity_mm_s)<=1.0+1e-12,"slew bound exceeded");
    });
    test("exact deadband suppresses correction",[] {
        CenteringController c;
        const auto out=c.update(input({0.5,0}),1000,0.02);
        require(out.state==State::Hold && norm(out.velocity_mm_s)==0,"deadband failed");
    });
    test("inside deadband immediately clears previous velocity",[] {
        CenteringController c; c.update(input(),1000,0.1);
        const auto out=c.update(input({0.1,0}),1000,0.1);
        require(norm(out.velocity_mm_s)==0 && out.state==State::Hold,"previous correction continued");
    });
    test("just outside deadband requests correction",[] {
        CenteringController c;
        require(c.update(input({0.501,0}),1000,0.02).velocity_mm_s.x>0,"offset ignored");
    });
    for (const Vec2 p : {Vec2{49.99,0},Vec2{-49.99,0},Vec2{0,49.99},Vec2{0,-49.99}}) {
        test("clip predicted travel near ("+std::to_string(p.x)+","+std::to_string(p.y)+")",[&] {
            CenteringController c;
            const Vec2 error{p.x>0?10.0:(p.x<0?-10.0:0),p.y>0?10.0:(p.y<0?-10.0:0)};
            const auto out=c.update(input(error,p),1000,0.1);
            const Vec2 next{p.x+out.velocity_mm_s.x*0.1,p.y+out.velocity_mm_s.y*0.1};
            require(out.travel_limited,"travel event not reported");
            require(next.x<=50+1e-12 && next.x>=-50-1e-12 && next.y<=50+1e-12 && next.y>=-50-1e-12,
                    "predicted travel exceeded bounds");
        });
    }
    test("outward command at travel boundary becomes zero",[] {
        CenteringController c;
        const auto out=c.update(input({10,0},{50,0}),1000,0.1);
        require(out.travel_limited && out.velocity_mm_s.x==0,"outward travel allowed");
    });
    test("inward command at travel boundary remains allowed",[] {
        CenteringController c;
        const auto out=c.update(input({-10,0},{50,0}),1000,0.1);
        require(out.velocity_mm_s.x<0,"return from boundary blocked");
    });
    test("direction reversal respects normal slew bound",[] {
        CenteringController c;
        const auto a=c.update(input({10,0}),1000,0.1);
        const auto b=c.update(input({-10,0}),1000,0.1);
        require(norm({b.velocity_mm_s.x-a.velocity_mm_s.x,b.velocity_mm_s.y-a.velocity_mm_s.y})<=1+1e-12,
                "reversal exceeded slew limit");
    });

    const auto bad_input=[&](const std::string& name, auto mutate, Reason expected) {
        test(name,[&] {
            CenteringController c; c.update(input(),1000,0.02);
            auto bad=input(); mutate(bad);
            const auto out=c.update(bad,1000,0.02);
            require(out.state==State::Fault && out.reason==expected && norm(out.velocity_mm_s)==0,
                    "invalid update did not stop with correct reason");
            require(c.fault_reason()==expected,"fault reason not retained");
            const auto recovered=c.update(input(),1000,0.02);
            require(recovered.reason==Reason::FaultLatched && norm(recovered.velocity_mm_s)==0,
                    "valid input automatically restarted correction");
            require(!c.reset_fault(bad,1000),"invalid reset accepted");
            require(c.reset_fault(input(),1000) && c.state()==State::Hold,"valid reset rejected");
            require(c.update(input(),1000,0.02).state==State::Correcting,"fresh update rejected");
        });
    };
    bad_input("missing estimate",[](Input& i){i.error_mm.reset();},Reason::InvalidInput);
    bad_input("missing position",[](Input& i){i.position_mm.reset();},Reason::InvalidInput);
    bad_input("invalid estimate flag",[](Input& i){i.estimate_valid=false;},Reason::InvalidInput);
    bad_input("invalid position flag",[](Input& i){i.position_valid=false;},Reason::InvalidInput);
    bad_input("NaN estimate",[](Input& i){i.error_mm->x=std::numeric_limits<double>::quiet_NaN();},Reason::InvalidInput);
    bad_input("infinite position",[](Input& i){i.position_mm->y=std::numeric_limits<double>::infinity();},Reason::InvalidInput);
    bad_input("support loss stops immediately",[](Input& i){i.support_ok=false;},Reason::InsufficientSupport);
    bad_input("motion interlock blocks output",[](Input& i){i.motion_allowed=false;},Reason::MotionBlocked);
    bad_input("position outside travel envelope",[](Input& i){i.position_mm->x=50.1;},Reason::OutsideTravel);
    bad_input("stale input",[](Input& i){i.timestamp_ms=899;},Reason::Stale);
    bad_input("future timestamp",[](Input& i){i.timestamp_ms=1001;},Reason::InvalidTime);
    bad_input("negative timestamp",[](Input& i){i.timestamp_ms=-1;},Reason::InvalidTime);
    for (double dt : {0.0,-0.1,0.101,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
        test("reject invalid dt "+std::to_string(dt),[&] {
            CenteringController c;
            const auto out=c.update(input(),1000,dt);
            require(out.reason==Reason::InvalidTime && norm(out.velocity_mm_s)==0,"invalid interval accepted");
        });
    }
    test("negative evaluation time rejected",[] {
        CenteringController c;
        require(c.update(input(),-1,0.02).reason==Reason::InvalidTime,"negative clock accepted");
    });
    test("exact freshness boundary accepted",[] {
        CenteringController c;
        require(c.update(input(),1100,0.02).state==State::Correcting,"age boundary rejected");
    });
    test("stationary plant causes a retained no-response fault",[&] {
        CenteringController c;
        bool fault=false;
        // First command activates monitoring; subsequent updates assess its response.
        for(int step=0;step<100;++step) {
            auto in=input(); in.timestamp_ms=1000+step*20;
            const auto out=c.update(in,in.timestamp_ms,0.02);
            if(out.state==State::Fault) {
                require(out.reason==Reason::NoResponse && norm(out.velocity_mm_s)==0,"wrong response fault");
                no_response_time=step*0.02;
                fault=true; break;
            }
        }
        require(fault && no_response_time>=1.0-1e-9 && no_response_time<=1.02+1e-9,
                "response deadline violated in fixed-step simulation");
        require(c.update(input(),1000,0.02).reason==Reason::FaultLatched,"fault did not latch");
    });
    test("simulated planar plant reaches deadband within 15 seconds",[&] {
        Config settings;
        CenteringController c(settings);
        Vec2 position{}, previous{};
        constexpr Vec2 target{20,15};
        constexpr double dt=0.02;
        for(int step=0;step<1000;++step) {
            const Vec2 error{target.x-position.x,target.y-position.y};
            auto in=input(error,position); in.timestamp_ms=1000+step*20;
            const auto out=c.update(in,in.timestamp_ms,dt);
            require(out.state!=State::Fault,"responsive plant faulted");
            const auto v=out.velocity_mm_s;
            peak_speed=std::max(peak_speed,norm(v));
            // Immediate deadband hold is a deliberate exception to normal slew.
            if(out.state==State::Correcting) peak_rate=std::max(peak_rate,norm({v.x-previous.x,v.y-previous.y})/dt);
            require(norm(v)<=settings.max_speed_mm_s+1e-9,"speed limit exceeded");
            if(norm(error)<=settings.deadband_mm && settling_time<0) settling_time=step*dt;
            if(settling_time>=0) require(norm(error)<=settings.deadband_mm+1e-9,"left deadband after settling");
            // Ideal velocity-controlled stage: p[k+1] = p[k] + v[k]*dt.
            position={position.x+v.x*dt,position.y+v.y*dt};
            require(position.x>=-50 && position.x<=50 && position.y>=-50 && position.y<=50,"travel escaped");
            previous=v;
        }
        final_error=norm({target.x-position.x,target.y-position.y});
        require(settling_time>=0 && settling_time<=15,"did not settle in stated simulation limit");
        require(final_error<=settings.deadband_mm && peak_rate<=settings.max_rate_mm_s2+1e-9,"response limits failed");
    });

    const auto bad_config=[&](const std::string& name, auto mutate) {
        test(name,[&] {
            Config settings; mutate(settings); bool threw=false;
            try { CenteringController c(settings); } catch(const std::invalid_argument&) {threw=true;}
            require(threw,"invalid configuration accepted");
        });
    };
    bad_config("reject nonpositive gain",[](Config& c){c.gain_per_s=0;});
    bad_config("reject nonfinite gain",[](Config& c){c.gain_per_s=std::numeric_limits<double>::quiet_NaN();});
    bad_config("reject negative deadband",[](Config& c){c.deadband_mm=-1;});
    bad_config("reject zero maximum speed",[](Config& c){c.max_speed_mm_s=0;});
    bad_config("reject zero slew rate",[](Config& c){c.max_rate_mm_s2=0;});
    bad_config("reject reversed travel bounds",[](Config& c){c.travel_min_mm.x=51;});
    bad_config("reject nonfinite travel bounds",[](Config& c){c.travel_max_mm.y=std::numeric_limits<double>::infinity();});
    bad_config("reject invalid dt limit",[](Config& c){c.max_dt_s=0;});
    bad_config("reject invalid sample-age limit",[](Config& c){c.max_age_ms=0;});
    bad_config("reject invalid response timeout",[](Config& c){c.response_timeout_s=0;});
    bad_config("reject invalid progress threshold",[](Config& c){c.min_progress_mm=0;});
    bad_config("reject impossible monitor speed",[](Config& c){c.min_monitored_speed_mm_s=6;});

    std::cout << "\nIdeal simulation settling time (s): " << settling_time
              << "\nFinal error (mm): " << final_error
              << "\nPeak command speed (mm/s): " << peak_speed
              << "\nPeak normal command slew (mm/s^2): " << peak_rate
              << "\nNo-response detection after first command (simulated s): " << no_response_time
              << '\n' << passed << " passed, " << failed << " failed\n";
    return failed==0?EXIT_SUCCESS:EXIT_FAILURE;
}
