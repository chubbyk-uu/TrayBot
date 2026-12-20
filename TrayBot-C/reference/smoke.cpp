// Run without MuJoCo. Mock output only checks the API and has no physical meaning.
#include "control.hpp"
#include <array>
#include <iostream>
using namespace traybot;
namespace {
class Probe final : public Controller {
    MotorCommand hold{};
public:
    void reset(const Reset&) noexcept override { hold = {}; }
    MotorCommand update(const Observation& obs, Due tick) noexcept override {
        if (tick.outer) hold = {obs.reference.forward_mps, obs.reference.yaw_radps, 3, 4};
        return hold;
    }
};
bool timing(Us step) {
    std::array<int,5> hits{};
    for (Us now=0; now<1000000; now+=step) {
        auto [a,b,c,d,e]=nominal_schedule(now);
        hits[0]+=a; hits[1]+=b; hits[2]+=c; hits[3]+=d; hits[4]+=e;
    }
    return hits==std::array<int,5>{1000,500,500,200,100};
}
bool exercise(Controller& ctrl) {
    const Reset init{42,0.830};
    Observation obs{};
    obs.reference={1,2};
    ctrl.reset(init);
    const MotorCommand expected{1,2,3,4};
    if (ctrl.update(obs,nominal_schedule(0))!=expected) return false;
    obs.reference={};
    for (Us t=1000;t<10000;t+=1000) {
        obs.now_us=t;
        if (ctrl.update(obs,nominal_schedule(t))!=expected) return false;
    }
    obs.now_us=10000;
    if (ctrl.update(obs,nominal_schedule(10000))!=MotorCommand{0,0,3,4}) return false;
    ctrl.reset(init);
    obs.now_us=1000;
    return ctrl.update(obs,nominal_schedule(1000))==MotorCommand{};
}
}
int main() {
    static_assert(!Stamp{0,5000,true}.usable(4999));
    static_assert( Stamp{0,5000,true}.usable(5000));
    static_assert(!Stamp{5000,0,true}.usable(5000));
    static_assert(!Stamp{0,0,false}.usable(5000));
    Probe probe;
    if (!timing(1000) || !timing(500) || !exercise(probe)) return 1;
    std::cout<<"PASS: sample availability, two time steps, action order, hold, reset (mock only)\n";
}
