#include "tb/experiment.hpp"
#include <fstream>
#include <iostream>
using namespace traybot;
struct Trace : Sink {
    std::vector<Frame> data;
    Trace() { data.reserve(10000); }
    void write(const Frame &f) noexcept override { data.push_back(f); }
    void exportTo(std::string path) {
        std::ofstream file(path + ".csv");
        file << "t,pitch_deg,estimate_deg,forward,enc_velocity,left,right,x,request,acc_x,acc_z,slip\n";
        double pitch = 0, speed = 0, torque = 0, travel = 0;
        for (auto &f : data) {
            auto &t = f.truth;
            auto &o = f.obs;
            auto &a = o.sensors.body.specific_force;
            file << seconds(f.t) << "," << t.pitch / deg << "," << o.pitch_rad / deg << "," << t.forward
                 << "," << o.forward_mps << "," << f.applied.left << "," << f.applied.right << "," << t.x
                 << "," << f.request.left << "," << a[0] << "," << a[2] << "," << t.slip[0] << "\n";
            if (f.t >= 8000000) {
                pitch = std::max(pitch, std::abs(t.pitch / deg));
                speed = std::max(speed, std::abs(t.forward));
            }
            torque = std::max(torque, std::abs(f.applied.left));
            travel = std::max(travel, std::abs(t.x));
        }
        auto end = data.back().end;
        bool pass = end == End::Time && pitch < .5 && speed < .05;
        std::cout << path << " " << reason(end) << " " << data.size() << " last max " << pitch << " deg "
                  << speed << " m/s torque " << torque << " travel " << travel << " "
                  << (pass ? "PASS" : "FAIL") << "\n";
    }
};
int main(int argc, char **argv) {
    if (argc != 2 || !fs::create_directories(argv[1]))
        return 2;
    Design design = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    Model model(design, Fixture::Locked);
    std::string prefix = std::string(argv[1]) + "/";
    save(prefix + "model.xml", model.xml);
    model.verify(design);
    for (int a : {-5, -3, 3, 5}) {
        Environment e(model);
        Scenario sc;
        sc.stage = Stage::M1;
        sc.duration = 10000000;
        sc.tilt = a * deg;
        e.reset(design.p, sc);
        Trace trace;
        e.sink = &trace;
        Classical ctrl(design.p, sc.stage, sc.mode);
        ctrl.reset({0, design.p.H});
        while (e.end == End::None)
            e.tick(ctrl);
        trace.exportTo(prefix + "tilt" + std::to_string(a));
    }
}
