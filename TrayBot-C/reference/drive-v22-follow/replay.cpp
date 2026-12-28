// Recompute the controller on the 64.272 s sport input, holding the final command for 1 s.
#include "tb/run.hpp"
using namespace traybot;
int main(int argc, char **argv) {
    if (argc != 5)
        return 2;
    Options o;
    o.command = "drive";
    o.run = argv[1];
    o.controller = "mpc21";
    o.verify = true;
    o.speed = 0;
    o.args = std::vector<std::string>(argv, argv + argc);
    auto m = readJson(o.run / "manifest.json");
    auto c = m.at("config");
    const int dt = std::stoi(argv[2]);
    if (dt != 1000 && dt != 500)
        return 2;
    c["physics_dt"] = seconds(dt);
    c["rates_hz"]["physics"] = 1000000 / dt;
    c["tray"]["pitch_target_deg"] = c["tray"]["roll_target_deg"] = 25.;
    auto d = assemble(c, m.at("boxes"));
    const auto mask = std::stoul(argv[3]);
    require(!c.contains("challenge") && (mask & 1536) == 1536, "expected double 25 degree trial");
    d.p.v22.mask = mask & ~1536u;
    Scenario s;
    s.stage = Stage::Drive;
    s.seed = m.at("trial").at("seed");
    s.duration = 65272000;
    auto metrics = runCase(d, s, freshDirectory(argv[4]), o);
    return metrics.at("valid") ? 0 : 1;
}
