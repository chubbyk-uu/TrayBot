#include "tb/run.hpp"
using namespace traybot;
int main(int argc, char **argv) {
    if (argc != 6)
        return 2;
    Options o;
    o.command = "drive";
    o.run = argv[1];
    o.controller = argv[2];
    o.verify = true;
    o.speed = 0;
    o.args = std::vector<std::string>(argv, argv + argc);
    auto m = readJson(o.run / "manifest.json");
    auto c = m.at("config");
    auto dt = std::stoi(argv[3]);
    if (dt != 500 && dt != 1000)
        return 2;
    c["physics_dt"] = seconds(dt);
    c["rates_hz"]["physics"] = 1000000 / dt;
    c["tray"]["roll_target_deg"] = std::stoi(argv[4]);
    c["tray"]["pitch_target_deg"] = std::stoi(argv[4]);
    auto d = assemble(c, m.at("boxes"));
    Scenario s;
    s.stage = Stage::Drive;
    s.seed = m.at("trial").at("seed");
    // Input ends at 64.272 s. Hold the final command for one additional second.
    s.duration = 65272000;
    auto metrics = runCase(d, s, freshDirectory(argv[5]), o);
    return metrics.at("valid") ? 0 : 1;
}
