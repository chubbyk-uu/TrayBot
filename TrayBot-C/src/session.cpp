#include "tb/session.hpp"
namespace traybot {
MotionCommand mapDevice(Device d, const Params &p) noexcept {
    if (!d.connected)
        return {};
    auto axis = [](double value) {
        constexpr double dead = .12;
        if (std::abs(value) <= dead)
            return 0.;
        return std::copysign(std::clamp((std::abs(value) - dead) / (1 - dead), 0., 1.), value);
    };
    return {axis(d.forward) * p.vNom, axis(d.left) * p.yawNom};
}
Player::Player(const fs::path &dir) : file(dir / "replay.bin", std::ios::binary) {
    char magic[8];
    require(bool(file.read(magic, 8)) && std::string_view(magic, 8) == "TBV1REP1", "unsupported replay");
    auto bytes = fs::file_size(dir / "replay.bin") - 8;
    require(bytes % sizeof(Snapshot) == 0, "truncated replay");
    n = bytes / sizeof(Snapshot);
}
Snapshot Player::read(size_t i) {
    require(i < n, "replay frame out of bounds");
    Snapshot s;
    file.seekg(8 + i * sizeof(Snapshot));
    require(bool(file.read(reinterpret_cast<char *>(&s), sizeof s)), "replay read failed");
    return s;
}
} // namespace traybot
#include "tb/pacing.hpp"
namespace traybot {
void InputLog::save(const fs::path &dir) const {
    std::ofstream out(dir / "inputs.csv");
    out.imbue(std::locale::classic());
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << "t_us,wall_us,action,forward,yaw,rate\n" << std::setprecision(17);
    for (auto &[t, c] : commands)
        out << t << ',' << c.wall_us << ',' << int(c.action) << ',' << c.motion.forward_mps << ','
            << c.motion.yaw_radps << ',' << c.speed << '\n';
    out.close();
}
void InputLog::load(const fs::path &dir) {
    std::ifstream in(dir / "inputs.csv");
    std::string row;
    require(bool(std::getline(in, row)), "missing inputs");
    if (row.ends_with('\r'))
        row.pop_back();
    require(row == "t_us,wall_us,action,forward,yaw,rate", "invalid input header");
    while (std::getline(in, row)) {
        std::replace(row.begin(), row.end(), ',', ' ');
        Entry e;
        auto &c = e.command;
        int type;
        std::istringstream line(row);
        line.imbue(std::locale::classic());
        require(bool(line >> e.tick >> c.wall_us >> type >> c.motion.forward_mps >> c.motion.yaw_radps >>
                     c.speed),
                "invalid input");
        require((line >> std::ws).eof(), "extra input fields");
        require(type >= 0 && type <= int(Action::Takeover), "unknown recorded action");
        c.action = Action(type);
        require(e.tick >= 0 && (commands.empty() || e.tick >= commands.back().tick) &&
                    std::isfinite(c.motion.forward_mps) && std::isfinite(c.motion.yaw_radps) &&
                    std::isfinite(c.speed),
                "invalid timed input");
        commands.push_back(e);
    }
}
} // namespace traybot
