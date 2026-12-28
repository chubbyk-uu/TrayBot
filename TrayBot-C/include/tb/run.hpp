#pragma once
#include "tb/session.hpp"
#include <numbers>
namespace traybot {
inline void perturb(Scenario &sc, Design &variant) {
    std::mt19937_64 gen(sc.seed);
    auto uniform = [&] { return std::generate_canonical<double, 53>(gen); };
    double r = .03 * std::sqrt(uniform()), angle = 2 * std::numbers::pi * uniform();
    sc.offset = {r * std::cos(angle), r * std::sin(angle)};
    sc.tilt = uniform() < .5 ? -deg : deg;
    variant.p.latency = (5 + int(11 * uniform())) * 1000;
    variant.config["ir"]["latency"] = seconds(variant.p.latency);
}

inline bool isMpc22(std::string_view name) {
    return name == "mpc22-448" || name == "mpc22-fast";
}
inline bool isMpc(std::string_view name) {
    return name == "mpc" || name == "mpc21" || isMpc22(name);
}
inline bool isStudent(const std::string &name) {
    return name == "dagger" || name == "dagger41" || name == "dagger41-quiet" || name == "ppo41" ||
           name == "ppo41-quiet";
}
inline bool isSacDrive(std::string_view name) { return name == "sac-drive"; }
inline const char *modeName(Mode m) {
    return m == Mode::Level ? "level" : m == Mode::Feedforward ? "feedforward" : "closed_loop";
}
inline const char *stageName(Stage s) {
    return s == Stage::M1   ? "M1"
           : s == Stage::M2 ? "M2"
           : s == Stage::M3 ? "M3"
           : s == Stage::M4 ? "M4"
                            : "drive";
}
inline const char *maneuverName(Maneuver value) {
    constexpr const char *names[] = {"turn", "straight", "brake", "slalom"};
    return names[int(value)];
}
inline Maneuver maneuverOf(const std::string &value) {
    for (auto item : {Maneuver::Turn, Maneuver::Straight, Maneuver::Brake, Maneuver::Slalom})
        if (value == maneuverName(item))
            return item;
    throw std::invalid_argument("unknown maneuver");
}
inline bool validStabilization(std::string_view value) {
    return value == "standard" || value == "adaptive" || value == "recovery";
}
struct Options {
    Maneuver maneuver = Maneuver::Turn;
    Us budget = 6000;
    double margin = .025;
    std::string command, stage = "M1", controller = "classical", input = "keyboard";
    fs::path out, run, inputLog;
    bool headless = false, all = false, both = false, stress = false, compare = false, reuse = false;
    Mode mode = Mode::ClosedLoop;
    int firstSeed = 0, lastSeed = 19;
    bool native = false, capture = false, showAxes = false, verify = false;
    std::string stabilization = "recovery";
    bool perturb = false, observeTilt = false, legacySensors = false;
    bool legacyDaggerEstimator{}; // Only for replaying pre-alignment drive logs.
    bool rollingYaw{}, scaledLoad{};
    ControlStudy study{};
    ImpactFeedback impactFeedback = ImpactFeedback::Off;
    std::optional<double> roadYaw;
    int camera = 1, fps = 30, width = 1440, height = 900;
    std::optional<double> from, until;
    double duration = 0;
    fs::path frames;
    double speed = 0, drop = 0, edge = 0, jitter = 0;
    Json args;
};
inline fs::path freshDirectory(fs::path dir) {
    // Strip trailing separators without collapsing ".." through a symlink.
    if (dir.has_relative_path() && !dir.has_filename())
        dir = dir.parent_path();
    const auto dest = fs::weakly_canonical(fs::absolute(dir)).lexically_normal();
    for (const auto &root :
         {fs::current_path(), fs::path(__FILE__).parent_path().parent_path().parent_path()}) {
        const auto rel = dest.lexically_relative(fs::weakly_canonical(root / "results"));
        require(!rel.empty() && *rel.begin() == "..", "results/ is read-only");
    }
    require(fs::create_directories(dest), "output already exists; use a new directory");
    return dir;
}
Scenario standard(const Design &, const Options &);
Json runCase(const Design &, Scenario, const fs::path &, const Options &, bool record = true,
             Session *live = nullptr);
Json preflight(const Design &, const fs::path &, const Options &);
} // namespace traybot
namespace traybot {
Json benchmark(const Design &, const Options &);
Json replay(const Options &);
Json compareRuns(const Design &, const Options &);
#ifdef TB_GUI
void prepareGraphics(char **argv);
Json desktop(const Design &, const Options &, bool bench = false);
Json viewReplay(const Design &, const Options &, const Json &);
#endif
} // namespace traybot
