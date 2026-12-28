#include "tb/road.hpp"
#include "tb/run.hpp"
#include <charconv>
#include <iostream>
#include <unistd.h>
using namespace traybot;
namespace {
void help() {
    std::cout << R"(TrayBot TB-01   |   MuJoCo 4.2.0
  check                          M0 assembly, pulses and incline
  test --stage M0|M1|M2|M3|M4    M3 runs low and nominal; M4 defaults to seeds 0:19
  road --terrain flat|uphill|downhill|wave|step|groove|pit|rough|route  full release on physical ground
  --target-mps V  --grade-deg D  --relief-mm H  --length-m L  --road-start-m S
  --side both|left|right  --sharp  --cycles N  --mesh-mm MM  --mesh-y-mm MM  --yaw-radps W  --perturb
  road only: --payload-kg KG  --wheel-mu MU  --ball-mu MU  --push-x-ns J  --push-y-ns J
  demo | drive                   live simulation (--input keyboard|gamepad|ros2)
  drive --drive-profile standard|sport   manual speed and steering response (default standard)
  drive --terrain arena [--spawn center|slope|cross|wave|mixed|grip|step|groove|pit|ripple|gravel]
  drive --impact-guard                  optional rough-road speed guard (mpc21 sport)
  road --impact-feedback              experimental pitch feedback for mpc21 recovery
  road --weighted-feedback            weight that feedback by load and predicted ball offset
  road --observe-tilt                   continue after 35 deg for analysis, retain strict grade
  road --probe-drive torque|speed|both  diagnostic only, requires --hardware and --observe-tilt
  drive|road --gimbal-tau-ms MS         first-order torque response (default 0)
  drive --headless --inputs DIR --duration-s S   apply recorded inputs.csv on the simulation clock
  sweep --all-heights --both-modes
  bench                          warm-up + 5 trials per mode, --headless skips GUI
  replay --run DIR               replay a recorded episode; --verify re-integrates
Options:
  --hardware base|d220|d250|d280  default d250; base uses the original traybot.json
  --wheel-nm 6|7|8                 D250 continuous rating per wheel, no peak boost
  --headless  --height-mm H  --mode fixed_mass|linear_density  --dt-ms 1|0.5
  --controller classical|mpc|mpc21|mpc22-448|mpc22-fast|sac-drive|dagger|dagger41|dagger41-quiet|ppo41|ppo41-quiet (learned models: D250 drive only)  --mpc-budget-us N  --margin-mm MM
  drive --controller mpc22-448          V2.2 primary world roll with recovery
  drive --controller mpc22-fast         448 with 100 ms speed filter and MPC during angle warnings
  drive --controller sac-drive          pure SAC dual-branch vehicle (r4-200 chassis + RL-2R3-700 tray)
  --stabilization standard|adaptive|recovery    recovery by default
  --maneuver turn|straight|brake|slalom  --tray-mode level|feedforward|closed_loop  --reuse-k
  --seed N  --seed-range A:B  --stress  --compare (M3 incl. half step)
  --control-study yaw|steering|impact|observer|gradient|allocation|pivot|coupled   mpc21 experiment
  --rolling-yaw     test no-slip rotating sphere model with mpc21
  --scaled-load     test grade-based load compensation with mpc21 recovery
  --legacy-sensors  reproduce pre-v2 sensor delivery and shared random stream
  --latency-ms MS  --drop P  --edge-error P  --jitter-ms MS  --out NEW_DIR
  --speed 0.1|0.25|1|5|10|unlimited  --duration-s SECONDS (drive)
  --renderer gpu|native  --camera 1..6  --screenshot  --illustrate
  --frames DIR  --fps 1..240  --from-s SECONDS  --until-s SECONDS  (offline replay)
)";
}
template <class T> T number(std::string_view text) {
    T x{};
    auto [ptr, err] = std::from_chars(text.data(), text.data() + text.size(), x);
    require(err == std::errc{} && ptr == text.data() + text.size() && std::isfinite(x),
            "invalid number: " + std::string(text));
    return x;
}
Options parse(int argc, char **argv, Json &c) {
    Road road;
    // The same physical road must stay in place when comparing track widths.
    const double roadTrack = c.value("track", road.track);
    std::string spawn, driveProbe;
    bool hardwareSelected = false;
    int wheelNm = 0;
    bool roadOption = false;
    bool roadSelected = false, explicitManeuver = false, seedRange = false, fixedLatency = false;
    Options o;
    bool inputChosen = false;
    o.command = argv[1];
    require(o.command == "check" || o.command == "test" || o.command == "demo" || o.command == "drive" ||
                o.command == "road" || o.command == "sweep" || o.command == "bench" ||
                o.command == "replay",
            "unknown command");
    if (o.command == "drive" || o.command == "demo" || o.command == "replay")
        o.speed = 1;
    for (int i = 0; i < argc; i++)
        o.args.push_back(argv[i]);
    for (int i = 2; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            require(i + 1 < argc, "missing value for " + a);
            return argv[++i];
        };
        if (a == "--hardware") {
            require(o.command != "replay" && !hardwareSelected, "invalid or repeated hardware");
            hardwareSelected = true;
            const auto name = next();
            if (name != "base")
                selectHardware(c, readJson("hardware.json"), name);
        } else if (a == "--control-study") {
            auto name = next();
            auto it = std::find(std::begin(studyNames) + 1, std::end(studyNames), name);
            require(it != std::end(studyNames) && o.study == ControlStudy::Default,
                    "unknown or repeated control study");
            o.study = ControlStudy(it - std::begin(studyNames));
        } else if (a == "--rolling-yaw") {
            o.rollingYaw = true;
        } else if (a == "--scaled-load") {
            o.scaledLoad = true;
        } else if (a == "--legacy-sensors") {
            require(o.command != "replay", "replay uses the recorded sensor timing");
            o.legacySensors = true;
        } else if (a == "--wheel-nm") {
            require(o.command != "replay" && !wheelNm, "invalid or repeated wheel rating");
            wheelNm = number<int>(next());
            require(wheelNm >= 6 && wheelNm <= 8, "use 6, 7 or 8 Nm for D250");
        } else if (a == "--probe-drive") {
            require(driveProbe.empty(), "repeated drive probe");
            driveProbe = next();
            require(driveProbe == "torque" || driveProbe == "speed" || driveProbe == "both",
                    "invalid drive probe");
        } else if (a == "--spawn") {
            spawn = next();
            require(!spawn.empty(), "empty spawn");
        } else if (a == "--terrain") {
            road.kind = next();
            roadSelected = true;
        } else if (a == "--target-mps") {
            road.speed = number<double>(next());
            roadOption = roadSelected = true;
        } else if (a == "--grade-deg") {
            road.grade = number<double>(next());
            roadOption = roadSelected = true;
        } else if (a == "--length-m") {
            road.length = number<double>(next());
            require(road.length > 0, "explicit road length must be positive");
            roadOption = roadSelected = true;
        } else if (a == "--relief-mm") {
            road.amplitude = number<double>(next()) * .001;
            roadOption = roadSelected = true;
        } else if (a == "--road-start-m") {
            road.start = number<double>(next());
            require(road.start > 0, "explicit road start must be positive");
            roadOption = roadSelected = true;
        } else if (a == "--cycles") {
            road.cycles = number<int>(next());
            roadOption = roadSelected = true;
        } else if (a == "--mesh-mm") {
            road.dx = number<double>(next()) * .001;
            require(road.dx > 0, "longitudinal spacing must be positive");
            roadOption = roadSelected = true;
        } else if (a == "--mesh-y-mm") {
            road.dy = number<double>(next()) * .001;
            require(road.dy > 0, "lateral spacing must be positive");
            roadOption = roadSelected = true;
        } else if (a == "--sharp") {
            road.sharp = true;
            roadOption = roadSelected = true;
        } else if (a == "--perturb") {
            require(o.command == "road", "--perturb requires road");
            o.perturb = true;
        } else if (a == "--payload-kg" || a == "--wheel-mu" || a == "--ball-mu" || a == "--push-x-ns" ||
                   a == "--push-y-ns") {
            require(o.command == "road", "physical challenges require road");
            const auto key = a == "--payload-kg"  ? "payload_kg"
                             : a == "--wheel-mu"  ? "wheel_mu"
                             : a == "--ball-mu"   ? "ball_mu"
                             : a == "--push-x-ns" ? "push_x_Ns"
                                                  : "push_y_Ns";
            c["challenge"][key] = number<double>(next());
        } else if (a == "--yaw-radps") {
            o.roadYaw = number<double>(next());
            roadOption = roadSelected = true;
        } else if (a == "--side") {
            road.side = next();
            roadOption = roadSelected = true;
        } else if (a == "--out")
            o.out = next();
        else if (a == "--impact-feedback" || a == "--weighted-feedback") {
            require(o.impactFeedback == ImpactFeedback::Off, "choose only one impact feedback variant");
            o.impactFeedback =
                a == "--impact-feedback" ? ImpactFeedback::Pitch : ImpactFeedback::Weighted;
        } else if (a == "--observe-tilt") {
            require(o.command == "road", "--observe-tilt is for offline road trials");
            o.observeTilt = true;
        } else if (a == "--headless")
            o.headless = true;
        else if (a == "--run")
            o.run = next();
        else if (a == "--verify")
            o.verify = true;
        else if (a == "--speed") {
            auto v = next();
            if (v == "unlimited")
                o.speed = 0;
            else {
                o.speed = number<double>(v);
                require(o.speed == .1 || o.speed == .25 || o.speed == 1 || o.speed == 5 || o.speed == 10,
                        "bad speed");
            }
        } else if (a == "--inputs") {
            o.inputLog = next();
        } else if (a == "--input") {
            require(!inputChosen, "choose one --input");
            inputChosen = true;
            o.input = next();
            require(o.input == "keyboard" || o.input == "gamepad" || o.input == "ros2", "unknown input");
            require(o.input != "gamepad" || o.command == "drive", "use drive --input gamepad");
        } else if (a == "--drive-profile") {
            require(o.command == "drive", "--drive-profile is for drive");
            const auto profile = next();
            require(profile == "standard" || profile == "sport", "unknown drive profile");
            c["drive_profile"] = profile;
        } else if (a == "--impact-guard") {
            c["impact_guard"] = true;
        } else if (a == "--gimbal-tau-ms") {
            require(o.command == "drive" || o.command == "road", "gimbal lag requires drive or road");
            c["gimbal_tau_s"] = .001 * number<double>(next());
        } else if (a == "--duration-s") {
            o.duration = number<double>(next());
            require(o.duration >= .01 && o.duration <= 3600, "invalid duration");
        } else if (a == "--renderer") {
            auto value = next();
            require(value == "native" || value == "gpu", "renderer must be native or gpu");
            o.native = value == "native";
        } else if (a == "--screenshot")
            o.capture = true;
        else if (a == "--illustrate")
            o.showAxes = true;
        else if (a == "--frames")
            o.frames = next();
        else if (a == "--camera") {
            o.camera = number<int>(next());
            require(o.camera >= 1 && o.camera <= 6, "invalid camera");
        } else if (a == "--fps") {
            o.fps = number<int>(next());
            require(o.fps > 0 && o.fps <= 240, "invalid fps");
        } else if (a == "--from-s")
            o.from = number<double>(next());
        else if (a == "--until-s")
            o.until = number<double>(next());
        else if (a == "--height-mm")
            c["tray_height_mm"] = number<double>(next());
        else if (a == "--mode")
            c["mast_mass_mode"] = next();
        else if (a == "--stage") {
            require(o.command == "test", "--stage requires test");
            o.stage = next();
        } else if (a == "--controller") {
            o.controller = next();
            require(o.controller == "classical" || isMpc(o.controller) || isStudent(o.controller) ||
                        isSacDrive(o.controller),
                    "unknown controller");
        } else if (a == "--stabilization") {
            auto value = next();
            require(validStabilization(value), "invalid stabilization");
            o.stabilization = value;
        } else if (a == "--maneuver") {
            explicitManeuver = true;
            o.maneuver = maneuverOf(next());
        } else if (a == "--mpc-budget-us") {
            o.budget = number<int>(next());
            require(o.budget >= 1 && o.budget <= 9000, "invalid budget");
        } else if (a == "--margin-mm") {
            o.margin = number<double>(next()) * .001;
            require(o.margin > 0 && o.margin < .175, "invalid margin");
        } else if (a == "--seed") {
            o.firstSeed = o.lastSeed = number<int>(next());
            require(o.firstSeed >= 0 && o.firstSeed <= 1000000, "invalid seed");
        } else if (a == "--seed-range") {
            seedRange = true;
            auto value = next();
            auto colon = value.find(':');
            require(colon != std::string::npos, "use FIRST:LAST");
            o.firstSeed = number<int>(value.substr(0, colon));
            o.lastSeed = number<int>(value.substr(colon + 1));
            require(o.firstSeed >= 0 && o.firstSeed <= o.lastSeed && o.lastSeed <= 1000000,
                    "invalid seeds");
        } else if (a == "--all-heights")
            o.all = true;
        else if (a == "--both-modes")
            o.both = true;
        else if (a == "--compare")
            o.compare = true;
        else if (a == "--drop")
            o.drop = number<double>(next());
        else if (a == "--edge-error")
            o.edge = number<double>(next());
        else if (a == "--jitter-ms")
            o.jitter = number<double>(next());
        else if (a == "--latency-ms") {
            fixedLatency = true;
            c["ir"]["latency"] = number<double>(next()) * .001;
        } else if (a == "--stress")
            o.stress = true;
        else if (a == "--tray-mode") {
            auto mode = next();
            if (mode == "level")
                o.mode = Mode::Level;
            else if (mode == "feedforward")
                o.mode = Mode::Feedforward;
            else if (mode == "closed_loop")
                o.mode = Mode::ClosedLoop;
            else
                throw std::invalid_argument("unknown tray mode");
        } else if (a == "--reuse-k")
            o.reuse = true;
        else if (a == "--dt-ms") {
            auto dt = number<double>(next());
            require(dt == 1 || dt == .5, "dt must be 1 or 0.5 ms");
            c["physics_dt"] = dt * .001;
            c["rates_hz"]["physics"] = int(1000 / dt);
        } else
            throw std::invalid_argument("unknown argument " + a);
    }
    require(!isStudent(o.controller) || o.command == "drive", "student is available for drive only");
    require(!isSacDrive(o.controller) || o.command == "drive", "sac-drive is available for drive only");
    if (!hardwareSelected && o.command != "replay")
        selectHardware(c, readJson("hardware.json"), "d250");
    if (wheelNm) {
        require(c.value("hardware", "") == "d250", "--wheel-nm requires D250");
        auto &motor = c.at("wheel_motor");
        motor["continuous"] = motor["peak"] = wheelNm;
    }
    require(spawn.empty() || road.arena(), "--spawn needs --terrain arena");
    if (road.arena()) {
        require(o.command == "drive" && !roadOption && !explicitManeuver,
                "arena needs drive without single-road settings");
        road.seed = o.firstSeed;
        if (!spawn.empty()) {
            while (road.spawn < int(lanes.size()) && lanes[road.spawn].name != spawn)
                ++road.spawn;
        }
    }
    if (roadSelected || o.command == "road") {
        require(!road.sharp || (!road.dx && !road.dy), "box obstacles have no mesh spacing");
        require(o.command == "road" || o.command == "demo" || o.command == "drive" ||
                    o.command == "bench",
                "use road or demo --terrain");
        require(!o.stress, "use --target-mps with terrain, stress limits follow the requested speed");
        require(!seedRange, "use --seed N for one road episode or tools/roads.py for a batch");
        require(!o.perturb || !fixedLatency, "--perturb already samples sensor latency");
        require(o.command != "road" || !o.capture, "use demo --terrain for a screenshot");
        if (!explicitManeuver)
            o.maneuver = o.roadYaw && *o.roadYaw != 0 ? Maneuver::Turn : Maneuver::Straight;
        require(!o.roadYaw || o.maneuver != Maneuver::Straight || *o.roadYaw == 0,
                "straight requires zero yaw");
        if (o.maneuver != Maneuver::Straight && o.roadYaw.value_or(1.) != 0)
            road.halfWidth = std::ceil(road.speed * 7 + 1);
        road.configure(roadTrack);
        c["road"] = road.config();
    }
    require(o.edge >= 0 && o.edge <= 1 && o.drop >= 0 && o.drop <= 1 && o.jitter >= 0 && o.jitter <= 100,
            "invalid sensor perturbation");
    require(o.stage == "M0" || o.stage == "M1" || o.stage == "M2" || o.stage == "M3" || o.stage == "M4",
            "unknown stage");
    require(!(o.both || o.all) || o.command == "sweep", "sweep flags require sweep");
    require(!o.compare ||
                (o.command == "test" && o.stage == "M3" && !o.stress && c.at("physics_dt") == .001),
            "--compare requires 1 ms test --stage M3");
    require(!o.stress || o.stage == "M3", "--stress requires M3");
    require(!o.showAxes || (o.command == "replay" && !o.verify),
            "--illustrate is a separate replay visualization");
    require(!o.verify || o.command == "replay", "--verify requires replay");
    if (!driveProbe.empty()) {
        require(o.command == "road" && o.observeTilt && c.contains("hardware") &&
                    c.at("wheel_motor").at("continuous") == 6 && o.controller == "mpc21" &&
                    o.stabilization == "recovery" && o.impactFeedback == ImpactFeedback::Off &&
                    o.mode == Mode::ClosedLoop,
                "drive probe needs road --hardware NAME --observe-tilt --controller mpc21 and 6 Nm "
                "(D250: --wheel-nm 6)");
        c["drive_probe"] = driveProbe;
    }
    require(o.command != "replay" || !o.run.empty(), "replay needs --run DIR");
    require(o.study == ControlStudy::Default ||
                ((o.command == "test" || o.command == "road" || o.command == "drive") &&
                 o.controller == "mpc21" && o.stabilization == "recovery" &&
                 o.mode == Mode::ClosedLoop && !o.rollingYaw && !o.scaledLoad &&
                 o.impactFeedback == ImpactFeedback::Off),
            "control study requires a single mpc21 recovery experiment");
    require(!(o.rollingYaw || o.scaledLoad) ||
                (o.controller == "mpc21" && (o.command == "road" || o.command == "test") &&
                 o.mode == Mode::ClosedLoop && (!o.scaledLoad || o.stabilization == "recovery")),
            "model trials require road/test --controller mpc21 (scaled load also needs recovery)");
    require(o.impactFeedback == ImpactFeedback::Off ||
                (o.command == "road" && o.controller == "mpc21" && o.stabilization == "recovery" &&
                 o.mode == Mode::ClosedLoop),
            "impact feedback requires road --controller mpc21 --stabilization recovery");
    require(!c.value("impact_guard", false) || (o.command == "drive" && o.controller == "mpc21" &&
                                                c.value("drive_profile", "standard") == "sport"),
            "--impact-guard requires drive --controller mpc21 --drive-profile sport");
    require(!isMpc22(o.controller) || (o.command == "drive" && o.stabilization == "recovery" &&
                                       o.mode == Mode::ClosedLoop),
            "V2.2 requires drive with recovery");
    require(o.duration == 0 || o.command == "drive", "--duration-s is for drive");
    if (o.duration > 0) {
        const auto dt = std::llround(c.at("physics_dt").get<double>() * 1e6);
        require(dt > 0 && std::llround(o.duration * 1e6) % dt == 0, "duration must align with dt");
    }
    require(o.frames.empty() || o.command == "replay", "--frames requires replay");
    if (o.from || o.until) {
        require(!o.frames.empty(), "time selection requires --frames");
        require(o.from.value_or(0) >= 0 && (!o.until || *o.until > o.from.value_or(0)),
                "invalid frame time range");
    }
    if (o.verify)
        o.headless = true;
    require(o.input != "ros2" || (o.command == "drive" && !o.headless && o.inputLog.empty()),
            "use tools/ros2-drive.sh for live ROS 2 drive");
    require(o.inputLog.empty() || (o.headless && o.command == "drive" && o.duration > 0),
            "--inputs requires drive --headless --duration-s");
    require(!o.headless || o.command != "drive" || !o.inputLog.empty(), "headless drive needs --inputs");
    if (!o.inputLog.empty())
        o.speed = 0;
    require(!o.headless || (!o.showAxes && o.frames.empty() && !o.capture),
            "requested option requires GUI");
    if (o.out.empty())
        o.out = fs::path("run") /
                (o.command + "-" + std::to_string(Clock::now().time_since_epoch().count()) + "-" +
                 std::to_string(getpid()));
    return o;
}
Json trials(const Options &o, const Design &d, const fs::path &root) {
    Scenario sc;
    sc.maneuver = o.maneuver;
    sc.reuseGain = o.reuse;
    sc.seed = o.firstSeed;
    sc.mode = o.mode;
    sc.drop = o.drop;
    sc.edgeError = o.edge;
    sc.jitter = std::llround(o.jitter * 1000);
    Json rows = Json::array();
    int successes = 0;
    bool valid = true;
    auto one = [&](const Design &variant, const std::string &name) {
        Json r;
        try {
            r = runCase(variant, sc, root / name, o);
        } catch (const std::exception &e) {
            r = {{"valid", false}, {"pass", false}, {"error", e.what()}};
            std::cerr << name << " " << e.what() << "\n";
        }
        r["path"] = name;
        rows.push_back(r);
        valid &= r.at("valid").get<bool>();
        successes += r.at("pass").get<bool>();
    };
    auto run = [&](std::string name) { one(d, name); };
    if (o.stage == "M1") {
        sc.stage = Stage::M1;
        sc.duration = 10000000;
        for (int a : {-5, -3, 3, 5}) {
            sc.tilt = a * deg;
            run("tilt" + std::to_string(a));
        }
    } else if (o.stage == "M2") {
        sc.stage = Stage::M2;
        sc.duration = 7100000;
        for (auto offset : {Vec2{.06, 0}, Vec2{-.06, 0}, Vec2{0, .06}, Vec2{0, -.06}, Vec2{.04, .04}}) {
            sc.offset = offset;
            run("ball" + std::to_string(std::lround(offset[0] * 1000)) + "_" +
                std::to_string(std::lround(offset[1] * 1000)));
        }
    } else if (o.stage == "M3") {
        sc.stage = Stage::M3;
        sc.yaw = o.maneuver == Maneuver::Straight ? 0 : d.p.yawNom;
        if (o.stress) {
            sc.stress = true;
            sc.speed = d.p.vStress;
            run("stress");
        } else {
            sc.speed = .3;
            run("low");
            sc.speed = d.p.vNom;
            run("nominal");
        }
    } else if (o.stage == "M4") {
        sc.stage = Stage::M4;
        sc.speed = d.p.vNom;
        for (int i = o.firstSeed; i <= o.lastSeed; ++i) {
            sc.seed = i;
            sc.yaw = o.maneuver == Maneuver::Straight ? 0 : i % 2 ? -d.p.yawNom : d.p.yawNom;
            Design variant = d;
            perturb(sc, variant);
            one(variant, "seed" + std::to_string(i));
        }
    } else
        throw std::invalid_argument("stage");
    int required = o.stage == "M4" && rows.size() == 20 ? 18 : int(rows.size());
    Json outcome = {{"pass", valid && successes >= required},
                    {"valid", valid},
                    {"successes", successes},
                    {"required", required},
                    {"count", rows.size()}};
    save(root / "summary.json", rows.dump(2));
    save(root / "outcome.json", outcome.dump(2));
    return outcome;
}
int sweep(const Options &o, const Design &d) {
    Json heights = o.all ? d.config.at("compare_mm") : Json::array({d.config.at("tray_height_mm")});
    std::vector<std::string> modes = o.both ? std::vector<std::string>{"fixed_mass", "linear_density"}
                                            : std::vector<std::string>{d.mode};
    Json table = Json::array();
    bool all = true;
    for (auto &mode : modes)
        for (auto &h : heights) {
            Json c = d.config;
            c["tray_height_mm"] = h;
            c["mast_mass_mode"] = mode;
            const double height = h.get<double>();
            auto name = std::floor(height) == height && std::abs(height) <= 10000
                            ? std::to_string(int(height))
                            : h.dump();
            auto root = o.out / (name + "_" + mode);
            fs::create_directories(root);
            Json item = {{"H_mm", h}, {"mode", mode}, {"path", root.filename().string()}};
            try {
                Design variant = assemble(c, d.envelopes);
                item["M0"] = preflight(variant, root / "M0", o);
                all &= item.at("M0").at("pass").get<bool>();
                for (bool reuse : {false, true})
                    for (std::string stage : {"M1", "M2", "M3", "stress"}) {
                        if (reuse && stage == "M2")
                            continue; // No balance gain in the fixed-base fixture.
                        Options args = o;
                        args.reuse = reuse;
                        args.stress = stage == "stress";
                        args.stage = args.stress ? "M3" : stage;
                        std::string label = reuse ? "defaultK" : "recomputed";
                        auto dir = root / label / stage;
                        fs::create_directories(dir);
                        auto result = trials(args, variant, dir);
                        item[label][stage] = result;
                        if (!reuse && !args.stress)
                            all &= result.at("pass").get<bool>();
                        all &= result.at("valid").get<bool>();
                    }
            } catch (const std::exception &e) {
                item["error"] = e.what();
                all = false;
            }
            table.push_back(item);
            save(o.out / "sweep.json", table.dump(2));
        }
    return all ? 0 : 1;
}
int run(const Options &o, const Design &d) {
    if (o.command == "road") {
        auto sc = standard(d, o);
        auto variant = d;
        if (o.perturb)
            perturb(sc, variant);
        return runCase(variant, sc, o.out, o).at("pass").get<bool>() ? 0 : 1;
    }
    if (o.command == "bench")
        return benchmark(d, o).at("pass").get<bool>() ? 0 : 1;
    if (o.command == "demo" || o.command == "drive") {
#ifdef TB_GUI
        if (!o.headless)
            return desktop(d, o).at("pass").get<bool>() ? 0 : 1;
#endif
        auto sc = standard(d, o);
        if (o.command == "drive") {
            sc.stage = Stage::Drive;
            sc.yaw = sc.speed = 0;
            sc.duration = std::llround(o.duration * 1e6);
        }
        return runCase(d, sc, o.out, o).at("pass").get<bool>() ? 0 : 1;
    }
    if (o.compare)
        return compareRuns(d, o).at("pass").get<bool>() ? 0 : 1;
    if (o.command == "sweep")
        return sweep(o, d);
    if (o.command == "check" || (o.command == "test" && o.stage == "M0"))
        return preflight(d, o.out, o).at("pass").get<bool>() ? 0 : 1;
    require(o.command == "test", "unknown command");
    return trials(o, d, o.out).at("pass").get<bool>() ? 0 : 1;
}
} // namespace
int main(int argc, char **argv) {
    try {
        if (argc < 2) {
            help();
            return 2;
        }
        if (std::string_view(argv[1]) == "--help" ||
            (argc == 3 && std::string_view(argv[2]) == "--help")) {
            help();
            return 0;
        }
        checkVersion();
        auto c = std::string_view(argv[1]) == "replay" ? Json::object() : readJson("traybot.json");
        auto o = parse(argc, argv, c);
        bool window = !o.headless && (o.command == "demo" || o.command == "drive" ||
                                      o.command == "bench" || o.command == "replay");
#ifdef TB_GUI
        if (window)
            prepareGraphics(argv);
#else
        if (window)
            throw std::invalid_argument("GUI disabled. Configure -DTRAYBOT_GUI=ON or use --headless");
#endif
        if (o.command == "replay") {
            o.out = freshDirectory(o.out);
            return replay(o).at("pass").get<bool>() ? 0 : 1;
        }
        auto d = assemble(c, readJson("boxes_mm.json"));
        o.out = freshDirectory(o.out);
        std::cout << "output=" << o.out << "\n";
        return run(o, d);
    } catch (const std::exception &e) {
        std::cerr << "traybot: " << e.what() << "\n";
        return 2;
    }
}
