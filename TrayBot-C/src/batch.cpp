#include "tb/run.hpp"
#include <fstream>
#include <iostream>
namespace traybot {
namespace {
// Recompute every prediction and action. Only CPU timings depend on the host.
void checkPlans(const fs::path &source, const fs::path &rerun) {
    std::ifstream left(source / "mpc.csv"), right(rerun / "mpc.csv");
    std::string x, y;
    auto fields = [](std::string &row) {
        if (row.ends_with('\r'))
            row.pop_back();
        auto view = std::string_view(row);
        auto submitted = view.rfind(',');
        auto turnaround = view.rfind(',', submitted - 1);
        auto solve = view.find(',', view.find(',', view.find(',') + 1) + 1);
        auto iterations = view.find(',', solve + 1);
        require(iterations < turnaround && turnaround < submitted && submitted < view.size(),
                "malformed MPC row");
        return std::array{view.substr(0, solve), view.substr(iterations, turnaround - iterations),
                          view.substr(submitted)};
    };
    size_t row = 0;
    while (std::getline(left, x)) {
        require(bool(std::getline(right, y)) && fields(x) == fields(y),
                "MPC prediction or action differs at row " + std::to_string(++row));
    }
    require(left.eof() && !std::getline(right, y) && right.eof(), "MPC records differ in length");
}
Scenario restore(const Json &meta) {
    const auto &t = meta.at("trial");
    Scenario sc;
    auto name = t.at("stage");
    sc.maneuver = maneuverOf(t.value("maneuver", std::string("turn")));
    sc.stage = name == "M1"   ? Stage::M1
               : name == "M2" ? Stage::M2
               : name == "M3" ? Stage::M3
               : name == "M4" ? Stage::M4
                              : Stage::Drive;
    sc.tilt = t.value("tilt_rad", t.at("tilt_deg").get<double>() * deg);
    sc.offset = t.at("offset_m").get<Vec2>();
    sc.mode = t.at("mode") == "level"         ? Mode::Level
              : t.at("mode") == "feedforward" ? Mode::Feedforward
                                              : Mode::ClosedLoop;
    sc.seed = t.at("seed");
    sc.duration = t.at("duration_us");
    sc.speed = t.at("speed");
    sc.yaw = t.at("yaw");
    sc.stress = t.at("stress");
    sc.reuseGain = t.at("gain") == "830";
    sc.drop = t.at("drop");
    sc.edgeError = t.at("edge");
    sc.jitter = t.at("jitter_us");
    return sc;
}
} // namespace
Scenario standard(const Design &d, const Options &o) {
    Scenario s;
    s.speed = d.p.vNom;
    if (d.config.contains("road") && d.config.at("road").at("kind") != "arena") {
        s.speed = d.config.at("road").at("target_mps");
        s.stress = s.speed > d.p.vNom;
    }
    s.maneuver = o.maneuver;
    s.yaw = o.maneuver == Maneuver::Straight ? 0 : d.p.yawNom;
    if (o.roadYaw) {
        require(std::abs(*o.roadYaw) <= d.p.yawNom, "road turn exceeds nominal yaw limit");
        s.yaw = *o.roadYaw;
    }
    s.mode = o.mode;
    s.seed = o.firstSeed;
    s.drop = o.drop;
    s.edgeError = o.edge;
    s.jitter = std::llround(o.jitter * 1000);
    s.reuseGain = o.reuse;
    return s;
}
namespace {
Json difference(const Json &a, const Json &b) {
    Json out;
    for (auto name : {"ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae"}) {
        if (!a.at(name).is_null() && !b.at(name).is_null())
            out[name] = b[name].get<double>() - a[name].get<double>();
    }
    for (int i = 0; i < 4; i++)
        out["peak_Nm"].push_back(b["peak_Nm"][i].get<double>() - a["peak_Nm"][i].get<double>());
    out["flipped"] = a["pass"] != b["pass"];
    return out;
}
Json firstDifference(const fs::path &a, const fs::path &b) {
    Player x(a), y(b);
    size_t n = std::min(x.size(), y.size());
    for (size_t i = 0; i < n; i++) {
        auto u = x.read(i), v = y.read(i);
        if (std::memcmp(&u, &v, sizeof u) != 0)
            return Json{{"frame", i}, {"t", u.t}};
    }
    if (x.size() != y.size())
        return Json{{"frame", n}, {"length", true}};
    return nullptr;
}
} // namespace
Json replay(const Options &o) {
    auto meta = readJson(o.run / "manifest.json"), old = readJson(o.run / "metrics.json");
    require(digest(o.run / "model.xml") == meta.at("model_sha256").get<std::string>(), "model changed");
    require(digest(o.run / "replay.bin") == old.at("replay_sha256").get<std::string>(),
            "replay changed");
    require(old.at("model_sha256") == meta.at("model_sha256") && old.at("trial") == meta.at("trial"),
            "inconsistent model or trial metadata");
    require(old.contains("inputs_sha256") &&
                digest(o.run / "inputs.csv") == old.at("inputs_sha256").get<std::string>(),
            "missing or changed inputs");
    const auto controller = meta.at("trial").value("controller", "classical");
    if (isMpc(controller) || old.contains("mpc_sha256"))
        require(old.contains("mpc_sha256") &&
                    digest(o.run / "mpc.csv") == old.at("mpc_sha256").get<std::string>(),
                "missing or changed MPC log");
    Player player(o.run);
    require(player.size() == old.at("log_frames"), "incomplete replay");
    Design d = assemble(meta.at("config"), meta.at("boxes"));
    Json result = {{"source", o.run.string()},
                   {"frames", player.size()},
                   {"duration_s", player.size() ? player.read(player.size() - 1).t : 0.},
                   {"pass", true}};
    if (o.verify) {
        auto sc = restore(meta);
        auto opts = o;
        const int sensors = meta.at("trial").value("sensor_version", 1);
        require(sensors == 1 || sensors == 2, "unknown sensor version");
        opts.legacySensors = sensors == 1;
        if (isStudent(controller)) {
            const auto &trial = meta.at("trial");
            opts.legacyDaggerEstimator = controller == "dagger" && !trial.contains("ball_estimator");
            require(opts.legacyDaggerEstimator || trial.value("ball_estimator", "") == "imu_compensated",
                    "unknown student ball estimator");
        }
        auto study = meta.at("trial").value("control_study", "default");
        auto choice = std::find(std::begin(studyNames), std::end(studyNames), study);
        require(choice != std::end(studyNames), "unknown control study");
        opts.study = ControlStudy(choice - std::begin(studyNames));
        opts.rollingYaw = meta.at("trial").value("rolling_yaw", false);
        opts.scaledLoad = meta.at("trial").value("scaled_load", false);
        opts.controller = meta.at("trial").value("controller", std::string("classical"));
        opts.stabilization = meta.at("trial").value("stabilization", std::string("standard"));
        if (meta.at("trial").value("impact_feedback", false))
            opts.impactFeedback = ImpactFeedback::Pitch;
        if (meta.at("trial").value("weighted_feedback", false))
            opts.impactFeedback = ImpactFeedback::Weighted;
        opts.observeTilt = meta.at("trial").value("observe_tilt", false);
        opts.margin = meta.at("trial").value("margin_m", .025);
        opts.budget = meta.at("trial").value("budget_us", 6000);
        opts.speed = 0;
        auto fresh = runCase(d, sc, o.out / "rerun", opts);
        if (sensors >= 2 && isMpc(controller))
            checkPlans(o.run, o.out / "rerun");
        if (isStudent(controller))
            require(fresh.at("trial").at("actor_sha256") == meta.at("trial").at("actor_sha256"),
                    "student checkpoint changed");
        if (isSacDrive(controller))
            require(fresh.at("trial").at("chassis_sha256") == meta.at("trial").at("chassis_sha256") &&
                        fresh.at("trial").at("tray_sha256") == meta.at("trial").at("tray_sha256"),
                    "SAC checkpoint changed");
        if (isStudent(controller) && controller.ends_with("-quiet"))
            require(fresh.at("trial").at("rest_feedback") == meta.at("trial").at("rest_feedback"),
                    "student rest feedback changed");
        auto delta = firstDifference(o.run, o.out / "rerun");
        bool ok = delta.is_null() && fresh.at("end") == old.at("end") &&
                  fresh.at("valid") == old.at("valid") && fresh.at("pass") == old.at("pass") &&
                  fresh.at("model_sha256") == meta.at("model_sha256");
        result["first_difference"] = delta;
        result["pass"] = ok;
        result["type"] = "reintegration";
        result["metrics_delta"] = difference(old, fresh);
    } else {
        result["type"] = "playback";
#ifdef TB_GUI
        if (!o.headless) {
            require(player.size() > 0, "interrupted before the first physics step");
            result["window"] = viewReplay(d, o, meta);
        }
#endif
    }
    save(o.out / "replay.json", result.dump(2));
    std::cout << result << "\n";
    return result;
}
Json compareRuns(const Design &d, const Options &o) {
    Json grouped;
    bool pass = true;
    for (bool low : {true, false}) {
        auto sc = standard(d, o);
        if (low)
            sc.speed = .3;
        auto root = o.out / (low ? "low" : "nominal");
        Json row;
        size_t count = sc.duration / d.p.rate.dt;
        for (Mode mode : {Mode::Level, Mode::Feedforward, Mode::ClosedLoop}) {
            sc.mode = mode;
            auto m = runCase(d, sc, root / modeName(mode), o);
            row[modeName(mode)] = m;
            pass &= m.at("valid").get<bool>() && (mode != Mode::ClosedLoop || m.at("pass").get<bool>());
            count = std::min(count, m.at("log_frames").get<size_t>());
        }
        for (Mode mode : {Mode::Level, Mode::Feedforward, Mode::ClosedLoop}) {
            Player reader(root / modeName(mode));
            Moments radius;
            for (size_t i = 0; i < count; i++)
                radius.add(1000 * eigen(reader.read(i).ball).norm());
            row[modeName(mode)]["common_rms_mm"] = radius.rms();
        }
        row["common_s"] = count * seconds(d.p.rate.dt);
        auto c = d.config;
        c["physics_dt"] = .0005;
        c["rates_hz"]["physics"] = 2000;
        auto half = runCase(assemble(c, d.envelopes), sc, root / "half", o);
        row["half"] = half;
        row["half_minus_full"] = difference(row["closed_loop"], half);
        pass &= half.at("pass").get<bool>();
        grouped[low ? "low" : "nominal"] = row;
    }
    grouped["pass"] = pass;
    save(o.out / "compare.json", grouped.dump(2));
    return grouped;
}
Json benchmark(const Design &d, const Options &o) {
    auto sc = standard(d, o);
    Json table;
    bool pass = true;
    auto opts = o;
    opts.speed = 0;
    auto base = o.out / "record" / "0";
    for (auto name : {"compute", "record", "gui"}) {
        bool gui = std::string_view(name) == "gui";
        if (gui && o.headless)
            continue;
        Json jobs = Json::array();
        Moments rates;
        for (int i = -1; i < 5; i++) {
            auto dir = o.out / name / (i < 0 ? "warmup" : std::to_string(i));
            Json result;
            if (!gui)
                result = runCase(d, sc, dir, opts, std::string_view(name) == "record");
#ifdef TB_GUI
            else {
                auto win = o;
                win.out = dir;
                win.speed = 1;
                result = desktop(d, win, true);
            }
#endif
            bool full = result.at("pass").get<bool>();
            if (gui) {
                const auto &floor = result.at("graphics").at("min_rolling_fps");
                bool realtime = !floor.is_null() && floor.get<int>() >= 30 && result.at("fps") >= 30 &&
                                std::abs(result.at("rtf").get<double>() - 1.) <= .01;
                result["realtime_pass"] = realtime;
                pass &= realtime;
            }
            pass &= full;
            if (i < 0)
                continue;
            if (full)
                rates.add(result.at("rtf").get<double>());
            if ((gui || std::string_view(name) == "record") && dir != base && full) {
                Json reference = readJson(base / "metrics.json");
                result["delta"] = difference(reference, result);
                bool match = reference.at("replay_sha256").get<std::string>() ==
                             result.at("replay_sha256").get<std::string>();
                result["identical"] = match;
                if (!match) {
                    result["first_difference"] = firstDifference(base, dir);
                    pass = false;
                }
            }
            jobs.push_back(result);
        }
        table[name] = {{"jobs", jobs}, {"completed", rates.n}, {"mean_rtf", rates.mean()}};
    }
    table["pass"] = pass;
    save(o.out / "bench.json", table.dump(2));
    return table;
}
} // namespace traybot
