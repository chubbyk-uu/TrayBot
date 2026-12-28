#include "tb/run.hpp"
#include "dagger.hpp"
#include "sac_drive.hpp"
#include "tb/mpc.hpp"
#include "tb/pacing.hpp"
#include <ctime>
#include <dlfcn.h>
#include <iostream>
namespace traybot {
namespace {
Json manifest(const Design &d, const Model &m, const fs::path &dir, const Options &opts) {
    fs::create_directories(dir);
    save(dir / "model.xml", m.xml);
    auto verify = m.verify(d);
    auto &r = d.p.rate;
    std::cout << mj_versionString() << " hardware=" << d.config.value("hardware", "base")
              << " wheel_Nm=" << d.p.wheel.limit << " H=" << d.p.H * 1000 << " mm " << d.mode
              << " O=" << verify["O_m"] << " m mass=" << d.p.mass << "/" << verify["mass"].get<double>()
              << " kg cg=" << verify["cg_m"].get<double>()
              << " m axes=+Y,+Y,+Y,+X dt/motor/imu/inner/ir/outer(us)=" << r.dt << "/" << r.motor << "/"
              << r.imu << "/" << r.inner << "/" << r.ir << "/" << r.outer << "\n";
    Dl_info lib{};
    require(dladdr(reinterpret_cast<void *>(mj_version), &lib) && lib.dli_fname,
            "cannot resolve loaded MuJoCo library");
    Json meta = {{"sdk", mj_versionString()},
                 {"header", mjVERSION_HEADER},
                 {"compiler", __VERSION__},
                 {"build", TB_BUILD},
                 {"cli", opts.args},
                 {"schema", Observation::schema},
                 {"config", d.config},
                 {"boxes", d.envelopes},
                 {"derived", d.summary()},
                 {"loaded", verify},
                 {"model_sha256", digest(dir / "model.xml")},
                 {"library", lib.dli_fname},
                 {"library_sha256", digest(lib.dli_fname)},
                 {"executable_sha256", digest("/proc/self/exe")}};
    return meta;
}
} // namespace
Json preflight(const Design &d, const fs::path &dir, const Options &opts) {
    Model m(d, Fixture::Free);
    auto meta = manifest(d, m, dir, opts);
    save(dir / "manifest.json", meta.dump(2));
    auto checks = checkPhysics(d, m);
    save(dir / "pairs.json", checks["clearance"]["rows"].dump(2));
    checks["clearance"].erase("rows");
    save(dir / "metrics.json", checks.dump(2));
    std::cout << "M0 " << checks.at("pass") << " gap_mm=" << checks["clearance"]["bound_mm"]
              << " slope=" << checks["slope"]["m_s2"] << "\n";
    return checks;
}
Json runCase(const Design &d, Scenario sc, const fs::path &dir, const Options &opts, bool record,
             Session *live) {
    sc.legacySensors = opts.legacySensors;
    Params p = d.controllerParams();
    require(validStabilization(opts.stabilization), "invalid stabilization");
    p.adaptive = opts.stabilization != "standard";
    p.recovery = opts.stabilization == "recovery";
    Model model(d, sc.stage == Stage::M1   ? Fixture::Locked
                   : sc.stage == Stage::M2 ? Fixture::Base
                                           : Fixture::Free);
    auto meta = manifest(d, model, dir, opts);
    if (d.config.contains("challenge")) {
        meta["challenge"] = d.config.at("challenge");
        meta["challenge"]["policy_mass_kg"] = p.mass;
        meta["challenge"]["plant_mass_kg"] = d.p.mass;
        meta["challenge"]["policy_turn_drag_Nm"] = p.turnDrag;
        meta["challenge"]["plant_wheel_mu"] = d.muWheel;
        meta["challenge"]["plant_ball_mu"] = d.muBall;
        meta["challenge"]["pulse_start_us"] = model.pulse.start;
        meta["challenge"]["pulse_duration_us"] = model.pulse.duration;
        meta["challenge"]["pulse_force_world_N"] = model.pulse.force;
        meta["challenge"]["pulse_site"] = "O on F";
    }
    if (sc.reuseGain) {
        auto base = d.config;
        base.erase("challenge");
        base["tray_height_mm"] = 830.;
        base["mast_mass_mode"] = "fixed_mass";
        p.lqr.K = assemble(base, d.envelopes).p.lqr.K;
    }
    const bool student = isStudent(opts.controller);
    const bool sacDrive = isSacDrive(opts.controller);
    const bool quiet = student && opts.controller.ends_with("-quiet");
    if (student || sacDrive)
        require(sc.stage == Stage::Drive && sc.mode == Mode::ClosedLoop &&
                    d.config.value("hardware", "") == "d250" && p.wheel.limit == 8 &&
                    p.gimbal.limit == 4,
                "learned drive policy needs D250 drive with 8/4 Nm limits");
    if (isMpc22(opts.controller)) {
        p.v22.mask = V22::WorldRoll | V22::FadeLead | V22::FullRollWn;
        if (opts.controller == "mpc22-fast")
            p.v22.mask |= V22::Profile | V22::AngleKeepMpc;
    }
    bool useMpc = isMpc(opts.controller) && sc.stage != Stage::M1 &&
                  sc.mode == Mode::ClosedLoop;
    // The student learned from the IMU-compensated optical filter in E6.
    // Keep the same estimator in drive mode without instantiating an MPC.
    p.enhanced = (useMpc && opts.controller != "mpc") || (student && !opts.legacyDaggerEstimator) ||
                 sacDrive;
    if (sacDrive)
        p.adaptive = true;
    p.impactFeedback = opts.impactFeedback;
    p.configureStudy(opts.study);
    p.rollingYaw = opts.rollingYaw;
    p.scaledLoad = opts.scaledLoad;
    MpcSettings cfg{opts.speed > 0 && opts.speed <= 1 && !opts.verify,
                    sc.stress,
                    sc.maneuver == Maneuver::Brake,
                    opts.budget,
                    {},
                    opts.margin};
    std::vector<DeadlineEvent> deadlines;
    if (useMpc && opts.verify) {
        std::ifstream input(opts.run / "mpc.csv");
        std::string line;
        auto readLine = [&] {
            if (!std::getline(input, line))
                return false;
            if (line.ends_with('\r'))
                line.pop_back();
            return true;
        };
        require(readLine() && line == Recorder::planHeader, "invalid MPC header");
        const auto columns = std::count(line.begin(), line.end(), ',');
        while (readLine()) {
            require(std::count(line.begin(), line.end(), ',') == columns, "invalid MPC row");
            auto pos = line.find(',');
            require(line.substr(0, pos) == std::to_string(deadlines.size() * p.rate.outer),
                    "missing or unordered MPC timestamps");
            const bool noSource = line.compare(pos + 1, 2, "0,") == 0;
            pos = line.find(',', pos + 1) + 1;
            auto status = line.substr(pos, line.find(',', pos) - pos);
            DeadlineEvent event;
            if (status == "timeout")
                event.unavailable = SolveStatus::Timeout;
            else if (status == "stale")
                event.unavailable = SolveStatus::Stale;
            else
                require(status == "waiting" || status == "solved" || status == "no_measurement" ||
                            status == "invalid" || status == "no_solution",
                        "unknown MPC status");
            require(line.ends_with(",1") || line.ends_with(",0"), "invalid MPC submission flag");
            event.submitted = line.ends_with(",1");
            // A missed tick has no source or iterations. A late answer also
            // reports stale, but contains the old request's time and prediction.
            auto solve = line.find(',', pos) + 1;
            auto iterations = line.find(',', solve) + 1;
            event.deferReady = !event.submitted && noSource &&
                               (status == "stale" || status == "no_measurement") &&
                               line.compare(iterations, 2, "0,") == 0;
            deadlines.push_back(event);
        }
        const auto frames = readJson(opts.run / "metrics.json").at("log_frames").get<Us>();
        require(input.eof() &&
                    Us(deadlines.size()) == (frames * p.rate.dt + p.rate.outer - 1) / p.rate.outer,
                "incomplete MPC decisions");
        cfg.deadlines = deadlines;
    }
    meta["trial"] = {{"stage", stageName(sc.stage)},
                     {"stabilization", opts.stabilization},
                     {"controller", (useMpc || student || sacDrive) ? opts.controller : "classical"},
                     {"maneuver", maneuverName(sc.maneuver)},
                     {"budget_us", cfg.budget},
                     {"margin_m", cfg.margin},
                     {"async_mpc", useMpc && cfg.paced},
                     {"mode", modeName(sc.mode)},
                     {"seed", sc.seed},
                     {"tilt_deg", sc.tilt / deg},
                     {"offset_m", sc.offset},
                     {"speed", sc.speed},
                     {"yaw", sc.yaw},
                     {"stress", sc.stress},
                     {"duration_us", sc.duration},
                     {"delay_us", p.latency},
                     {"drop", sc.drop},
                     {"edge", sc.edgeError},
                     {"jitter_us", sc.jitter},
                     {"sensor_version", sc.legacySensors ? 1 : 2},
                     {"gain", sc.reuseGain ? "830" : "recomputed"},
                     {"K", {p.lqr.K[0], p.lqr.K[1], p.lqr.K[2], p.lqr.K[3]}},
                     {"logging", record}};
    if (opts.input == "ros2")
        meta["trial"]["input_device"] = "ros2";
    if (student) {
        meta["trial"]["actor_sha256"] = StudentDrive::sha(opts.controller);
        meta["trial"]["actor_hz"] = 200;
        if (quiet) {
            constexpr auto rest = rl::student::RestFeedback::quiet();
            meta["trial"]["rest_feedback"] = {rest.position, rest.velocity};
        }
        if (p.enhanced)
            meta["trial"]["ball_estimator"] = "imu_compensated";
        meta["trial"]["command_profile"] = "jerk_limited";
    }
    if (sacDrive) {
        meta["trial"]["chassis_sha256"] = SacDrive::chassisSha;
        meta["trial"]["tray_sha256"] = SacDrive::traySha;
        meta["trial"]["actor_hz"] = 50;
        meta["trial"]["ball_estimator"] = "imu_compensated";
        meta["trial"]["command_profile"] = "jerk_limited";
    }
    {
        auto initial = model.data();
        model.reset(initial.get(), p, sc.tilt, eigen(sc.offset));
        for (int i = 0; i < initial->ncon; ++i)
            require(initial->contact[i].dist >= -1e-8, "initial penetration");
        meta["initial"] = {{"qpos", std::vector<double>(initial->qpos, initial->qpos + model.m->nq)},
                           {"qvel", std::vector<double>(initial->qvel, initial->qvel + model.m->nv)}};
        meta["trial"]["tilt_rad"] = sc.tilt;
    }
    if (d.config.contains("hardware")) {
        meta["trial"]["hardware"] = d.config.at("hardware");
        meta["trial"]["continuous_Nm"] = {p.wheel.limit, p.wheel.limit, p.gimbal.limit, p.gimbal.limit};
    }
    if (d.config.contains("drive_probe")) {
        meta["trial"]["drive_probe"] = d.config.at("drive_probe");
        meta["trial"]["wheel_curve_rpm"] = {p.wheel.knee * rpm, p.wheel.noLoad * rpm};
    }
    if (opts.impactFeedback == ImpactFeedback::Pitch)
        meta["trial"]["impact_feedback"] = true;
    if (p.study != ControlStudy::Default) {
        meta["trial"]["control_study"] = studyNames[int(p.study)];
        meta["trial"]["yaw_effort"] = p.yawEffort;
        meta["trial"]["yaw_response"] = {p.gains.response, p.gains.change};
    }
    if (p.rollingYaw)
        meta["trial"]["rolling_yaw"] = true;
    if (p.scaledLoad)
        meta["trial"]["scaled_load"] = true;
    if (opts.impactFeedback == ImpactFeedback::Weighted)
        meta["trial"]["weighted_feedback"] = true;
    if (opts.observeTilt)
        meta["trial"]["observe_tilt"] = true;
    save(dir / "manifest.json", meta.dump(2));
    Environment env(model, opts.observeTilt);
    Evaluation eval(p, sc);
    if (d.config.contains("road") && d.config.at("road").at("kind") != "arena")
        eval.road.emplace().road = Road::load(d.config.at("road"));
    else if (d.config.contains("road")) {
        const auto &origin = lanes.at(Road::load(d.config.at("road")).spawn);
        eval.envOrigin = {origin.x, origin.y};
    }
    std::unique_ptr<Recorder> recorder;
    if (record) {
        recorder = std::make_unique<Recorder>(dir, p, Recorder::bufferSize(p.rate.dt));
        eval.log = recorder.get();
    }
    env.sink = &eval;
    std::unique_ptr<Controller> algorithm;
    if (student)
        algorithm =
            std::make_unique<StudentDrive>(p, d.mode == "linear_density", opts.controller, quiet);
    else if (sacDrive)
        algorithm = std::make_unique<SacDrive>(
            p, d.mode == "linear_density",
            p.sportDrive ? d.config.at("sport_drive").at("a_max").get<double>() : p.aNom);
    else if (useMpc)
        algorithm = std::make_unique<Predictive>(p, sc.stage, cfg);
    else
        algorithm = std::make_unique<Classical>(p, sc.stage, sc.mode);
    auto &control = *algorithm;
    control.reset(env.reset(p, sc).metadata);
    InputLog inputs(sc.duration);
    const bool scripted = !opts.inputLog.empty();
    if (scripted) {
        inputs.load(opts.inputLog);
        require(!inputs.commands.empty(), "empty drive inputs");
        Us last = 0;
        for (const auto &entry : inputs.commands) {
            const auto &c = entry.command;
            require(c.action == Action::Input && entry.tick >= last && entry.tick % p.rate.dt == 0 &&
                        entry.tick < sc.duration && std::abs(c.motion.forward_mps) <= p.vNom &&
                        std::abs(c.motion.yaw_radps) <= p.yawNom,
                    "invalid timed drive input");
            last = entry.tick;
        }
    }
    if (opts.verify)
        inputs.load(opts.run);
    size_t next = 0;
    bool pause = false, single = false;
    MotionCommand target{};
    Shaper studentSpeed, studentYaw;
    auto last = Clock::now();
    if (live) {
        eval.display = live;
        live->factor = opts.speed;
    }
    auto realStart = std::chrono::system_clock::now();
    auto start = Clock::now();
    auto cpu = std::clock();
    double factor = opts.speed;
    Pacer pacer(factor);
    if (live)
        live->accepting = true;
    while (env.end == End::None) {
        Us t = env.observation().now_us;
        auto command = [&](Command c) {
            switch (c.action) {
            case Action::Input:
                target = c.motion;
                break;
            case Action::Reset:
                env.interrupt(End::Reset);
                break;
            case Action::Takeover:
            case Action::Quit:
                env.interrupt(End::Takeover);
                break;
            case Action::Pause:
                pause = !pause;
                break;
            case Action::Rate:
                factor = c.speed;
                break;
            case Action::Step:
                single = true;
                pause = true;
                break;
            }
        };
        if (live) {
            Command cmd;
            while (live->commands.pop(cmd)) {
                inputs.record(t, cmd);
                command(cmd);
                if (cmd.action == Action::Input)
                    last = live->origin + std::chrono::microseconds(cmd.wall_us);
                else {
                    if (cmd.action == Action::Pause || cmd.action == Action::Step)
                        last = Clock::now();
                    pacer.reset(factor);
                }
            }
            if (live->stop.load() && env.end == End::None) {
                Command stop{Us(micros(live->origin, Clock::now())), Action::Takeover};
                inputs.record(t, stop);
                command(stop);
            }
            if (env.end != End::None)
                break;
            live->paused = pause;
            live->factor = factor;
            if (pause && !single) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            auto now = Clock::now();
            if (now - last > std::chrono::milliseconds(250) &&
                (target.forward_mps || target.yaw_radps)) {
                target = {};
                inputs.record(t, {Us(micros(live->origin, now)), Action::Input, {}, 0});
            }
        }
        if (opts.verify || scripted) {
            while (next < inputs.commands.size() && inputs.commands[next].tick == t)
                command(inputs.commands[next++].command);
            if (env.end != End::None)
                break;
        }
        if (sc.stage == Stage::Drive && p.rate.at(t).outer) {
            // The student learned from smooth trajectory references. Keep raw stick
            // commands in inputs.csv and shape only the manual velocity reference.
            auto ref = target;
            if (student) {
                const double dt = seconds(p.rate.outer);
                ref.forward_mps =
                    studentSpeed.advance(target.forward_mps, p.vNom, p.aNom, p.jerk, dt, true);
                ref.yaw_radps =
                    studentYaw.advance(target.yaw_radps, p.yawNom, p.yawAccel, p.yawJerk, dt, true);
            }
            env.setReference(ref);
        }
        auto r = env.tick(control, live != nullptr || opts.verify || scripted);
        if (!single)
            pacer.advance(r.steps * p.rate.dt);
        single = false;
    }
    if (live) {
        live->accepting = false;
        live->completed = true;
    }
    double wall = std::max(1e-9, micros(start, Clock::now()) * 1e-6);
    double realSeconds =
        std::chrono::duration<double>(std::chrono::system_clock::now() - realStart).count();
    double cpuTime = double(std::clock() - cpu) / CLOCKS_PER_SEC;
    auto metrics = eval.metrics(env);
    int impact = env.last().truth.groundGeom;
    if (impact >= 0) {
        auto label = [&](mjtObj type, int id) -> std::string {
            auto name = mj_id2name(model.m.get(), type, id);
            return name ? std::string(name) : std::to_string(id);
        };
        metrics["ground_contact"] = {{"geom", label(mjOBJ_GEOM, impact)},
                                     {"body", label(mjOBJ_BODY, model.m->geom_bodyid[impact])}};
    }
    if (record) {
        inputs.save(dir);
        metrics["inputs_sha256"] = digest(dir / "inputs.csv");
    }
    metrics["realtime_minus_monotonic_s"] = realSeconds - wall;
    metrics["sleep_s"] = pacer.sleepSeconds;
    metrics["compute_rtf"] =
        seconds(env.observation().now_us) / std::max(1e-9, wall - pacer.sleepSeconds);
    metrics["command_drops"] = live ? live->commandDrops.load() : 0;
    if (inputs.overflow || (live && live->commandDrops.load())) {
        metrics["valid"] = false;
        metrics["pass"] = false;
        metrics["error"] = "incomplete inputs";
    }
    metrics["input_count"] = inputs.commands.size();
    if (recorder) {
        recorder->close(env.end, env.observation().now_us);
        metrics["log_capacity"] = Recorder::bufferSize(p.rate.dt);
        metrics["log_frames"] = recorder->written;
        metrics["log_drops"] = recorder->drops;
        if (recorder->failed || recorder->drops || recorder->written != size_t(env.counts.steps)) {
            metrics["valid"] = false;
            metrics["pass"] = false;
            metrics["error"] = "incomplete log";
        }
        if (useMpc && !recorder->failed)
            metrics["mpc_sha256"] = digest(dir / "mpc.csv");
        if (!recorder->failed)
            metrics["replay_sha256"] = digest(dir / "replay.bin");
    }
    metrics["timings_us"] = performance(env.times);
    metrics["wall_s"] = wall;
    metrics["cpu_percent"] = 100 * cpuTime / wall;
    metrics["steps_s"] = env.counts.steps / wall;
    metrics["rtf"] = seconds(env.observation().now_us) / wall;
    metrics["trial"] = meta["trial"];
    if (d.config.contains("road") && !eval.road)
        metrics["arena"] = d.config.at("road");
    metrics["model_sha256"] = meta["model_sha256"];
    metrics["log_flush_s"] = micros(start, Clock::now()) * 1e-6 - wall;
    save(dir / "metrics.json", metrics.dump(2));
    std::cout << dir << " " << metrics["end"] << " pass=" << metrics["pass"]
              << " peak_Nm=" << metrics["peak_Nm"] << " ball_mm=" << metrics["ball_peak_mm"] << "\n";
    return metrics;
}
} // namespace traybot
