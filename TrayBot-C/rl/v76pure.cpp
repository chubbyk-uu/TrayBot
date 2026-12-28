// Fixed-length rollouts for all three stages. Only Policy::decide sees the actor inputs.
#include "tb/session.hpp"
#include "trial.hpp"
#include "v76.hpp"
#include <chrono>
#include <thread>

namespace traybot::pure {
using namespace rl;
using namespace v76;

constexpr auto fields = std::to_array<const char *>(
    {"dt",        "end",          "episode",     "age",        "ticks",      "raw_v",     "raw_w",
     "ref_v",     "ref_w",        "v",           "yaw",        "ev",         "ew",        "x",
     "y",         "cross",        "pitch",       "roll",       "lean",       "rate",      "gp",
     "gr",        "joint_rate",   "ball",        "ball_peak",  "drift",      "parked",    "sat",
     "slew",      "pitch_torque", "roll_torque", "wheel_peak", "deck_peak",  "push",      "left",
     "right",     "air_left",     "air_right",   "load_left",  "load_right", "slip",      "missing",
     "front",     "rear",         "touchdown",   "tilt_rate",  "tray_slew",  "park_x",    "park_y",
     "park_dx",   "park_dy",      "raw_ev",      "raw_ew",     "mid_raw_v",  "mid_raw_w", "mid_ref_v",
     "mid_ref_w", "heading",      "air_ms_l",    "air_ms_r",   "contact_l",  "contact_r", "inner_ms",
     "ball_rms",  "outward",      "roll_rate",   "tray_sat",   "roll_sat",   "ball_speed_rms",
     "ball_speed_peak", "by_peak", "by_outward", "by_danger_speed", "by_pred_peak", "r_stop_peak",
     "by_stop_peak"});
constexpr int privileged = 38;
constexpr int state = dim<false> + privileged;
constexpr int action = 4 + 4 + 2 + 4; // means, samples, effective wheel increments, targets
constexpr int stride = 2 * state + dim<true> + action + int(fields.size());
constexpr double trayParkFloor = .005;
constexpr double trayParkScale = .2;

// Sampling only. The previous latch alone cannot detect a push during a hold.
float trayFactor(const Observation &o, bool latched, double scale) {
    if (!latched || o.reference.forward_mps || o.reference.yaw_radps)
        return 1.f;
    const double motion = std::max({std::abs(o.forward_mps) / .15, std::abs(o.yaw_radps) / .25,
                                    std::abs(o.pitch_rate) / .12, std::abs(o.sensors.body.gyro[0]) / .12});
    const double u = std::clamp((motion - .25) / .75, 0., 1.);
    return float(scale + (1. - scale) * u * u * (3 - 2 * u));
}

struct Course {
    Road road;
    Scenario sc;
    Pulse push;
    Environment::ScanFault gap{};
    std::vector<std::array<double, 3>> knots;
    std::vector<double> friction;
    std::array<double, 4> wave{};
    std::array<double, 5> swing{}; // [amp_p, amp_r, freq_p, freq_r, phase_r]
    double follow{}, mu{}, payload{};
    bool fixed{}, density{};
    int limit{};
    Design physical(Json cfg, const Json &boxes, const Json &s) {
        fixed = s.at("fixed");
        double steps = s.at("seconds").get<double>() * 50;
        require(steps > 0 && steps <= 6400 && std::abs(steps - std::round(steps)) < 1e-7,
                "20 ms boundaries");
        limit = int(std::round(steps));
        cfg["mast_mass_mode"] = s.at("mode");
        cfg["tray_height_mm"] = s.at("height");
        density = s.at("mode") == "linear_density";
        if (s.value("sport", false))
            cfg["drive_profile"] = "sport";
        if (s.value("half", false)) {
            cfg["physics_dt"] = .0005;
            cfg["rates_hz"]["physics"] = 2000;
        }
        if (s.contains("latency_ms"))
            cfg["ir"]["latency"] = .001 * s.at("latency_ms").get<double>();
        if (s.contains("lag_ms"))
            cfg["gimbal_tau_s"] = .001 * s.at("lag_ms").get<double>();
        cfg["challenge"] = s.at("challenge");
        payload = s.at("challenge").value("payload_kg", 0.);
        sc.stage = fixed ? Stage::ChassisTraining : Stage::M3;
        sc.seed = s.at("seed");
        sc.speed = s.at("speed");
        sc.yaw = s.value("yaw", 0.);
        sc.maneuver = maneuverOf(s.value("maneuver", "straight"));
        sc.duration = Us(limit + 1) * period;
        sc.tilt = s.at("tilt").get<double>() * deg;
        sc.offset = s.value("offset", Vec2{});
        sc.drop = s.value("drop", 0.);
        sc.jitter = s.value("jitter_us", Us{0});
        require(sc.drop >= 0 && sc.drop <= 1 && sc.jitter >= 0 && sc.jitter <= 100000, "optical fault");
        if (s.contains("occlusion")) {
            auto a = s.at("occlusion").get<std::array<int, 3>>();
            require(!fixed && a[0] > 0 && a[1] > a[0] && a[1] < limit * 20 && a[2] >= 1 && a[2] <= 3,
                    "scan gap");
            gap = {Us(a[0]) * 1000, Us(a[1]) * 1000, a[2]};
        }
        if (s.contains("push")) {
            push.onset = 1000 * s.at("onset_ms").get<Us>();
            push.force = s.at("push").get<Vec2>();
            for (auto &f : push.force)
                f /= seconds(Pulse::duration);
            require(push.onset >= 0 && push.onset + Pulse::duration <= limit * period,
                    "pulse outside episode");
        }
        if (s.contains("knots")) {
            knots = s.at("knots").get<decltype(knots)>();
            require(!knots.empty() && knots.front()[0] == 0 && !sc.speed && !sc.yaw, "manual command");
            double last = -1;
            for (auto &k : knots) {
                require(k[0] > last && std::fmod(k[0], 10) == 0 && k[0] < limit * 20, "command clock");
                last = k[0];
            }
        }
        wave = s.value("wave", wave);
        swing = s.value("swing", swing);
        follow = s.value("follow", 0.);
        require(fixed || (!follow && !s.contains("wave") && !s.contains("swing")),
                "free tray needs policy");
        road.kind = s.at("kind");
        if (road.arena()) {
            road.seed = s.at("seed");
            road.spawn = s.at("spawn");
            road.stations = s.at("station_order").get<decltype(road.stations)>();
        } else if (road.kind != "flat") {
            road.speed = s.value("road_speed", sc.speed);
            if (s.contains("road_speed")) {
                road.cycles = s.at("cycles");
                road.halfWidth = 3.;
            }
            road.grade = s.value("grade", 4.);
            road.sharp = s.value("sharp", false);
            road.side = s.value("side", road.side);
            road.start = s.at("start");
            road.length = s.at("length");
            road.amplitude = s.value("mm", 10.) * .001;
            if (sc.yaw) {
                road.halfWidth = std::ceil(7 * sc.speed + 1);
                if (road.mixed() || road.kind == "pit" || road.side != "both")
                    road.dy = .09;
            }
        }
        road.configure(cfg.at("track"));
        if (road.kind != "flat")
            cfg["road"] = road.config();
        auto d = assemble(std::move(cfg), boxes, false);
        // Logged and ROS commands are already in SI units. Only normalized
        // joystick/keyboard axes go through the live dead zone and profile map.
        auto source = s.value("source", "command");
        require(source == "axes" || source == "command", "unknown command source");
        for (auto &k : knots) {
            if (source == "axes") {
                auto cmd = mapDevice({k[1], k[2], true}, d.p);
                k[1] = cmd.forward_mps;
                k[2] = cmd.yaw_radps;
            }
            require(std::abs(k[1]) <= d.p.vNom && std::abs(k[2]) <= d.p.yawNom, "stick limits");
        }
        mu = d.muWheel;
        if (s.contains("friction")) {
            friction = s.at("friction").get<std::vector<double>>();
            require(fixed && (road.kind == "flat" || road.kind == "rough") &&
                        !friction.empty() && friction.front() == mu, "friction curriculum");
            for (auto f : friction)
                require(f >= .02 && f <= 2., "friction range");
        }
        sc.stress = std::abs(sc.speed) > d.p.vNom;
        return d;
    }
    Pair target(double time, MotionCommand ref, double dv) const {
        double f = 0;
        if (time > wave[0] && time < wave[0] + wave[1])
            f = std::pow(std::sin(std::numbers::pi * (time - wave[0]) / wave[1]), 2);
        const double ramp = std::min(1., time / .4);
        const double sp =
            swing[0] != 0. ? ramp * swing[0] * std::sin(2. * std::numbers::pi * swing[2] * time) : 0.;
        const double sr =
            swing[1] != 0.
                ? ramp * swing[1] * std::sin(2. * std::numbers::pi * swing[3] * time + swing[4])
                : 0.;
        return {wave[2] * f + sp + follow * std::atan(dv / 9.81),
                wave[3] * f + sr - follow * std::atan(ref.forward_mps * ref.yaw_radps / 9.81)};
    }
};

// Optional SAC data are separate so the V7.6 row layout and its consumers stay unchanged.
struct SacSample {
    const float *head;
    // Bounds in log space: quiet low/high, driving low/high, two axes each.
    std::array<float, 8> bounds;
    float *extra;
    int width;
    bool split;

    static float moving(const Observation &o) {
        if (o.reference.forward_mps || o.reference.yaw_radps)
            return 1.f;
        double motion = std::max(std::abs(o.forward_mps) / .15, std::abs(o.yaw_radps) / .25);
        double t = std::clamp((motion - .25) / .75, 0., 1.);
        return float(t * t * (3. - 2. * t));
    }

    template <bool tray>
    void draw(const Input<tray> &x, const float *normal, float *scaled, float *record) const {
        // Both log standard deviations are even, including differential/roll.
        Actor<tray> net{head};
        if constexpr (tray)
            if (split)
                net.parkHead = head + Actor<true>::size;
        if (!tray && width == 10) {
            net.options.stopMemory = true;
            std::copy_n(record + 4, 3, net.stop.begin());
        }
        auto a = net.forward(x), b = net.forward(mirror<tray>(x));
        for (int j = 0; j < 2; ++j) {
            float lo = std::lerp(bounds[j], bounds[j + 4], record[0]);
            float hi = std::lerp(bounds[j + 2], bounds[j + 6], record[0]);
            float p = 1.f / (1.f + std::exp(-.5f * (a[j] + b[j])));
            record[j + 2] = std::exp(std::lerp(lo, hi, p));
            int axis = (tray ? 2 : 0) + j;
            scaled[axis] = normal[axis] * record[j + 2];
        }
    }
};

struct Worker {
    Course course;
    Model model;
    Environment env;
    Params p;
    Scenario sc;
    Policy policy{};
    Shaper speed{}, turn{};
    MotionCommand ref{};
    int episode{-1}, age{};
    size_t knot{};
    double desiredX{}, desiredY{}, heading{}, originX{}, originY{};
    Vec2 previousTarget{};
    std::array<bool, 2> airborne{};
    Worker(Course c, const Design &d)
        : course(std::move(c)), model(d, course.fixed ? Fixture::FixedBall : Fixture::Free),
          env(model, false, PhysicsStep::ReuseForward) {
        auto cfg = d.config;
        cfg.erase("challenge");
        p = assemble(cfg, d.envelopes, false).p;
        p.enhanced = p.adaptive = true;
        reset();
    }
    void command() {
        auto &ks = course.knots;
        if (ks.empty()) {
            ref = env.observation().reference;
            return;
        }
        while (knot + 1 < ks.size() && 1000 * ks[knot + 1][0] <= env.observation().now_us)
            ++knot;
        auto k = ks[knot];
        env.setReference({k[1], k[2]});
        ref = {speed.advance(k[1], p.vNom, p.aNom, p.jerk, .01, true),
               turn.advance(k[2], p.yawNom, p.yawAccel, p.yawJerk, .01, true)};
    }
    void reset() {
        ++episode;
        // Only these training fixtures use a uniform surface. Set both
        // sliding coefficients on the private model before resetting mjData.
        if (!course.friction.empty()) {
            course.mu = course.friction[episode % course.friction.size()];
            auto *m = model.m.get();
            require(m->npair == 2 * m->body_geomnum[0], "unexpected ground pairs");
            for (int j = 0; j < m->npair; ++j)
                m->pair_friction[5*j] = m->pair_friction[5*j + 1] = course.mu;
        }
        sc = course.sc;
        sc.seed += std::uint64_t(episode) << 32;
        model.pulse = course.push;
        if (episode) {
            std::mt19937_64 generator(sc.seed);
            std::uniform_real_distribution<double> factor(.85, 1.15);
            sc.tilt *= factor(generator);
            for (double &f : model.pulse.force)
                f *= factor(generator);
        }
        age = 0;
        knot = 0;
        policy = {};
        speed = {};
        turn = {};
        airborne = {};
        previousTarget = {};
        heading = 0;
        const auto &start = lanes.at(course.road.spawn);
        desiredX = originX = start.x;
        desiredY = originY = start.y;
        env.scanFault = course.gap;
        env.reset(p, sc);
        command();
    }
    void save(float *out, const Input<false> &x) const {
        out = std::copy(x.begin(), x.end(), out);
        auto &t = env.last().truth;
        auto &road = course.road;
        // Independent of the action about to be sampled, including the same-tick wheel feed.
        for (double z :
             {t.forward,
              t.yaw,
              age ? t.pitch : sc.tilt,
              t.roll,
              t.normal[0] / 100,
              t.normal[1] / 100,
              ref.forward_mps,
              ref.yaw_radps,
              course.mu,
              course.payload / 4.,
              (age ? t.ball[0] : sc.offset[0]) / .035,
              (age ? t.ball[1] : sc.offset[1]) / .035,
              t.velocity[0],
              t.velocity[1],
              model.pulse.force[0] / 50,
              model.pulse.force[1] / 50,
              model.pulse.enabled() ? seconds(model.pulse.onset - env.observation().now_us) : 0.,
              (age ? t.x - desiredX : 0.),
              (age ? t.y - desiredY : 0.),
              double(age) / course.limit})
            *out++ = float(clip(z, 8));
        for (auto name :
             {"flat", "step", "groove", "pit", "uphill", "downhill", "wave", "rough", "route", "arena"})
            *out++ = road.kind == name;
        for (int j = 0; j < 2; ++j) {
            double a = t.wheelX[j], b = t.wheelY[j], h = road.height(a, b);
            for (double dx : {.05, .20, .55, 1.})
                *out++ = age ? float(clip((road.height(a + dx, b) - h) * 10, 5.)) : 0.f;
        }
    }
    void step(Actor<false> drive, Actor<true> tray, const float *noise, float *out,
              const std::array<float, 2> &sigma, float *stats, double scale, float floor,
              const std::array<float, 4> *splitSigma = nullptr, const SacSample *sac = nullptr) {
        if (age == course.limit || env.end != End::None)
            reset();
        const auto &o = env.observation();
        auto cmd = o.reference;
        // Use the arrived command and estimates before sampling this action.
        // In particular, a reset inside a rollout must precede this decision.
        std::array<float, 4> scaled{};
        bool expectPark = false;
        if (sac) {
            stats[0] = SacSample::moving(o);
            if (course.fixed) {
                auto h = policy.chassis;
                auto x = h.sample(p, course.density, o, ref, {}, drive.options);
                if (drive.options.stopMemory)
                    std::copy(h.stop.begin(), h.stop.end(), stats + 4);
                sac->draw<false>(x, noise, scaled.data(), stats);
            } else {
                // Preview the current latch with the deterministic wheel feed, before drawing noise.
                auto preview = policy;
                auto d = preview.decide(p, course.density, o, ref, drive, {nullptr});
                auto x = preview.tray.sample(p, course.density, o, ref, d.feed);
                sac->draw<true>(x, noise, scaled.data(), stats);
            }
            noise = scaled.data();
        } else if (splitSigma) {
            require(!course.fixed && stats != nullptr && tray.parkHead != nullptr, "split sample mode");
            expectPark = policy.tray.parked;
            int q = policy.tray.quiet;
            if (cmd.forward_mps || cmd.yaw_radps) {
                expectPark = false;
                q = 0;
            } else if (!expectPark) {
                q = std::abs(o.forward_mps) < .02 && std::abs(o.yaw_radps) < .03 &&
                            std::abs(o.pitch_rate) < .04
                        ? q + 1
                        : 0;
                expectPark = q >= 10;
            }
            stats[0] = expectPark ? 1.f : 0.f;
            for (int j = 0; j < 2; ++j) {
                stats[j + 1] = (*splitSigma)[(expectPark ? 2 : 0) + j];
                scaled[j + 2] = stats[j + 1] * noise[j + 2];
            }
            noise = scaled.data();
        } else if (stats && !course.fixed) {
            stats[0] = trayFactor(o, policy.chassis.parked, scale);
            for (int j = 0; j < 2; ++j) {
                stats[j + 1] = std::min(sigma[j], std::max(floor, sigma[j] * stats[0]));
                scaled[j + 2] = stats[j + 1] * noise[j + 2];
            }
            noise = scaled.data();
        } else if (stats) {
            double motion = std::max(std::abs(o.forward_mps) / .15, std::abs(o.yaw_radps) / .25);
            double u = std::clamp((motion - .25) / .75, 0., 1.);
            stats[0] = cmd.forward_mps || cmd.yaw_radps ? 1.f : float(.125 + .875 * u*u*(3 - 2*u));
            for (int j = 0; j < 2; ++j) {
                stats[j + 1] = std::max(.010f, sigma[j] * stats[0]);
                scaled[j] = stats[j + 1] * noise[j];
            }
            noise = scaled.data();
        }
        auto reference = ref;
        auto midCmd = cmd, midRef = reference;
        double dv = (ref.forward_mps - policy.chassis.previous.forward_mps) / .02;
        auto old = policy.chassis.last;
        bool latched = policy.chassis.parked;
        auto dec =
            policy.decide(p, course.density, o, ref, drive, tray,
                          {noise[0], noise[1], noise[2], noise[3]}, course.target(age * .02, ref, dv));
        if (splitSigma)
            require(expectPark == (dec.tray[199] > .5f), "split latch mismatch");
        save(out, dec.chassis);
        auto row = std::copy(dec.tray.begin(), dec.tray.end(), out + 2 * state);
        for (auto &pair : {dec.wheelMean, dec.trayMean})
            for (auto m : pair)
                *row++ = float(m);
        for (int i = 0; i < 4; ++i)
            row[i] = row[i - 4] + noise[i];
        row += 4;
        row = std::copy(dec.feed.begin(), dec.feed.end(), row);
        row = std::copy(dec.goal.begin(), dec.goal.end(), row);
        double slew = std::hypot(dec.feed[0] - old[0], dec.feed[1] - old[1]);
        double traySlew = std::hypot(dec.goal[2] - previousTarget[0], dec.goal[3] - previousTarget[1]);
        previousTarget = {dec.goal[2], dec.goal[3]};
        if (!latched || !policy.chassis.parked) {
            originX = env.last().truth.x;
            originY = env.last().truth.y;
        }
        bool missing = !(o.ball.axis_valid[0] && o.ball.axis_valid[1]);
        auto start = o.now_us;
        double ev = 0, ew = 0, sat = 0, traySat = 0, rollSat = 0, peak = 0, wp = 0, tp = 0, rate = 0;
        double ballSq = 0, outward = 0, ballSpeedSq = 0, ballSpeedPeak = 0;
        double byPeak = 0, byOutward = 0, byDangerSpeed = 0, byPredPeak = 0;
        double rStopPeak = 0, byStopPeak = 0;
        bool push = false, landed = false, front = false, rear = false;
        std::array<bool, 2> hit{}, air{}, contact{};
        Vec2 airMs{};
        double innerMs = 0;
        int ticks = 0, samples = 0;
        double rawEv = 0, rawEw = 0;
        auto &r = course.road;
        for (; ticks < 10 && env.end == End::None; ++ticks) {
            auto u = v75::apply(servo, p, env.observation(), dec.goal, v75::world);
            // Same 1 ms samples as manual.measure, including the command that can
            // arrive halfway through the 20 ms target hold.
            for (int ms = 0; ms < 2 && env.end == End::None; ++ms) {
                const auto raw = env.observation().reference;
                env.step(u, int(p.rate.motor / p.rate.dt));
                ++samples;
                auto &f = env.last();
                auto &t = f.truth;
                ev += std::abs(t.forward - ref.forward_mps);
                ew += std::abs(t.yaw - ref.yaw_radps);
                rawEv += std::abs(t.forward - raw.forward_mps);
                rawEw += std::abs(t.yaw - raw.yaw_radps);
                sat += f.saturated(0) || f.saturated(1);
                traySat += f.saturated(2) || f.saturated(3);
                rollSat += f.saturated(3);
                rate += t.jointRate;
                // Both position and velocity are relative to the moving tray.
                // Accumulate before any reset, including a short terminal hold.
                double radius = std::hypot(t.ball[0], t.ball[1]);
                peak = std::max(peak, radius);
                ballSq += radius * radius;
                double bspd = std::hypot(t.velocity[0], t.velocity[1]);
                ballSpeedSq += bspd * bspd;
                ballSpeedPeak = std::max(ballSpeedPeak, bspd);
                double radial = t.ball[0] * t.velocity[0] + t.ball[1] * t.velocity[1];
                outward += std::max(0., radial) / std::max(radius, .005);
                double ay = std::abs(t.ball[1]);
                double vy = t.velocity[1];
                double yProd = t.ball[1] * vy;
                byPeak = std::max(byPeak, ay);
                byOutward += std::max(0., yProd) / std::max(ay, .005);
                // Penalize high lateral speed when crossing center (<40mm) or moving outward;
                // never penalize rapid recentering from a large lateral offset.
                if (ay < .04 || yProd > 0.)
                    byDangerSpeed += std::abs(vy);
                byPredPeak = std::max(byPredPeak, std::abs(t.ball[1] + .14 * vy));
                // Physics stopping-envelope CBF: 40 ms latency lead + quadratic v*|v|/(2*2.5 m/s^2).
                double vx = t.velocity[0];
                double xStop = t.ball[0] + .04 * vx + .20 * vx * std::abs(vx);
                double yStop = t.ball[1] + .04 * vy + .20 * vy * std::abs(vy);
                rStopPeak = std::max(rStopPeak, std::hypot(xStop, yStop));
                byStopPeak = std::max(byStopPeak, std::abs(yStop));
                auto a = values(f.applied);
                wp = std::max({wp, std::abs(a[0]), std::abs(a[1])});
                tp = std::max({tp, std::abs(a[2]), std::abs(a[3])});
                push |= t.push[0] != 0 || t.push[1] != 0;
                for (int j = 0; j < 2; ++j) {
                    auto x = t.wheelX[j], y = t.wheelY[j];
                    front |= r.arena() ? x >= -23 : x >= r.start;
                    rear |= r.arena() ? x >= -16 : x >= r.end();
                    bool gripStrip = r.arena() && y > 24 && x >= -10;
                    bool zone = gripStrip || ((r.arena() || (x >= r.start && x < r.end())) &&
                                              std::abs(r.height(x, y)) > 1e-5);
                    hit[j] |= zone;
                    contact[j] |= zone && t.normal[j] > 0;
                    if (!t.wheelTouch[j])
                        airMs[j] += 1;
                    if (std::abs(t.yaw) > .05 && j == (t.yaw > 0 ? 0 : 1) && t.normal[j] < 5.)
                        innerMs += 1;
                    landed |= airborne[j] && t.wheelTouch[j];
                    airborne[j] = !t.wheelTouch[j];
                    air[j] |= airborne[j];
                }
            }
            heading += .002 * ref.yaw_radps;
            desiredX += .002 * ref.forward_mps * std::cos(heading);
            desiredY += .002 * ref.forward_mps * std::sin(heading);
            if (ticks % 5 == 4 && env.end == End::None)
                command();
            if (ticks == 4) {
                midCmd = o.reference;
                midRef = ref;
            }
        }
        require(env.end != End::Numeric, "invalid physics");
        ++age;
        auto &t = env.last().truth;
        int end = env.end != End::None ? int(env.end) : int(age == course.limit);
        if (end <= 1) {
            auto next = policy.chassis;
            save(out + state, next.sample(p, course.density, env.observation(), ref, {}, drive.options));
            if (sac && course.fixed && drive.options.stopMemory)
                std::copy(next.stop.begin(), next.stop.end(), stats + 7);
        } else
            std::fill_n(out + state, state, 0.f);
        if (sac) {
            stats[1] = end <= 1 ? SacSample::moving(env.observation()) : 0.f;
            if (course.fixed && drive.options.stopMemory && end > 1)
                std::fill_n(stats + 7, 3, 0.f);
            if (!course.fixed) {
                if (end <= 1) {
                    // Includes timeouts. No reset, no extra physics, no mutation of live histories.
                    auto preview = policy;
                    auto d = preview.decide(p, course.density, env.observation(), ref, drive, {nullptr});
                    auto x = preview.tray.sample(p, course.density, env.observation(), ref, d.feed);
                    std::copy(x.begin(), x.end(), stats + 4);
                } else
                    std::fill_n(stats + 4, dim<true>, 0.f);
            }
        }
        auto a = values(env.last().applied);
        auto &s = env.observation().sensors;
        const std::array<double, fields.size()> metrics = {
            seconds(env.observation().now_us - start),
            double(end),
            double(episode),
            double(age),
            double(ticks),
            cmd.forward_mps,
            cmd.yaw_radps,
            reference.forward_mps,
            reference.yaw_radps,
            t.forward,
            t.yaw,
            ev / samples,
            ew / samples,
            t.x,
            t.y,
            -(t.x - desiredX) * std::sin(heading) + (t.y - desiredY) * std::cos(heading),
            t.pitch,
            t.roll,
            t.lean,
            t.bodyRate,
            t.angle[0],
            t.angle[1],
            rate / samples,
            std::hypot(t.ball[0], t.ball[1]),
            peak,
            dec.chassis[123] * .15,
            double(policy.chassis.parked),
            sat / samples,
            slew,
            a[2],
            a[3],
            wp,
            tp,
            double(push),
            double(hit[0]),
            double(hit[1]),
            double(air[0]),
            double(air[1]),
            t.normal[0],
            t.normal[1],
            std::max(std::abs(t.slip[0]), std::abs(t.slip[1])),
            double(missing),
            double(front),
            double(rear),
            double(landed),
            s.body.gyro[1],
            traySlew,
            originX,
            originY,
            t.x - originX,
            t.y - originY,
            rawEv / samples,
            rawEw / samples,
            midCmd.forward_mps,
            midCmd.yaw_radps,
            midRef.forward_mps,
            midRef.yaw_radps,
            policy.chassis.heading,
            airMs[0],
            airMs[1],
            double(contact[0]),
            double(contact[1]),
            innerMs,
            std::sqrt(ballSq / samples),
            outward / samples,
            s.body.gyro[0],
            traySat / samples,
            rollSat / samples,
            std::sqrt(ballSpeedSq / samples),
            ballSpeedPeak,
            byPeak,
            byOutward / samples,
            byDangerSpeed / samples,
            byPredPeak,
            rStopPeak,
            byStopPeak};
        std::copy(metrics.begin(), metrics.end(), row);
    }
};

template <class F> void parallel(int n, int jobs, F process) {
    std::vector<std::exception_ptr> failures(n);
    std::vector<std::jthread> threads;
    std::atomic<int> next{};
    for (int i = 0; i < std::min(n, jobs); ++i)
        threads.emplace_back([&] {
            for (int j; (j = next++) < n;)
                try {
                    process(j);
                } catch (...) {
                    failures[j] = std::current_exception();
                }
        });
    threads.clear();
    for (auto &e : failures)
        if (e)
            std::rethrow_exception(e);
}

struct Pool {
    std::vector<std::unique_ptr<Worker>> workers;
    bool fixed;
    Pool(const std::string &root, const std::string &data) {
        auto cfg = readJson(fs::path(root) / "traybot.json");
        selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
        auto boxes = readJson(fs::path(root) / "boxes_mm.json");
        const auto plan = Json::parse(data);
        require(plan.is_array() && !plan.empty() && plan.size() <= 48, "pool size");
        workers.resize(plan.size());
        fixed = plan.at(0).at("fixed");
        py::gil_scoped_release unlock;
        parallel(int(plan.size()), 12, [&](int i) {
            Course c;
            auto d = c.physical(cfg, boxes, plan.at(i));
            require(c.fixed == fixed, "mixed fixtures");
            workers[i] = std::make_unique<Worker>(std::move(c), d);
        });
    }
    Array rollout(const Array &c, const Array &t, const Array &noise) {
        return sample(c, t, noise, {}, nullptr);
    }
    py::tuple adaptive(const Array &c, const Array &noise, std::array<float, 2> sigma) {
        return adaptiveSample(c, Array(0), noise, sigma);
    }
    py::tuple adaptiveSample(const Array &c, const Array &t, const Array &noise,
                             std::array<float, 2> sigma, double scale = trayParkScale,
                             float floor = float(trayParkFloor)) {
        require(scale > 0 && scale <= 1 && floor > 0 && floor <= 1, "invalid parking exploration");
        require(fixed == (t.size() == 0) && noise.ndim() == 3 && noise.shape(0) == int(workers.size()) &&
                    noise.shape(1) > 0 && noise.shape(1) <= 1024 && noise.shape(2) == 4,
                "adaptive rollout");
        for (auto s : sigma)
            require(s > 0 && s <= 1.f && (!fixed || s >= .010f), "invalid standard deviation");
        Array stats({int(noise.shape(0)), int(noise.shape(1)), 3});
        auto rows = sample(c, t, noise, sigma, stats.mutable_data(), scale, floor);
        return py::make_tuple(rows, stats);
    }
    py::tuple splitSample(const Array &c, const Array &t, const Array &noise,
                          std::array<float, 2> driveSigma, std::array<float, 2> parkSigma) {
        require(!fixed && t.size() == Actor<true>::splitSize && noise.ndim() == 3 &&
                    noise.shape(0) == int(workers.size()) && noise.shape(1) > 0 &&
                    noise.shape(1) <= 1024 && noise.shape(2) == 4,
                "split tray rollout");
        std::array<float, 4> both{driveSigma[0], driveSigma[1], parkSigma[0], parkSigma[1]};
        for (auto s : both)
            require(s > 0 && s <= 1.f, "invalid split standard deviation");
        Array stats({int(noise.shape(0)), int(noise.shape(1)), 3});
        auto rows = sample(c, t, noise, {}, stats.mutable_data(), 1., float(trayParkFloor), &both);
        return py::make_tuple(rows, stats);
    }
    py::tuple sacSample(const Array &c, const Array &t, const Array &noise, const Array &head,
                        const std::array<float, 8> &bounds) {
        const bool memory = c.size() == Actor<false>::stopSize;
        const bool split = !fixed && t.size() == Actor<true>::splitSize;
        require((c.size() == Actor<false>::size || memory) &&
                    (fixed || split || t.size() == Actor<true>::size),
                "SAC requires a raw chassis and raw or split tray");
        require(head.ndim() == 1 && head.size() == (fixed ? c : t).size(), "log std shape");
        for (py::ssize_t i = 0; i < head.size(); ++i)
            require(std::isfinite(head.data()[i]), "nonfinite log std head");
        for (int i : {0, 1, 4, 5})
            require(bounds[i] >= -12.f && bounds[i] <= bounds[i + 2] && bounds[i + 2] <= 0.f,
                    "log std bounds");
        require(noise.ndim() == 3 && noise.shape(0) == int(workers.size()) && noise.shape(1) > 0 &&
                    noise.shape(1) <= 1024,
                "SAC rollout shape");
        int width = 4 + (fixed ? (memory ? 6 : 0) : dim<true>);
        Array extra({int(workers.size()), int(noise.shape(1)), width});
        SacSample sac{head.data(), bounds, extra.mutable_data(), width, split};
        auto rows = sample(c, t, noise, {}, nullptr, 1., 0.f, nullptr, &sac);
        return py::make_tuple(rows, extra);
    }
    Array sample(const Array &c, const Array &t, const Array &noise, std::array<float, 2> sigma,
                 float *stats, double scale = trayParkScale, float floor = float(trayParkFloor),
                 const std::array<float, 4> *splitSigma = nullptr, const SacSample *sac = nullptr) {
        int n = int(workers.size());
        require(c.ndim() == 1 && t.ndim() == 1 &&
                    (t.size() == (fixed ? 0 : Actor<true>::size) ||
                     (!fixed && t.size() == Actor<true>::splitSize)),
                "raw policy weights only");
        require(noise.ndim() == 3 && noise.shape(0) == n && noise.shape(1) > 0 &&
                    noise.shape(1) <= 1024 && noise.shape(2) == 4,
                "noise shape");
        for (auto ptr : {&c, &t, &noise})
            for (py::ssize_t i = 0; i < ptr->size(); ++i)
                require(std::isfinite(ptr->data()[i]), "nonfinite input");
        auto drive = Actor<false>::pure(c.data(), int(c.size()));
        Actor<true> tray = fixed ? Actor<true>{nullptr} : Actor<true>::pure(t.data(), int(t.size()));
        int count = int(noise.shape(1));
        Array out({n, count, stride});
        auto dst = out.mutable_data();
        auto src = noise.data();
        py::gil_scoped_release unlock;
        parallel(n, 24, [&](int i) {
            for (int k = i * count; k < (i + 1) * count; ++k)
                workers[i]->step(drive, tray, src + 4 * k, dst + stride * k, sigma,
                                 sac     ? sac->extra + k * sac->width
                                 : stats ? stats + 3 * k
                                         : nullptr,
                                 scale, floor, splitSigma, sac);
        });
        return out;
    }
};
// Offline manual-drive comparison. The controllers only receive Observation.
// Commands have already passed the device map and change on the 100 Hz clock.
constexpr auto driveFields = std::to_array<const char *>(
    {"raw_v", "raw_w", "ref_v", "ref_w", "v", "yaw", "x", "y", "pitch", "roll", "lean", "bx", "by",
     "gp", "gr", "wp", "wr", "target_p", "target_r", "goal_p", "goal_r", "rate_p", "rate_r",
     "tau_l", "tau_r", "tau_p", "tau_roll", "sat_l", "sat_r", "sat_p", "sat_roll", "nl", "nr",
     "xl", "yl", "xr", "yr", "hl", "hr", "demand_v", "demand_w", "recovery", "pitch_recovery",
     "roll_recovery"});
using Commands = py::array_t<double, py::array::c_style>;
// Optional, read-only observer. One row per inner tick. f.obs is the actual input
// at f.t, not env.observation() (which already belongs to the next physics tick).
constexpr auto auditFields = std::to_array<const char *>(
    {"t_us",      "est_v",       "est_w",         "gx",          "bank",
     "est_pitch", "imu_age",     "ir_age",        "ir_ok",       "meas_bx",
     "meas_by",   "est_vx",      "est_vy",        "imu_fy",      "tray_fy",
     "enc_l",     "enc_r",       "wheel_l",       "wheel_r",     "world_p",
     "world_r",   "feed_c",      "feed_d",        "parked",      "req_l",
     "req_r",     "req_p",       "req_roll",      "lim_l",       "lim_r",
     "lim_p",     "lim_roll",    "limited",       "guarded",     "degraded",
     "braking",   "steering",    "heading",       "cross_track", "lateral",
     "spin",      "unloading",   "trim_l",        "trim_r",      "drop_l",
     "drop_r",    "load",        "load_response", "wheel_fast",  "fast",
     "recoil",    "roll_impact", "vibration",     "spin_yaw",    "bias",
     "shape_v",   "shape_w",     "profile_v",     "axle_v",      "desired_pitch",
     "wheel_ff",  "qp_status",   "qp_sample",     "qp_blend",    "qp_near_x",
     "qp_near_y", "qp_far_x",    "qp_far_y",      "extra_accel", "load_mismatch",
     "mpc_vy",    "plan_rate_p", "plan_rate_r",   "soft",        "pitch_rate",
     "a_nom",     "lat_limit",   "impact_guard",
     "qp_near_p", "qp_near_r",   "qp_far_p",     "qp_far_r",
     "edge_ball", "edge_p",      "edge_r",       "edge_speed",
     "qp_delta_w", "target_w", "yaw_accel", "qp_delta_r", "corr_r", "solve_us", "qp_iterations",
     "update_us"});
static void recordAudit(double *out, const Frame &f, const Params &p, const Predictive *ctrl,
                        const Policy &policy, Four goal, bool wheelFast, double updateUs) {
    const auto &o = f.obs;
    const auto &s = o.sensors;
    const auto &b = o.ball;
    const auto &q = o.world_from_body;
    const auto &i = f.info;
    const auto &pred = i.prediction;
    double bank = std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
    const bool lateral = ctrl && f.t < ctrl->lateralUntil;
    auto age = [&](Stamp a) { return a.valid ? double(f.t - a.sample_us) : -1.; };
    auto row = std::to_array<double>({double(f.t),
                                      o.forward_mps,
                                      o.yaw_radps,
                                      s.body.gyro[0],
                                      bank,
                                      o.pitch_rad,
                                      age(s.body.time),
                                      age(b.last_measurement),
                                      double(b.axis_valid[0] && b.axis_valid[1]),
                                      b.xy[0],
                                      b.xy[1],
                                      b.velocity[0],
                                      b.velocity[1],
                                      s.body.specific_force[1],
                                      s.tray.specific_force[1],
                                      s.wheels.rate[0],
                                      s.wheels.rate[1],
                                      goal[0],
                                      goal[1],
                                      goal[2],
                                      goal[3],
                                      policy.chassis.last[0],
                                      policy.chassis.last[1],
                                      double(policy.tray.parked),
                                      f.request.left,
                                      f.request.right,
                                      f.request.pitch,
                                      f.request.roll,
                                      f.limited.left,
                                      f.limited.right,
                                      f.limited.pitch,
                                      f.limited.roll,
                                      double(i.limited),
                                      double(i.guarded),
                                      double(i.degraded),
                                      double(i.brakingRecovery),
                                      double(i.steeringRecovery),
                                      ctrl ? ctrl->course.error : 0.,
                                      ctrl ? ctrl->course.crossTrack : 0.,
                                      double(lateral),
                                      double(ctrl && f.t < ctrl->spinUntil),
                                      i.unloading,
                                      i.spinTrim[0],
                                      i.spinTrim[1],
                                      i.descentDrive[0],
                                      i.descentDrive[1],
                                      i.load,
                                      double(i.loadResponse),
                                      double(wheelFast),
                                      double(i.rollRecovery),
                                      double(i.pitchRecovery),
                                      ctrl ? ctrl->rollImpact : 0.,
                                      ctrl ? ctrl->vibration : 0.,
                                      double(ctrl && f.t < ctrl->steeringUntil),
                                      ctrl ? ctrl->yawIntegral : 0.,
                                      ctrl ? ctrl->forward.value : 0.,
                                      ctrl ? ctrl->turn.value : 0.,
                                      ctrl ? ctrl->profile.back() : 0.,
                                      ctrl ? ctrl->axleSpeed : 0.,
                                      i.desiredPitch,
                                      ctrl ? ctrl->wheelFF : 0.,
                                      double(pred.status),
                                      double(pred.sample),
                                      pred.blend,
                                      pred.near[5],
                                      pred.near[6],
                                      pred.far[5],
                                      pred.far[6],
                                      ctrl ? ctrl->extraAccel : 0.,
                                      double(ctrl && ctrl->loadMismatch),
                                      ctrl ? ctrl->compensate(o).ball.velocity[1] : 0.,
                                      ctrl ? ctrl->rate[0] : 0.,
                                      ctrl ? ctrl->rate[1] : 0.,
                                      p.soft,
                                      o.pitch_rate,
                                      p.aNom,
                                      p.lateralAccel,
                                      double(p.impactGuard),
                                      pred.near[3],
                                      pred.near[4],
                                      pred.far[3],
                                      pred.far[4],
                                      double(std::max(std::abs(b.xy[0]), std::abs(b.xy[1])) >
                                             .12 * p.trayScale()),
                                      double(std::abs(s.gimbal.angle[0]) > .95 * p.soft),
                                      double(std::abs(s.gimbal.angle[1]) > .95 * p.soft),
                                      double(std::max(std::abs(s.gimbal.rate[0]),
                                                      std::abs(s.gimbal.rate[1])) > p.jointSpeed),
                                      ctrl ? ctrl->delivered().delta[1] : 0.,
                                      ctrl ? ctrl->targetYaw() : 0.,
                                      ctrl ? ctrl->yawAcceleration() : 0.,
                                      ctrl ? ctrl->delivered().delta[3] : 0.,
                                      ctrl ? ctrl->rollCorrection() : 0.,
                                      pred.solveUs,
                                      double(pred.iterations),
                                      updateUs});
    static_assert(row.size() == auditFields.size());
    std::copy(row.begin(), row.end(), out);
}
py::tuple driveTrace(const std::string &root, const std::string &spec, const Commands &commands,
                     Us duration, bool mpc, const Array &drive, const Array &tray, bool audit,
                     unsigned v22, const Commands &external) {
    auto s = Json::parse(spec);
    require(duration > 0 && duration <= 600000000 && commands.ndim() == 2 && commands.shape(1) == 2 &&
                commands.shape(0) == (duration + 9999) / 10000,
            "command length");
    const bool hasExternal = external.size() > 0;
    if (hasExternal) {
        require(!mpc && s.at("fixed").get<bool>(), "external tray target requires fixed-ball RL");
        require(external.ndim() == 2 && external.shape(1) == 2 &&
                    external.shape(0) == (duration + period - 1) / period,
                "external tray target length");
    }
    require(!s.contains("knots") && s.at("source") == "command" && !s.contains("wave") &&
                !s.contains("follow") && !s.contains("friction") && !s.contains("occlusion") &&
                s.at("speed") == 0.,
            "manual SI commands only");
    // Course::physical validates the training horizon. A recording may be longer
    // and end in the middle of a policy hold, so set the exact duration below.
    s["seconds"] = std::min(128., std::ceil(seconds(duration)));
    auto cfg = readJson(fs::path(root) / "traybot.json");
    selectHardware(cfg, readJson(fs::path(root) / "hardware.json"), "d250");
    Course course;
    auto d = course.physical(cfg, readJson(fs::path(root) / "boxes_mm.json"), s);
    require(drive.ndim() == 1 && tray.ndim() == 1 && drive.size() == (mpc ? 0 : Actor<false>::size) &&
                (mpc || course.fixed ? tray.size() == 0 : tray.size() == Actor<true>::splitSize),
            "expected pure chassis and split tray");
    for (auto ptr : {&drive, &tray})
        for (py::ssize_t i = 0; i < ptr->size(); ++i)
            require(std::isfinite(ptr->data()[i]), "nonfinite weights");
    auto nominal = d.config;
    nominal.erase("challenge");
    auto p = assemble(std::move(nominal), d.envelopes, mpc).p;
    p.enhanced = p.adaptive = true;
    p.recovery = mpc;
    require(!v22 || mpc, "V2.2 trial requires MPC");
    if (mpc)
        setMpcTrial(p, v22);
    auto c = commands.unchecked<2>();
    for (py::ssize_t i = 0; i < c.shape(0); ++i)
        require(std::abs(c(i, 0)) <= p.vNom && std::abs(c(i, 1)) <= p.yawNom, "device limits");
    if (hasExternal) {
        auto ex = external.unchecked<2>();
        for (py::ssize_t i = 0; i < ex.shape(0); ++i)
            require(std::isfinite(ex(i, 0)) && std::isfinite(ex(i, 1)), "nonfinite external target");
    }
    require(duration % p.rate.dt == 0, "incomplete physics tick");
    int n = int(duration / p.rate.dt);
    Commands table({n, int(driveFields.size())});
    Commands detail({audit ? int((duration + p.rate.inner - 1) / p.rate.inner) : 0, int(auditFields.size())});
    double *extra = detail.mutable_data();
    int ticks = 0;
    double *out = table.mutable_data();
    int used = 0;
    End end{};
    {
        py::gil_scoped_release unlock;
        Model model(d, course.fixed ? Fixture::FixedBall : Fixture::Free);
        model.pulse = course.push;
        Environment env(model, false, PhysicsStep::ReuseForward);
        auto sc = course.sc;
        sc.duration = duration;
        if (!course.fixed)
            sc.stage = Stage::Drive;
        auto initial = env.reset(p, sc);
        std::unique_ptr<Predictive> ctrl;
        Actor<false> net{nullptr};
        Actor<true> deck{nullptr};
        if (mpc) {
            ctrl = std::make_unique<Predictive>(p, Stage::Drive, MpcSettings{});
            ctrl->reset(initial.metadata);
        } else {
            net = Actor<false>::pure(drive.data(), int(drive.size()));
            if (!course.fixed)
                deck = Actor<true>::pure(tray.data(), int(tray.size()));
        }
        Policy policy{};
        Shaper speed{}, turn{};
        MotionCommand ref{}, raw{};
        Four goal{};
        v75::Tracking joint{};
        MotorCommand req{}, hold{};
        ControlInfo info{};
        while (env.end == End::None) {
            require(used < n, "run exceeded command horizon");
            const auto &o = env.observation();
            auto tick = p.rate.at(o.now_us);
            if (tick.outer) {
                auto i = o.now_us / 10000;
                raw = {c(i, 0), c(i, 1)};
                env.setReference(raw);
                ref = {speed.advance(raw.forward_mps, p.vNom, p.aNom, p.jerk, .01, true),
                       turn.advance(raw.yaw_radps, p.yawNom, p.yawAccel, p.yawJerk, .01, true)};
            }
            // wheels() sees the timer before tray() can refresh it on this tick.
            const bool wheelFast = audit && ctrl && o.now_us < ctrl->rollUntil;
            double updateUs = 0.;
            if (mpc && tick.actuator) {
                // Time the complete controller call, including the synchronous solve
                // on outer ticks. Never charge simulation or trace copying to it.
                using Clock = std::chrono::steady_clock;
                const bool timed = audit && tick.inner;
                const auto begin = timed ? Clock::now() : Clock::time_point{};
                req = ctrl->update(o, tick);
                if (timed)
                    updateUs = std::chrono::duration<double, std::micro>(Clock::now() - begin).count();
                info = ctrl->info;
            }
            if (!mpc && o.now_us % period == 0) {
                Pair ext{};
                if (hasExternal) {
                    auto ex = external.unchecked<2>();
                    auto k = o.now_us / period;
                    ext = {ex(k, 0), ex(k, 1)};
                }
                goal = policy.decide(p, course.density, o, ref, net, deck, {}, ext).goal;
            }
            if (!mpc || course.fixed) {
                if (o.now_us % 2000 == 0)
                    hold = v75::apply(servo, p, o, goal, v75::world, &joint);
                if (!mpc)
                    req = hold;
                req.pitch = hold.pitch;
                req.roll = hold.roll;
            }
            env.step(req, 1, info);
            const auto &f = env.last();
            if (audit && tick.inner) {
                recordAudit(extra + ticks * auditFields.size(), f, p, ctrl.get(), policy, goal,
                            wheelFast, updateUs);
                ++ticks;
            }
            const auto &t = f.truth;
            const bool nativeTray = mpc && !course.fixed;
            const auto &r = course.road;
            auto row = std::to_array<double>({
                raw.forward_mps,
                raw.yaw_radps,
                ref.forward_mps,
                ref.yaw_radps,
                t.forward,
                t.yaw,
                t.x,
                t.y,
                t.pitch,
                t.roll,
                t.lean,
                t.ball[0],
                t.ball[1],
                t.angle[0],
                t.angle[1],
                t.absolute[0],
                t.absolute[1],
                nativeTray ? info.trayTarget[0] : joint.goal[2],
                nativeTray ? info.trayTarget[1] : joint.goal[3],
                nativeTray ? info.angles[0] : joint.goal[2],
                nativeTray ? info.angles[1] : joint.goal[3],
                f.rates[2],
                f.rates[3],
                f.applied.left,
                f.applied.right,
                f.applied.pitch,
                f.applied.roll,
                double(f.saturated(0)),
                double(f.saturated(1)),
                double(f.saturated(2)),
                double(f.saturated(3)),
                t.normal[0],
                t.normal[1],
                t.wheelX[0],
                t.wheelY[0],
                t.wheelX[1],
                t.wheelY[1],
                r.height(t.wheelX[0], t.wheelY[0]),
                r.height(t.wheelX[1], t.wheelY[1]),
                mpc ? info.demandV : ref.forward_mps,
                mpc ? info.demandYaw : ref.yaw_radps,
                double(info.steeringRecovery || info.brakingRecovery || info.pitchRecovery ||
                       info.rollRecovery),
                double(info.pitchRecovery),
                double(info.rollRecovery),
            });
            static_assert(row.size() == driveFields.size());
            out = std::copy(row.begin(), row.end(), out);
            ++used;
        }
        end = env.end;
    }
    require(end != End::Numeric && used > 0 && used <= n, "invalid manual trace");
    if (audit)
        return py::make_tuple(int(end), table[py::slice(0, used, 1)], detail[py::slice(0, ticks, 1)]);
    return py::make_tuple(int(end), table[py::slice(0, used, 1)]);
}

PYBIND11_MODULE(v76pure_native, m) {
    m.attr("drive_fields") = driveFields;
    m.attr("audit_fields") = auditFields;
    m.def("drive_trace", &driveTrace, py::arg("root"), py::arg("spec"), py::arg("commands"),
          py::arg("duration"), py::arg("mpc"), py::arg("drive"), py::arg("tray"), py::arg("audit") = false,
          py::arg("v22") = 0, py::arg("external") = Commands{});
    m.attr("tray_park_floor") = trayParkFloor;
    m.attr("tray_park_scale") = trayParkScale;
    m.attr("road_size") = Actor<false>::roadSize;
    m.attr("split_tray_size") = Actor<true>::splitSize;
    m.attr("fields") = fields;
    m.attr("state") = state;
    m.attr("reasons") = std::to_array(reasons);
    py::class_<Pool>(m, "Pool")
        .def(py::init<const std::string &, const std::string &>())
        .def("rollout", &Pool::rollout)
        .def("sac_sample", &Pool::sacSample)
        .def("adaptive", &Pool::adaptive)
        .def("adaptive_sample", &Pool::adaptiveSample, py::arg("drive"), py::arg("tray"),
             py::arg("noise"), py::arg("sigma"), py::arg("scale") = trayParkScale,
             py::arg("floor") = trayParkFloor)
        .def("split_sample", &Pool::splitSample, py::arg("drive"), py::arg("tray"),
             py::arg("noise"), py::arg("drive_sigma"), py::arg("park_sigma"));
}
} // namespace traybot::pure
