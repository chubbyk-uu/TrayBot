#include "student.hpp"
#include "e6.hpp"
#include "drive.hpp"
#include "online.hpp"
#include "shadow.hpp"

namespace traybot::rl::student {
namespace {
std::unique_ptr<Policy> load(const Array &weights) {
    // Untagged heading weights are leaky. Tag 1 preserves the original unbounded integral.
    constexpr int leaky = Policy::size + Policy::hidden;
    const bool tagged = weights.size() == leaky + 1;
    const float tag = tagged ? weights.data()[leaky] : 0.f;
    require(weights.ndim() == 1 && (weights.size() == Policy::size || weights.size() == leaky ||
                                    (tagged && (tag == 1.f || tag == 2.f))),
            "invalid student weight shape");
    auto net = std::make_unique<Policy>();
    std::copy_n(weights.data(), Policy::size, net->weights.begin());
    net->useHeading = weights.size() > Policy::size;
    if (tagged)
        net->headingMode = tag == 2.f ? Heading::Mode::Bounded : Heading::Mode::Full;
    if (net->useHeading)
        std::copy_n(weights.data() + Policy::size, Policy::hidden, net->headingWeights.begin());
    for (py::ssize_t i = 0; i < weights.size(); ++i)
        if (!std::isfinite(weights.data()[i]))
            throw std::invalid_argument("invalid student weights");
    return net;
}

// The deployment sampler passes no audit object and constructs no teacher.
py::tuple simulate(const std::string &root, const std::string &cases, const Array &weights, int jobs,
                   int hz, bool ema, bool trace, bool reuseForward, bool stand, Audit *audit) {
    auto specs = Json::parse(cases);
    require(specs.is_array() && !specs.empty() && specs.size() <= 48 && jobs >= 1 && jobs <= 48,
            "invalid student batch");
    require(hz == 200 || hz == 250 || hz == 500, "invalid student frequency");
    require(!trace || specs.size() == 1, "trace requires one student case");
    auto policy = load(weights);
    const int columns = count + int(policy->useHeading) + 4;
    int length = 16 * hz;
    Array batch({int(specs.size()), length, columns});
    auto *data = batch.mutable_data();
    // Optional audit columns: t, request, limited, applied, previous_applied, ball xy, lean, pitch,
    // speed, yaw, rates, body/tray IMU times and angular rates, axle xy and wheel y.
    constexpr int traceWidth = 39;
    py::array_t<double> log({trace ? 16000 : 0, traceWidth});
    auto *dst = log.mutable_data();
    auto reports = parallelTrials(root, specs, jobs, [&](const Trial &trial, int index) {
        auto &d = trial.design;
        auto p = d.controllerParams();
        p.enhanced = p.adaptive = true; // Same attitude and optical estimators as the teacher.
        auto sc = trial.sc;
        require(sc.duration == 16000000 && p.rate.dt > 0 && p.rate.motor % p.rate.dt == 0,
                "invalid student clocks");
        Model model(d, Fixture::Free);
        Environment env(model, false, reuseForward ? PhysicsStep::ReuseForward : PhysicsStep::Full);
        if (stand) {
            require(d.config.at("road").at("kind") == "flat" && sc.yaw == 0,
                    "stand requires flat ground");
            sc.speed = 0;
            sc.stress = false;
        }
        Evaluation score(p, sc);
        if (!stand)
            score.road.emplace().road = Road::load(d.config.at("road"));
        env.sink = &score;
        Driver driver(*policy, p, d.mode == "linear_density", ema, hz);
        const auto &metadata = env.reset(p, sc).metadata;
        std::unique_ptr<Shadow> shadow;
        if (audit && audit->enabled) {
            require(p.rate.motor == 1000 && p.rate.inner == 2000, "unexpected teacher clocks");
            Params expert = p;
            expert.recovery = true;
            shadow = std::make_unique<Shadow>(expert, sc, metadata);
        }
        const auto handover = audit && !audit->handovers.empty() ? audit->handovers[index] : Handover{};
        MotorCommand heldLabel{};
        auto *row = data + index * length * columns;
        int n = 0, ticks = 0;
        while (env.end == End::None) {
            auto &o = env.observation();
            auto command = driver.update(o);
            bool decision = driver.due(o.now_us);
            if (decision)
                driver.writeDecision(row + n++ * columns);
            if (shadow) {
                shadow->update(o);
                if (audit->replay) {
                    const auto *u = audit->replay + (index * 16000 + ticks) * 4;
                    command = {u[0], u[1], u[2], u[3]};
                } else if (ticks >= handover.start) {
                    command = handover.hz == 500 || decision ? handover.mix(command, shadow->request)
                                                             : heldLabel;
                }
            }
            env.step(command, 1);
            if (audit) {
                audit->record(index, env.last());
                if (handover.hz == 200 && ticks >= handover.start && decision)
                    heldLabel = env.last().limited;
                if (decision && shadow)
                    Shadow::label({audit->y + (index * length + n - 1) * audit->width}, env.last(),
                                  shadow.get());
            }
            if (trace) {
                const auto &f = env.last();
                auto *at = dst + ticks * traceWidth;
                *at++ = double(f.t);
                for (auto u : {f.request, f.limited, f.applied, f.obs.previous_applied})
                    for (double x : values(u))
                        *at++ = x;
                auto &v = f.truth;
                for (double y : {v.ball[0], v.ball[1], v.lean, v.pitch, v.forward, v.yaw})
                    *at++ = y;
                for (double rate : f.rates)
                    *at++ = rate;
                for (auto *imu : {&f.obs.sensors.body, &f.obs.sensors.tray}) {
                    *at++ = double(imu->time.sample_us);
                    for (double rate : imu->gyro)
                        *at++ = rate;
                }
                for (double position : {v.x, v.y, v.wheelY[0], v.wheelY[1]})
                    *at++ = position;
            }
            ++ticks;
            if (p.rate.dt < p.rate.motor && env.end == End::None) {
                env.step(command, int(p.rate.motor / p.rate.dt) - 1);
                if (audit)
                    audit->record(index, env.last());
            }
        }
        std::fill(row + n * columns, row + length * columns, 0.f);
        if (trace)
            std::fill(dst + ticks * traceWidth, dst + 16000 * traceWidth, 0.);
        auto r = score.metrics(env);
        r["decisions"] = n;
        r["ticks"] = ticks;
        if (handover.hz) {
            require(ticks > handover.start, "student stopped before planned handover");
            r["handover_ms"] = handover.start;
            r["teacher_hz"] = handover.hz;
            r["teacher_mask"] = handover.mask;
            r["pass"] = false;
        }
        if (audit && audit->replay) {
            r["teacher_replay"] = true;
            r["pass"] = false;
        }
        return r;
    });
    return py::make_tuple(Json(reports).dump(), batch, log);
}

py::tuple sample(const std::string &root, const std::string &cases, const Array &weights, int jobs,
                 int hz, bool ema, bool trace, bool reuseForward, bool stand) {
    return simulate(root, cases, weights, jobs, hz, ema, trace, reuseForward, stand, nullptr);
}

py::tuple audited(const std::string &root, const std::string &cases, const Array &weights, int jobs,
                  bool enabled, bool record, bool stand, const Tape &replay,
                  const std::vector<std::pair<int, int>> &switches, const std::vector<int> &masks) {
    auto specs = Json::parse(cases);
    require(specs.is_array() && !specs.empty() && specs.size() <= 48, "invalid audit batch");
    require(switches.empty() || (enabled && record && !replay.size() && switches.size() == specs.size()),
            "invalid handover batch");
    require(masks.empty() || masks.size() == switches.size(), "invalid handover masks");
    int steps = 16000;
    for (auto &s : specs)
        if (s.value("half", false))
            steps = 32000;
    Audit audit(int(specs.size()), enabled, replay, record ? steps : 0);
    for (auto [start, frequency] : switches) {
        require(start >= 0 && start < 16000 && start % 5 == 0 && (frequency == 200 || frequency == 500),
                "invalid handover time or frequency");
        int mask = masks.empty() ? 15 : masks[audit.handovers.size()];
        require(mask > 0 && mask <= 15 && (mask == 15 || frequency == 200), "invalid partial handover");
        audit.handovers.push_back({start, frequency, mask});
    }
    auto result = simulate(root, cases, weights, jobs, 200, true, false, true, stand, &audit);
    return py::make_tuple(result[0], result[1], audit.decisions, audit.labels.dump(), audit.trajectory,
                          audit.physics.dump());
}

// Timing fixture only. Replay a fixed 1 kHz input to the plant while the student
// observes and computes shadow actions. Never return a driving score for this path.
py::tuple profile(const std::string &root, const std::string &cases, const Array &weights,
                  const Tape &requests, int jobs, int hz, bool latency) {
    auto specs = Json::parse(cases);
    int n = int(specs.size());
    require(specs.is_array() && n > 0 && n <= 48 && jobs >= 1 && jobs <= 48, "invalid timing batch");
    require(hz == 200 || hz == 250 || hz == 500, "invalid timing frequency");
    require(requests.ndim() == 3 && requests.shape(0) == n && requests.shape(1) == 16000 &&
                requests.shape(2) == 4,
            "expected 16000 motor requests per case");
    require(!latency || (n == 1 && jobs == 1), "latency requires one thread and one case");
    auto policy = load(weights);
    const int columns = count + int(policy->useHeading) + 4;
    const int length = 16 * hz;
    Array batch({n, length, columns});
    auto *data = batch.mutable_data();
    Tape timings({latency ? 16000 : 0, 2});
    auto *times = timings.mutable_data();
    auto *tape = requests.data();
    auto reports = parallelTrials(root, specs, jobs, [&](const Trial &trial, int index) {
        const auto &d = trial.design;
        auto p = d.controllerParams();
        p.enhanced = p.adaptive = true; // Same attitude and optical estimators as the teacher.
        require(p.rate.dt == 1000 && trial.sc.duration == 16000000, "timing requires 16 s at 1 ms");
        Model model(d, Fixture::Free);
        Environment env(model, false, PhysicsStep::ReuseForward);
        Evaluation score(p, trial.sc);
        score.road.emplace().road = Road::load(d.config.at("road"));
        env.sink = &score;
        Driver driver(*policy, p, d.mode == "linear_density", true, hz);
        env.reset(p, trial.sc);
        auto *dest = data + index * length * columns;
        auto *src = tape + index * 16000 * 4;
        for (int i = 0; i < 16000; ++i, src += 4) {
            if (env.end != End::None)
                throw std::runtime_error("timing replay terminated early");
            const auto &o = env.observation();
            auto start = latency ? Clock::now() : Clock::time_point{};
            driver.update(o);
            if (latency) {
                times[i * 2] = micros(start, Clock::now());
                times[i * 2 + 1] = 0.;
            }
            if (driver.due(o.now_us)) {
                if (latency) {
                    start = Clock::now();
                    auto action = policy->action(driver.input, driver.heading);
                    times[i * 2 + 1] = micros(start, Clock::now());
                    if (action != driver.action)
                        throw std::runtime_error("inconsistent inference");
                }
                dest = driver.writeDecision(dest);
            }
            env.step({src[0], src[1], src[2], src[3]}, 1);
        }
        require(env.end == End::Time, "invalid timing replay");
        auto metrics = score.metrics(env);
        return Json::array({metrics.at("ball_rms_mm"), metrics.at("speed_mae"), metrics.at("yaw_mae"),
                            metrics.at("stop_mae"), metrics.at("max_tilt_deg")});
    });
    return py::make_tuple(Json(reports).dump(), batch, timings);
}

// Repeat the original slalom command without resetting the plant, sensor queues or student.
// Only the command clock wraps. These diagnostics do not enter the 16 s acceptance scores.
std::string turns(const std::string &root, const std::string &cases, const Array &weights, bool plane) {
    const auto specs = Json::parse(cases);
    require(specs.is_array() && !specs.empty() && specs.size() <= 4, "invalid turn batch");
    auto net = load(weights);
    require(net->useHeading, "turn diagnostic requires a heading model");
    auto reports = parallelTrials(root, specs, 4, [&](const Trial &trial, int) {
        auto sc = trial.sc;
        require(sc.maneuver == Maneuver::Slalom && trial.design.config.at("road").at("kind") == "flat",
                "expected flat slalom");
        auto d = trial.design;
        const auto road = Road::load(d.config.at("road"));
        if (plane)
            d.config.erase("road"); // Use the standard unbounded MuJoCo plane for the long drive.
        auto p = d.controllerParams();
        p.enhanced = p.adaptive = true;
        const Us cycle = sc.duration;
        sc.duration *= 6;
        Model model(d, Fixture::Free);
        Environment env(model, false, PhysicsStep::ReuseForward);
        Driver driver(*net, p, d.mode == "linear_density", true, 200);
        env.reset(p, sc);
        MotorCommand held{};
        double previousForward = 0, previousYaw = 0;
        Json rows = Json::array();
        Us exit = -1, firstClip = -1;
        std::vector<std::array<double, 9>> history;
        for (Us start = 0; start < sc.duration && env.end == End::None; start += cycle) {
            Moments ball, heading, speed, yaw, stop;
            int clipped = 0;
            for (Us t = 0; t < cycle && env.end == End::None; t += p.rate.dt) {
                const auto due = p.rate.at(start + t);
                if (due.outer)
                    env.setReference(trajectory(p, sc, t));
                if (due.actuator) {
                    held = driver.update(env.observation());
                    if (driver.due(start + t)) {
                        heading.add(driver.heading * Heading::scale);
                        if (std::abs(driver.heading) >= 4) {
                            ++clipped;
                            if (firstClip < 0)
                                firstClip = start + t;
                        }
                    }
                }
                if (t >= 4500000 && t < 5800000)
                    speed.add(std::abs(previousForward - sc.speed));
                if (t >= 7000000 && t < 8500000)
                    yaw.add(std::abs(previousYaw - sc.yaw));
                if (t >= cycle - 1000000)
                    stop.add(std::abs(previousForward));
                env.step(held, 1);
                const auto &v = env.last().truth;
                ball.add(eigen(v.ball).norm());
                if (!plane && exit < 0)
                    for (int i = 0; i < 2; ++i)
                        if (std::abs(v.wheelY[i]) > road.halfY() || v.wheelX[i] < -2. ||
                            v.wheelX[i] > road.lastX())
                            exit = start + t + p.rate.dt;
                if (due.actuator)
                    history.push_back({seconds(start + t + p.rate.dt), v.wheelX[0], v.wheelX[1],
                                       v.wheelY[0], v.wheelY[1], v.lean, v.ball[0], v.ball[1],
                                       driver.heading * Heading::scale});
                previousForward = v.forward;
                previousYaw = v.yaw;
            }
            require(env.end != End::Numeric, "invalid slalom physics");
            rows.push_back(
                Json{{"cycle", start / cycle + 1},
                     {"end", reason(env.end)},
                     {"duration_s", seconds(ball.n * p.rate.dt)},
                     {"exit_s", exit < 0 ? Json("NA") : Json(seconds(exit))},
                     {"first_clip_s", firstClip < 0 ? Json("NA") : Json(seconds(firstClip))},
                     {"max_angle_rad", heading.maximum},
                     {"last_angle_rad", driver.heading * Heading::scale},
                     {"clipped", clipped},
                     {"ball_rms_mm", 1000 * ball.rms()},
                     {"ball_peak_mm", 1000 * ball.maximum},
                     {"speed_mae", speed.n * p.rate.dt == 1300000 ? Json(speed.mean()) : Json("NA")},
                     {"yaw_mae", yaw.n * p.rate.dt == 1500000 ? Json(yaw.mean()) : Json("NA")},
                     {"stop_mae", stop.n * p.rate.dt == 1000000 ? Json(stop.mean()) : Json("NA")}});
        }
        if (env.end == End::Time)
            history.clear();
        else if (!history.empty()) {
            // Keep the approach to a finite edge as well as the later physical termination.
            const auto last = history.back()[0];
            std::erase_if(history, [&](const auto &x) {
                return x[0] < last - 1. && (exit < 0 || x[0] < seconds(exit) - .5);
            });
        }
        return Json{{"rows", rows}, {"tail", history}};
    });
    return Json(reports).dump();
}

Array headingSeries(const Array &x, int hz, bool full, bool bounded) {
    require(x.ndim() == 2 && x.shape(1) == count, "invalid heading input");
    Heading integral(hz, bounded ? Heading::Mode::Bounded
                         : full  ? Heading::Mode::Full
                                 : Heading::Mode::Leaky);
    Array result(x.shape(0));
    for (py::ssize_t i = 0; i < x.shape(0); ++i)
        result.mutable_data()[i] = integral.step(x.data()[i * count + Heading::index]);
    return result;
}

Array infer(const Array &weights, const Array &inputs) {
    auto net = load(weights);
    const int width = count + int(net->useHeading);
    require(inputs.ndim() == 2 && inputs.shape(1) == width, "invalid student inputs");
    int rows = int(inputs.shape(0));
    Array output({rows, 4});
    Input x;
    for (int i = 0; i < rows; ++i) {
        const auto *src = inputs.data() + i * width;
        std::copy_n(src, count, x.begin());
        auto action = net->action(x, net->useHeading ? src[count] : 0.f);
        std::copy(action.begin(), action.end(), output.mutable_data() + i * 4);
    }
    return output;
}
} // namespace
} // namespace traybot::rl::student

namespace traybot::rl {
void bindStudent(py::module_ &m) {
    using namespace student;
    Input positions{};
    for (int j = 0; j < count; ++j)
        positions[j] = float(j + 1);
    m.attr("student_reflection") = student::reflect(positions);
    m.attr("student_sizes") =
        py::make_tuple(count, channels, frames, stride, Policy::hidden, Policy::size);
    m.def("student_timing_replay", &profile);
    m.def("student_infer", &infer);
    m.def("e6", [](const std::string &root, const std::string &cases, const std::string &arm,
                   const Array &weights, int jobs, int repeats, bool bench) {
        auto policy = arm == "student" || arm == "student-quiet" ? load(weights) : nullptr;
        return e6::run(root, cases, arm, policy.get(), weights, jobs, repeats, bench);
    });
    m.def("drive_replay", [](const std::string &root, const std::string &arm, const Array &weights,
                             const py::array_t<double, py::array::c_style> &stick, bool arena, bool half) {
        auto policy = arm == "student" || arm == "student-quiet" ? load(weights) : nullptr;
        return drive::replay(root, arm, policy.get(), weights, stick, arena, half);
    });
    m.def("manual", [](const std::string &root, const std::string &arm, const Array &weights,
                       const py::array_t<double, py::array::c_style> &stick, bool arena, bool half,
                       const std::string &options) {
        auto policy = arm == "student" || arm == "student-quiet" ? load(weights) : nullptr;
        auto spec = Json::parse(options);
        require(spec.is_object(), "expected manual options");
        return drive::replay(root, arm, policy.get(), weights, stick, arena, half, spec);
    });
    m.def("student_turns", &turns);
    // Diagnostic only. No action likelihood is defined for these interventions.
    m.def("reward_probe", [](const std::string &root, const std::string &cases, const Array &weights,
                             int n, bool expert, double bias) {
        require(n > 0 && n <= 48 && std::isfinite(bias), "bad probe");
        Array zeros({n, online::length, 4});
        std::fill_n(zeros.mutable_data(), zeros.size(), 0.f);
        return online::rollout(root, cases, *load(weights), zeros, std::vector<int>(n, online::length),
                               24, false, false, expert, bias);
    });
    m.def("student_online",
          [](const std::string &root, const std::string &cases, const Array &weights, const Array &noise,
             const std::vector<int> &ends, int jobs, bool record, bool stand) {
              return online::rollout(root, cases, *load(weights), noise, ends, jobs, record, stand);
          });
    m.def("student_heading", &headingSeries, py::arg("x"), py::arg("hz"), py::arg("full") = false,
          py::arg("bounded") = false);
    m.def("student_shadow", &audited, py::arg("root"), py::arg("cases"), py::arg("weights"),
          py::arg("jobs"), py::arg("enabled"), py::arg("record"), py::arg("stand"), py::arg("replay"),
          py::arg("switches"), py::arg("masks") = std::vector<int>{});
    m.def("student_sample", &sample, py::arg("root"), py::arg("cases"), py::arg("weights"),
          py::arg("jobs"), py::arg("hz"), py::arg("ema") = true, py::arg("trace") = false,
          py::arg("reuse_forward") = true, py::arg("stand") = false);
}
} // namespace traybot::rl
