#include "student.hpp"
#include "trial.hpp"

namespace traybot::rl::student {
namespace {
std::unique_ptr<Policy> load(const Array &weights) {
    require(weights.ndim() == 1 &&
                (weights.size() == Policy::size || weights.size() == Policy::size + Policy::hidden),
            "invalid student weight shape");
    auto net = std::make_unique<Policy>();
    std::copy_n(weights.data(), Policy::size, net->weights.begin());
    net->useHeading = weights.size() > Policy::size;
    if (net->useHeading)
        std::copy_n(weights.data() + Policy::size, Policy::hidden, net->headingWeights.begin());
    for (py::ssize_t i = 0; i < weights.size(); ++i)
        if (!std::isfinite(weights.data()[i]))
            throw std::invalid_argument("invalid student weights");
    return net;
}

// No teacher, residual or privileged state in the execution path.
py::tuple sample(const std::string &root, const std::string &cases, const Array &weights, int jobs,
                 int hz, bool ema, bool trace, bool reuseForward, bool stand) {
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
        env.reset(p, sc);
        auto *row = data + index * length * columns;
        int n = 0, ticks = 0;
        while (env.end == End::None) {
            auto &o = env.observation();
            auto command = driver.update(o);
            if (driver.due(o.now_us)) {
                driver.writeDecision(row + n++ * columns);
            }
            env.step(command, 1);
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
            if (p.rate.dt < p.rate.motor && env.end == End::None)
                env.step(command, int(p.rate.motor / p.rate.dt) - 1);
        }
        std::fill(row + n * columns, row + length * columns, 0.f);
        if (trace)
            std::fill(dst + ticks * traceWidth, dst + 16000 * traceWidth, 0.);
        auto r = score.metrics(env);
        r["decisions"] = n;
        r["ticks"] = ticks;
        return r;
    });
    return py::make_tuple(Json(reports).dump(), batch, log);
}

// Timing fixture only. Replay a fixed 1 kHz input to the plant while the student
// observes and computes shadow actions. Never return a driving score for this path.
using Tape = py::array_t<double, py::array::c_style>;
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

Array headingSeries(const Array &x, int hz) {
    require(x.ndim() == 2 && x.shape(1) == count, "invalid heading input");
    Heading integral(hz);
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
    m.def("student_heading", &headingSeries);
    m.def("student_sample", &sample, py::arg("root"), py::arg("cases"), py::arg("weights"),
          py::arg("jobs"), py::arg("hz"), py::arg("ema") = true, py::arg("trace") = false,
          py::arg("reuse_forward") = true, py::arg("stand") = false);
}
} // namespace traybot::rl
