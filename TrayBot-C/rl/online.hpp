#pragma once
#include "shadow.hpp"
#include "student.hpp"
#include "trial.hpp"

namespace traybot::rl::student::online {
constexpr int obs = count + 1, priv = 40, costs = 13, width = obs + priv + 8 + costs;
constexpr int traceWidth = 27, length = 3200;
constexpr std::array<std::string_view, 9> terrains{"flat",     "step", "groove", "pit",  "uphill",
                                                   "downhill", "wave", "rough",  "route"};

// Only the value head receives these features. No future impulse or scheduled command.
struct Path {
    double x{}, y{}, yaw{};
    double lateral(const Truth &v) const {
        return (v.y - y) * std::cos(yaw) - (v.x - x) * std::sin(yaw);
    }
    void advance(MotionCommand cmd, double dt) {
        const double a = yaw + .5 * dt * cmd.yaw_radps;
        x += std::cos(a) * cmd.forward_mps * dt;
        y += std::sin(a) * cmd.forward_mps * dt;
        yaw += cmd.yaw_radps * dt;
    }
};

inline void critic(float *dst, const Truth &v, const Road &r, const Design &d, double load,
                   double elapsed, double peak, const Path &path) {
    const double x = v.x, y = v.y, h = r.height(x, y), ahead = x + d.p.r;
    const double side = r.side == "left" ? 1. : r.side == "right" ? -1. : 0.;
    const double slope = r.kind == "uphill" ? 1. : r.kind == "downhill" ? -1. : 0.;
    const std::array<double, 24> base{v.ball[0] / .05,
                                      v.ball[1] / .05,
                                      v.velocity[0] / .4,
                                      v.velocity[1] / .4,
                                      v.normal[0] / 100,
                                      v.normal[1] / 100,
                                      double(v.wheelTouch[0]),
                                      double(v.wheelTouch[1]),
                                      (r.start - x) / 3,
                                      (r.end() - x) / 3,
                                      r.amplitude / .05,
                                      r.grade * slope / 20,
                                      side,
                                      r.kind == "step"                        ? 1.
                                      : r.kind == "groove" || r.kind == "pit" ? -1.
                                                                              : 0.,
                                      double(r.sharp),
                                      d.muWheel,
                                      d.muBall,
                                      load,
                                      v.roll / .15,
                                      v.lean / .3,
                                      v.forward / 3,
                                      v.yaw / 2,
                                      elapsed,
                                      peak / .1};
    int n = 0;
    for (auto value : base)
        dst[n++] = float(std::clamp(value, -5., 5.));
    for (auto kind : terrains)
        dst[n++] = r.kind == kind;
    for (double value :
         {v.push[0] / 100, v.push[1] / 100, (r.height(ahead, y + r.track * .5) - h) / .05,
          (r.height(ahead, y - r.track * .5) - h) / .05,
          (r.height(x + .02, y) - r.height(x - .02, y)) / .04, path.lateral(v) / .1, h / .2})
        dst[n++] = float(std::clamp(value, -5., 5.));
    static_assert(priv == 24 + terrains.size() + 7);
}

struct Monitor final : Sink {
    const Params &p;
    double retention;
    Path path;
    MotorCommand base{};
    float *cost{}, *trace{};
    explicit Monitor(const Params &p, double retention, float *trace)
        : p(p), retention(retention), trace(trace) {}
    void write(const Frame &f) noexcept override {
        const double dt = seconds(f.dt);
        const auto &v = f.truth;
        auto ref = f.obs.reference;
        path.advance(ref, dt);
        auto sq = [](double x) { return x * x; };
        const double err = std::abs(v.forward - ref.forward_mps), ball = eigen(v.ball).norm();
        const double cross = std::abs(path.lateral(v));
        cost[0] += float(dt);
        cost[1] += float(dt * err);
        cost[2] += float(dt * std::max(0., err - .07));
        cost[3] += float(dt * std::abs(v.yaw - ref.yaw_radps));
        cost[4] += float(dt * sq(ball));
        cost[5] += float(dt * sq(std::max(0., ball - .05)));
        cost[6] += float(dt * eigen(v.velocity).squaredNorm());
        cost[7] += float(dt * sq(v.lean));
        cost[8] += float(dt * std::max(0., cross - .05));
        const auto drive = values(f.applied);
        for (int k = 0; k < 4; ++k)
            cost[9] += float(dt * std::abs(drive[k] * f.rates[k]));
        if (!p.rate.at(f.t).actuator)
            return;
        const auto previous = values(f.obs.previous_applied);
        for (int k = 0; k < 4; ++k)
            cost[10] += float(seconds(p.rate.motor) * sq((drive[k] - previous[k]) / (k < 2 ? 8. : 4.)));
        if (f.t >= 15000000)
            cost[11] += float(seconds(p.rate.motor) * std::abs(v.forward));
        if (!trace)
            return;
        const auto clipped = applyLimits(p, base, f.rates);
        const auto clean = driveTorque(p, clipped, f.obs.previous_applied, f.rates, retention);
        for (auto a :
             {values(base), values(f.request), values(f.limited), values(clean), drive, f.rates})
            trace = std::copy(a.begin(), a.end(), trace);
        *trace++ = float(ball);
        *trace++ = float(std::hypot(f.obs.sensors.body.gyro[0], f.obs.sensors.body.gyro[1],
                                    f.obs.sensors.body.gyro[2]));
        *trace++ = float(std::hypot(f.obs.sensors.tray.gyro[0], f.obs.sensors.tray.gyro[1],
                                    f.obs.sensors.tray.gyro[2]));
    }
};

inline py::tuple rollout(const std::string &root, const std::string &cases, const Policy &net,
                         const Array &noise, const std::vector<int> &ends, int jobs, bool record,
                         bool stand, bool expert = false, double bias = 0.) {
    auto specs = Json::parse(cases);
    const int n = int(specs.size());
    require(net.useHeading && net.headingMode == Heading::Mode::Bounded, "expected bounded F1");
    require(specs.is_array() && n > 0 && n <= 48 && jobs >= 1 && jobs <= 48 && int(ends.size()) == n,
            "invalid training batch");
    require(noise.ndim() == 3 && noise.shape(0) == n && noise.shape(1) == length && noise.shape(2) == 4,
            "noise shape");
    for (int end : ends)
        require(end > 0 && end <= length, "invalid cutoff");
    Array batch({n, length + 1, width}), trace({record ? n : 0, length * 5, traceWidth});
    auto data = batch.mutable_data(), dst = trace.mutable_data();
    const auto eps = noise.data();
    std::fill_n(data, batch.size(), 0.f);
    std::fill_n(dst, trace.size(), 0.f);
    auto reports = parallelTrials(root, specs, jobs, [&](const Trial &trial, int i) {
        const auto &d = trial.design;
        auto sc = trial.sc;
        auto p = d.controllerParams();
        p.enhanced = p.adaptive = true;
        require(p.rate.motor == 1000 && p.rate.motor % p.rate.dt == 0 && sc.duration == 16000000,
                "invalid clocks");
        if (stand) {
            require(d.config.at("road").at("kind") == "flat" && sc.yaw == 0, "stand needs flat ground");
            sc.speed = 0;
            sc.stress = false;
        }
        const auto road = Road::load(d.config.at("road"));
        const double load =
            d.config.contains("challenge") ? d.config.at("challenge").value("payload_kg", 0.) : 0.;
        Model model(d, Fixture::Free);
        Environment env(model, false, PhysicsStep::ReuseForward);
        Evaluation score(p, sc);
        if (!stand)
            score.road.emplace().road = road;
        Monitor log(p, model.gimbalRetention, record ? dst + i * length * 5 * traceWidth : nullptr);
        score.log = &log;
        env.sink = &score;
        Driver driver(net, p, d.mode == "linear_density", true, 200);
        const auto &metadata = env.reset(p, sc).metadata;
        std::unique_ptr<Shadow> teacher;
        if (expert) {
            Params q = p;
            q.recovery = true;
            teacher = std::make_unique<Shadow>(q, sc, metadata);
        }
        int j = 0;
        while (env.end == End::None) {
            auto &o = env.observation();
            require(j <= ends[i] && o.now_us == j * 5000, "decision time mismatch");
            log.base = driver.update(o);
            auto *row = data + (i * (length + 1) + j) * width;
            std::copy(driver.input.begin(), driver.input.end(), row);
            row[count] = driver.heading;
            const auto peak = score.rad.maximum;
            critic(row + obs, env.last().truth, road, d, load, seconds(o.now_us) / 16., peak, log.path);
            if (j == ends[i])
                break; // Causal next state for a cutoff, without applying an action.
            auto *action = row + obs + priv;
            auto raw = driver.mean;
            for (int k = 0; k < 4; ++k) {
                action[k] = raw[k];
                raw[k] += eps[(i * length + j) * 4 + k];
                require(std::isfinite(raw[k]), "non-finite exploration");
                action[k + 4] = raw[k];
            }
            const auto u = Policy::squash(raw);
            MotorCommand cmd{u[0] * p.wheel.limit + bias, u[1] * p.wheel.limit + bias,
                             u[2] * p.gimbal.limit, u[3] * p.gimbal.limit};
            log.cost = action + 8;
            for (int t = 0; t < 5 && env.end == End::None; ++t) {
                if (t)
                    driver.update(env.observation());
                if (teacher) {
                    teacher->update(env.observation());
                    if (!t)
                        cmd = teacher->request;
                }
                env.step(cmd, int(p.rate.motor / p.rate.dt));
                if (teacher && !t)
                    cmd = env.last().limited;
            }
            log.cost[12] = float(score.rad.maximum - peak);
            ++j;
        }
        auto result = score.metrics(env);
        result["decisions"] = j;
        result["cut"] = env.end == End::None;
        if (env.end == End::None)
            result["pass"] = nullptr;
        return result;
    });
    return py::make_tuple(Json(reports).dump(), batch, trace);
}
} // namespace traybot::rl::student::online
