#pragma once
#include "actor.hpp"
#include "tb/core.hpp"

namespace traybot::rl::student {
// Every motor tick is observable. Sample a fixed 20 ms window at either decision rate.
constexpr int channels = 44, frames = 6, stride = 4, span = (frames - 1) * stride;
constexpr int design = channels * frames, fresh = design + 4, memory = fresh + 2, count = memory + 14;
using Input = std::array<float, count>;
using Sample = std::array<float, channels>;

inline Input reflect(Input x) {
    for (int i = 0; i < design; i += channels) {
        for (int j : odd)
            x[i + j] *= -1;
        for (int j : {42, 43})
            x[i + j] *= -1;
        for (int j : {7, 26})
            std::swap(x[i + j], x[i + j + 1]);
    }
    for (int i : {memory, memory + 7}) {
        x[i + 2] *= -1;
        std::swap(x[i + 3], x[i + 4]);
        x[i + 6] *= -1;
    }
    return x;
}

struct History {
    std::array<Sample, span + 1> ring{};
    std::array<std::array<double, 7>, 2> ema{};
    std::array<Stamp, 2> seen{};
    std::array<bool, 2> changed{};
    int head{};
    Us previous = -1;

    void reset() { *this = {}; }
    void push(const Observation &o, bool useMemory) {
        const auto &s = o.sensors;
        const auto &b = o.ball;
        const Us t = o.now_us;
        if ((previous < 0 ? t != 0 : t - previous != 1000) || b.predicted_to_us != t)
            throw std::invalid_argument("invalid student motor clock");
        Features base{};
        observe(base, o);
        auto &v = ring[head];
        std::copy_n(base.end() - width, width, v.begin());
        auto roll = [](const Quat &q) {
            return float(clip(
                std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) / .15,
                4));
        };
        v[32] = roll(o.world_from_body);
        const auto &q = o.world_from_tray;
        v[41] = float(clip(std::asin(clip(2 * (q[0] * q[2] - q[3] * q[1]), 1)) / .15, 4));
        v[42] = roll(q);
        v[43] = float(clip(s.body.gyro[2] / 3, 4));
        int j = 37;
        for (auto stamp : {s.body.time, s.tray.time, s.wheels.time, s.gimbal.time}) {
            if (!stamp.usable(t))
                throw std::invalid_argument("unavailable IMU or encoder");
            v[j++] = float(std::min(4., (t - stamp.sample_us) / 1000.));
        }
        if (useMemory) {
            for (int i = 0; i < 2; ++i) {
                const double gain =
                    previous < 0 ? 1. : -std::expm1(-seconds(t - previous) / (i ? .300 : .050));
                int k = 0;
                for (int index : {0, 5, 6, 26, 27}) {
                    auto &m = ema[i][k++];
                    m += gain * (v[index] - m);
                }
            }
        }
        for (int k = 0; k < 2; ++k) {
            auto stamp = b.axis_measurement[k];
            if (stamp.valid && !stamp.usable(t))
                throw std::invalid_argument("unavailable optical correction");
            bool valid = stamp.valid && b.axis_valid[k] && t - stamp.sample_us <= 50000;
            v[k ? 36 : 23] = stamp.valid ? float(std::min(4., (t - stamp.sample_us) / 20000.)) : 4.f;
            v[24 + k] = float(valid);
            if (!valid || (seen[k].valid && stamp.sample_us <= seen[k].sample_us))
                continue;
            if (useMemory) {
                const double z = clip(b.corrected_xy[k] / .05, 4.);
                if (!std::isfinite(z))
                    throw std::invalid_argument("invalid optical correction");
                for (int i = 0; i < 2; ++i) {
                    auto &m = ema[i][5 + k];
                    double dt = seconds(stamp.sample_us - seen[k].sample_us);
                    m += (seen[k].valid ? -std::expm1(-dt / (i ? .300 : .050)) : 1.) * (z - m);
                }
            }
            seen[k] = stamp;
            changed[k] = true;
        }
        for (float value : v)
            if (!std::isfinite(value))
                throw std::invalid_argument("invalid student observation");
        if (previous < 0)
            ring.fill(v);
        previous = t;
        head = (head + 1) % int(ring.size());
    }
    Input read(const Params &nominal, bool linearDensity) {
        Input x{};
        for (int i = 0; i < frames; ++i) {
            auto &v = ring[(head + i * stride) % ring.size()];
            std::copy(v.begin(), v.end(), x.begin() + i * channels);
        }
        x[design] = float((nominal.H - .83) / .2);
        x[design + 1] = float(linearDensity);
        x[design + 2] = float(nominal.mass / 15.);
        x[design + 3] = float(nominal.inertia / 2.);
        for (int k = 0; k < 2; ++k) {
            x[fresh + k] = float(changed[k]);
            std::copy(ema[k].begin(), ema[k].end(), x.begin() + memory + k * 7);
        }
        changed = {};
        return x;
    }
};

// Integrate the last observed yaw-rate error over one held decision interval.
// The first sample has no preceding interval. Use the same clipped signal as BC.
struct Heading {
    enum class Mode { Leaky, Full, Bounded };
    static constexpr int index = design - channels + 6;
    static constexpr double scale = .25, limit = 4. * scale;
    double gain, angle{};
    Mode mode;
    explicit Heading(int hz, Mode m = Mode::Leaky) : mode(m) {
        if (hz != 200 && hz != 250 && hz != 500)
            throw std::invalid_argument("invalid student frequency");
        gain = mode == Mode::Leaky ? -std::expm1(-1. / (2. * hz)) : 1. / hz;
    }
    float step(float normalizedError) {
        const float previous = float(clip(angle, limit) / scale);
        if (mode == Mode::Leaky) {
            angle = clip(angle + gain * (2. * .6 * normalizedError - angle), .25);
        } else {
            angle += gain * .6 * normalizedError;
            // Do not store excess error that the network cannot see. Full is for older weights.
            if (mode == Mode::Bounded)
                angle = clip(angle, limit);
        }
        return previous;
    }
};

struct Policy {
    static constexpr int hidden = 128,
                         size = (count + 1) * hidden + (hidden + 1) * hidden + (hidden + 1) * 4;
    std::array<float, size> weights{};
    // Optional first-layer column follows the original flat weights on disk.
    bool useHeading{};
    Heading::Mode headingMode{Heading::Mode::Leaky};
    std::array<float, hidden> headingWeights{};
    Action predict(const Input &x, float heading) const {
        const auto *ptr = weights.data();
        Eigen::Vector<float, count> v = Eigen::Map<const Eigen::Vector<float, count>>(x.data());
        auto h = Actor::linear<hidden>(ptr, v);
        if (useHeading)
            h += heading * Eigen::Map<const Eigen::Vector<float, hidden>>(headingWeights.data());
        h = h.array().tanh();
        auto z = Actor::linear<hidden>(ptr, h);
        z = z.array().tanh();
        auto y = Actor::linear<4>(ptr, z);
        return {y[0], y[1], y[2], y[3]};
    }
    Action mean(const Input &x, float heading) const {
        auto a = predict(x, heading), b = predict(reflect(x), -heading);
        return {.5f * (a[0] + b[1]), .5f * (a[1] + b[0]), .5f * (a[2] + b[2]), .5f * (a[3] - b[3])};
    }
    static Action squash(Action y) {
        for (auto &v : y)
            v = std::tanh(v);
        return y;
    }
    Action action(const Input &x, float heading) const { return squash(mean(x, heading)); }
};

// Apply only to the policy input, never to the filter or to the stored history.
struct RestFeedback {
    float position = 1, velocity = 1;
    double settled = 0;
    static constexpr RestFeedback quiet() { return {.25f, .20f}; }
    void apply(Input &x, const Observation &o, double pitch, double dt) {
        if (position == 1 && velocity == 1)
            return;
        const auto &b = o.ball;
        constexpr int last = design - channels;
        if (!x[last + 24] || !x[last + 25]) {
            settled = 0;
            return;
        }
        const double activity =
            std::max({std::abs(o.reference.forward_mps) / .015, std::abs(o.reference.yaw_radps) / .02,
                      std::abs(o.forward_mps) / .025, std::abs(o.yaw_radps) / .04,
                      std::abs(o.pitch_rad) / .03, std::hypot(b.xy[0], b.xy[1]) / (2 * pitch),
                      std::hypot(b.velocity[0], b.velocity[1]) / .055});
        // Enter slowly, restore full gain promptly if motion resumes.
        settled = std::min(settled + dt, std::clamp(2. - activity, 0., 1.));
        const double blend = settled * settled * (3 - 2 * settled);
        const float kp = float(1. + (position - 1.) * blend), kv = float(1. + (velocity - 1.) * blend);
        for (int i = 0; i < design; i += channels) {
            x[i + 19] *= kp;
            x[i + 20] *= kp;
            x[i + 21] *= kv;
            x[i + 22] *= kv;
        }
        for (int i : {memory + 5, memory + 6, memory + 12, memory + 13})
            x[i] *= kp;
    }
};

class Driver {
    const Policy &policy;
    const Params &p;
    bool linear, useMemory;
    Us periodUs;
    MotorCommand held{};
    History history;
    Heading integral;

  public:
    RestFeedback rest;
    float heading{};
    Input input{};
    Action action{}, mean{};
    Driver(const Policy &net, const Params &nominal, bool density, bool ema, int hz)
        : policy(net), p(nominal), linear(density), useMemory(ema), integral(hz, net.headingMode) {
        if (p.rate.motor != 1000)
            throw std::invalid_argument("invalid student frequency");
        periodUs = 1000000 / hz;
    }
    void reset() {
        history.reset();
        integral.angle = 0;
        rest.settled = 0;
        heading = 0;
        held = {};
        input = {};
        action = {};
        mean = {};
    }
    float *writeDecision(float *dest) const {
        dest = std::copy(input.begin(), input.end(), dest);
        if (policy.useHeading)
            *dest++ = heading;
        return std::copy(action.begin(), action.end(), dest);
    }
    bool due(Us t) const { return t % periodUs == 0; }
    MotorCommand update(const Observation &o) {
        history.push(o, useMemory);
        if (due(o.now_us)) {
            input = history.read(p, linear);
            if (policy.useHeading)
                heading = integral.step(input[Heading::index]);
            rest.apply(input, o, p.pitch, seconds(periodUs));
            mean = policy.mean(input, heading);
            action = Policy::squash(mean);
            held = {action[0] * p.wheel.limit, action[1] * p.wheel.limit, action[2] * p.gimbal.limit,
                    action[3] * p.gimbal.limit};
        }
        return held;
    }
};
} // namespace traybot::rl::student
