#pragma once
#include "v75.hpp"

namespace traybot::v76 {
using v7::Four;
constexpr v7::Servo servo{1., 32., .9};
constexpr int period = 20000;
constexpr std::array<int, 6> lags{0, 1, 2, 4, 7, 10};
constexpr int common = 17, context = 14, slow = 6;
template <bool tray> constexpr int width = common + (tray ? 14 : 2);
template <bool tray> constexpr int dim = width<tray> * lags.size() + context + (tray ? 0 : slow);
template <bool tray> using Input = std::array<float, dim<tray>>;
using Pair = std::array<double, 2>;
// V8-2R2 appends three even, causal inputs to the chassis only.
using StopInput = std::array<float, 3>;

// A tagged suffix on a V checkpoint opts into new chassis dynamics. Previous
// files must keep their historical input semantics, including during replay.
struct DriveOptions {
    static constexpr unsigned shapedHeading = 1;
    static constexpr unsigned turnSlip = 2;
    static constexpr unsigned supported = shapedHeading | turnSlip;
    unsigned flags{};
    bool stopMemory{};
    static DriveOptions parse(float mask) {
        require(mask >= 0 && mask <= supported && mask == std::floor(mask), "V7.6 drive flags");
        return {static_cast<unsigned>(mask)};
    }
};

inline Pair incremental(const Vec2 &rate, const Four &goal) {
    double l = goal[0] - rate[0], r = goal[1] - rate[1];
    return {(l + r) / 24., (r - l) / 24.};
}

template <bool tray> Input<tray> mirror(Input<tray> x) {
    int j = 0;
    for (size_t k = 0; k < lags.size(); ++k, j += width<tray>) {
        std::swap(x[j + 4], x[j + 5]);
        for (int i : {3, 7, 9, 11, 13, 14, 16, 18})
            x[j + i] *= -1;
        if constexpr (tray)
            for (int i : {20, 22, 28, 30})
                x[j + i] *= -1;
    }
    for (int i : {1, 3, 5, 6, 7, 8, 10})
        x[j + i] *= -1;
    if constexpr (!tray)
        for (int i : {2, 3, 4, 5})
            x[j + context + i] *= -1;
    return x;
}

// The two histories have different physical layouts. No optical field is
// stored in the wheel policy's ring, even in the free-ball model.
template <bool tray> struct History {
    std::array<std::array<float, width<tray>>, 11> frames{};
    Pair last{};
    std::array<Pair, 13> response{};
    int n{}, quiet{};
    bool parked{};
    double origin{}, heading{}, bias{}, filtered{}, cross{};
    MotionCommand previous{};
    StopInput stop{};
    double lastDist{}, localTravel{}, lowSpeed{}, lastCommon{};
    Input<tray> sample(const Params &p, bool density, const Observation &o, MotionCommand ref,
                       Pair feed = {}, DriveOptions options = {}) {
        const auto &s = o.sensors;
        const auto &g = s.gimbal;
        const auto &w = s.wheels;
        const auto &q = o.world_from_body;
        const double roll =
            std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
        const double v = ref.forward_mps, y = ref.yaw_radps, ev = v - o.forward_mps;
        const double dv = (v - previous.forward_mps) / .02, dy = (y - previous.yaw_radps) / .02;
        previous = ref;
        const auto &cmd = o.reference;
        double dist = .5 * p.r * (w.angle[0] + w.angle[1]);
        if (options.stopMemory) {
            // Independent of the parking latch. Keep a fading local displacement
            // during the transition, without integrating the approach to a stop.
            const double gate = 1 / (1 + std::pow(o.forward_mps / .12, 4));
            if (cmd.forward_mps || cmd.yaw_radps || v || y) {
                localTravel = lowSpeed = 0;
                stop = {};
            } else {
                localTravel = clip(.985 * localTravel + gate * (n ? dist - lastDist : 0.), .12);
                lowSpeed = .9 * lowSpeed + .1 * gate * o.forward_mps;
                stop = {float(localTravel / .04), float(lowSpeed / .04),
                        float(last[0] - lastCommon)};
            }
            lastCommon = last[0];
            lastDist = dist;
        }
        if (cmd.forward_mps || cmd.yaw_radps) {
            parked = false;
            quiet = 0;
        }
        if (!parked) {
            origin = dist;
            if (!cmd.forward_mps && !cmd.yaw_radps) {
                quiet = std::abs(o.forward_mps) < .02 && std::abs(o.yaw_radps) < .03 &&
                                std::abs(o.pitch_rate) < .04
                            ? quiet + 1
                            : 0;
                parked = quiet >= 10;
            }
        }
        // The raw stick still drives intent and the latch. For the new policy
        // integrate the tracking error against the same causal reference as yaw.
        const double desiredYaw = options.flags & DriveOptions::shapedHeading ? y : cmd.yaw_radps;
        if (n)
            heading = clip(heading + .02 * (o.yaw_radps - desiredYaw), .35);
        auto &f = frames[n % 11];
        int i = 0;
        auto put = [&](double a) { f[i++] = float(a); };
        put(o.pitch_rad / .15);
        put(o.pitch_rate);
        put(o.forward_mps);
        put(o.yaw_radps);
        put(w.rate[0]);
        put(w.rate[1]);
        put(g.angle[0] / .15);
        put(g.angle[1] / .15);
        put(g.rate[0] / 3);
        put(g.rate[1] / 3);
        put(s.body.specific_force[0] / 8);
        put(s.body.specific_force[1] / 8);
        put(n ? (s.body.specific_force[2] - p.g) / 10 : 0);
        put(roll / .15);
        put(s.body.gyro[0]);
        put(s.tray.gyro[1]);
        put(s.tray.gyro[0]);
        put(last[0]);
        put(last[1]);
        if constexpr (tray) {
            auto &b = o.ball;
            put(b.xy[0] / .035);
            put(b.xy[1] / .035);
            put(b.velocity[0] / .35);
            put(b.velocity[1] / .35);
            put(b.axis_valid[0]);
            put(b.axis_valid[1]);
            put(b.last_measurement.valid ? seconds(o.now_us - b.last_measurement.sample_us) / .05 : 2.);
            put(b.last_measurement.valid);
            put(feed[0]);
            put(feed[1]);
            put(s.tray.specific_force[0] / 4);
            put(s.tray.specific_force[1] / 4);
        }
        Input<tray> x{};
        int j = 0;
        for (int lag : lags) {
            if (n >= lag) {
                auto h = frames[(n - lag) % 11];
                h[2] -= float(v);
                for (int a : {4, 5})
                    h[a] = (h[a] - float(v / p.r)) / 10;
                std::copy(h.begin(), h.end(), x.begin() + j);
            }
            j += width<tray>;
        }
        auto add = [&](double a) { x[j++] = float(a); };
        add((cmd.forward_mps - v) / 3);
        add(cmd.yaw_radps);
        add(dv);
        add(dy);
        add(ev / .4);
        add((y - o.yaw_radps) / .4);
        add(o.forward_mps * o.yaw_radps);
        add(o.forward_mps * y);
        add(o.forward_mps * dy);
        add((dist - origin) / .15);
        add(y);
        add((p.H - .83) / .2);
        add(density);
        add(parked);
        if constexpr (!tray) {
            bias = clip(.99 * bias + .02 * clip(ev, .4), .20);
            filtered += .2 * (clip(ev, 1.) - filtered);
            const double straight = std::exp(-25 * y * y);
            cross = clip((.90 + .095 * straight) * cross +
                             .02 * straight * o.forward_mps * std::sin(heading),
                         .6);
            const double gain = -std::expm1(-25 * (v * v + y * y));
            for (double a :
                 {bias / .10, filtered / .25, heading / .15, cross / .30, (o.yaw_radps - y) / .6,
                  (o.forward_mps * o.yaw_radps - s.body.specific_force[1]) / 4})
                add(gain * a);
        }
        ++n;
        for (auto &a : x)
            a = std::clamp(a, -5.f, 5.f);
        return x;
    }
};

template <bool tray> struct Actor {
    static constexpr int size = (dim<tray> + 1) * 256 + 257 * 128 + 129 * 2;
    const float *weights;
    bool centerPark{};
    const float *adapter{};
    const float *transient{};
    const float *balance{};
    const float *kernel{};
    DriveOptions options{};
    const float *roadHead{};
    const float *parkHead{};
    static constexpr int roadSize = (dim<false> + 1) * 128 + 129 * 64 + 65 * 2;
    static constexpr int splitSize = 2 * size;
    static constexpr int stopSize = size + 256 * StopInput{}.size() + 1;
    StopInput stop{};
    static Actor pure(const float *w, int n) requires (!tray) {
        if (n == stopSize) {
            require(w[n - 1] == 82.25f, "wrong stop-memory tag");
            Actor net{w};
            net.options = {DriveOptions::shapedHeading, true};
            return net;
        }
        require(n == size || n == size + roadSize, "pure chassis requires raw or residual weights");
        Actor net{w};
        net.options.flags = DriveOptions::shapedHeading;
        if (n != size)
            net.roadHead = w + size;
        return net;
    }
    static Actor pure(const float *w, int n) requires (tray) {
        require(n == size || n == splitSize, "pure tray requires raw or split weights");
        Actor net{w};
        if (n == splitSize)
            net.parkHead = w + size;
        return net;
    }
    Pair roadMean(const Input<false> &x) const {
        auto forwardHead = [&](const Input<false> &input) -> Eigen::Vector2f {
            auto w = roadHead;
            Eigen::Vector<float, dim<false>> a =
                Eigen::Map<const Eigen::Vector<float, dim<false>>>(input.data());
            auto h = v7::layer<128>(w, a);
            auto z = v7::layer<64>(w, h);
            return Eigen::Map<const Eigen::Matrix<float, 2, 64, Eigen::RowMajor>>(w) * z +
                   Eigen::Map<const Eigen::Vector2f>(w + 128);
        };
        auto a = forwardHead(x), b = forwardHead(mirror<false>(x));
        return {.5 * (a[0] + b[0]), .5 * (a[1] - b[1])};
    }
    static constexpr int terms = 13;
    static Actor parse(const float *w, int n) {
        if constexpr (tray) {
            if (n == splitSize)
                return pure(w, n);
        }
        DriveOptions options{};
        if (!tray && n == size + 4 + 4 * terms) {
            require(w[n - 2] == 76.f && w[size + 1 + 2 * terms] == 2.f, "V7.6 drive suffix");
            options = DriveOptions::parse(w[n - 1]);
            n -= 2;
        }
        bool extra = n == size + 1 + 4 * terms;
        const float tag = !tray && n == size + 2 + 4 * terms ? w[size + 1 + 2 * terms] : 0.f;
        bool residual = tag == 2.f || tag == 3.f;
        bool marked =
            !tray && (extra || residual || n == size + 1 || n == size + 1 + 2 * terms) && w[size] == 1.f;
        require(n == size || marked, "wrong V7.6 weight layout");
        return {w,
                marked,
                n > size + 1 ? w + size + 1 : nullptr,
                extra ? w + size + 1 + 2 * terms : nullptr,
                tag == 2.f ? w + size + 2 + 2 * terms : nullptr,
                tag == 3.f ? w + size + 2 + 2 * terms : nullptr,
                options};
    }
    Eigen::Vector2f forward(const Input<tray> &x) const {
        static_assert(!tray || dim<true> == 200);
        auto w = (tray && parkHead && x[199] > .5f) ? parkHead : weights;
        Eigen::Vector<float, dim<tray>> a = Eigen::Map<const Eigen::Vector<float, dim<tray>>>(x.data());
        Eigen::Vector<float, 256> offset;
        if (options.stopMemory)
            offset = Eigen::Map<const Eigen::Matrix<float, 256, 3, Eigen::RowMajor>>(weights + size) *
                     Eigen::Map<const Eigen::Vector3f>(stop.data());
        auto h = v7::layer<256>(w, a, options.stopMemory ? &offset : nullptr);
        auto z = v7::layer<128>(w, h);
        return Eigen::Map<const Eigen::Matrix<float, 2, 128, Eigen::RowMajor>>(w) * z +
               Eigen::Map<const Eigen::Vector2f>(w + 256);
    }
    Pair rawMean(const Input<tray> &x) const {
        auto a = forward(x), b = forward(mirror<tray>(x));
        return {.5 * (a[0] + b[0]), .5 * (a[1] - b[1])};
    }
    Pair mean(const Input<tray> &x) const {
        Pair y = rawMean(x);
        if constexpr (!tray) {
            // Only design constants and the latch survive in the equilibrium input.
            if (centerPark && x[127] == 1.f) {
                Input<false> rest{};
                rest[125] = x[125];
                rest[126] = x[126];
                rest[127] = 1;
                y[0] -= rawMean(rest)[0];
            }
        }
        return y;
    }
};

// Nominal longitudinal force and pitch moment residuals over the most recent
// 20 ms. The previous held wheel speed goal and two encoder readings give
// a trapezoidal estimate of servo torque. These are not contact measurements.
inline Pair disturbance(const Input<false> &x, const Params &p, int j) {
    const int i = j + width<false>;
    const double accel = 50 * (x[j + 2] - x[i + 2]);
    const double angular = 50 * (x[j + 1] - x[i + 1]);
    const double rad = .075 * (x[j] + x[i]);
    const double torque = 24 * x[j + 17] - 5 * (x[j + 4] + x[j + 5] - x[i + 4] - x[i + 5]);
    const double force = torque / p.r -
                         (p.mass + 2 * (p.wheelI + p.wheel.armature) / (p.r * p.r)) * accel -
                         p.ml * angular;
    const double moment = p.inertia * angular + p.ml * (accel - p.g * std::sin(rad)) + torque;
    return {clip(force / 32., 2.), clip(moment / 28., 2.)};
}

inline double react(const Input<false> &x, const Params &p, const float *k) {
    const auto a = disturbance(x, p, 0);
    const auto b = disturbance(x, p, width<false>);
    const double traction = .5 * (a[0] + b[0]);
    const double v = -x[2], pitch = x[0], rate = x[1];
    auto sq = [](double a) { return a * a; };
    const double split = 10 * p.r * (x[5] - x[4]) - p.track * x[3];
    const double quiet = 1. / (1. + sq(x[116] / .75) + sq(split / .32) + sq(x[132] / .7) +
                               sq(x[14] / .48) + sq(x[12] / .65));
    const double force = sq(traction / .45);
    const double moment = sq(a[1] / .28) + sq(b[1] / .28);
    const double load = quiet * force / ((1. + force) * (1. + moment));
    const double fast = quiet * moment / (1. + moment);
    const double slow[] = {traction, a[0],         b[0],         v,   pitch, rate, x[10], x[17], x[129],
                           x[128],   x[2] - x[21], x[1] - x[20], x[6]};
    const double rapid[] = {a[1],  b[1],  a[0],         b[0],         v,     pitch, rate,
                            x[10], x[17], x[1] - x[20], x[2] - x[21], x[20], x[39]};
    double correction = 0;
    for (int i = 0; i < 13; ++i)
        correction += load * k[i] * clip(slow[i], 3.) + fast * k[i + 13] * clip(rapid[i], 3.);
    return correction;
}

// FIR response to measured changes of longitudinal force and pitch moment.
// One shift per policy decision. No simulation time or scheduled event input.
inline double temporal(const Input<false> &x, const Params &p, const float *kernel,
                       std::array<Pair, 13> &past) {
    if (x[127] > .5f) {
        past = {};
        return 0;
    }
    auto d = disturbance(x, p, 0);
    auto sq = [](double a) { return a * a; };
    const double slip = 10 * p.r * (x[5] - x[4]) - p.track * x[3];
    const double quiet = 1. / (1. + sq(x[116] / .6) + sq(slip / .22) + sq(x[132] / .5) +
                               sq(x[14] / .35) + sq(x[12] / .38));
    const double energy = sq(d[1] / .38);
    double force = d[0] * sq(d[0]) / (.13 + sq(d[0]));
    double moment = clip(d[1], 1.35) * sq(energy) / (1. + sq(energy));
    std::move_backward(past.begin(), past.end() - 1, past.end());
    past[0] = {quiet * force / (1. + energy), quiet * moment};
    double result = 0;
    for (int i = 0; i < 13; ++i)
        result += kernel[i] * past[i][0] + kernel[13 + i] * past[i][1];
    return result;
}

// Episode-level policy. Both learned projections use only the current
// observation and its causal history. No road type, hidden load or contact.
inline Pair adapt(Pair u, const Input<false> &x, const Params &p, const float *k, const float *extra,
                  const float *balance) {
    if (!k || x[127] > .5f)
        return u;
    auto sq = [](double a) { return a * a; };
    const double slip = 10 * p.r * (x[5] - x[4]) - p.track * x[3];
    const double yaw = x[132] * .6;
    const double bank = x[13] * .15;
    const double v = x[118] * .4;
    const double noise = sq(slip / .65) + sq(yaw / 1.1) + sq(bank / .09) + sq(x[14] / 1.5);
    const double lateral = noise / (1. + noise);
    const double shock = sq(v / .18) + sq(x[1] / .5) + sq(x[10] / .65);
    const double axial = shock / ((1. + shock) * (1 + sq(x[116] / .6)));
    const double commonSlip = 5 * p.r * (x[5] + x[4]) - x[2];
    const double side[] = {slip,   yaw,   bank * 8,     x[14], x[11], x[133], x[130],
                           x[131], x[18], x[3] - x[22], x[16], x[9],  x[7]};
    const double drive[] = {v,      x[1],   x[0],         x[10],        x[17],
                            x[129], x[128], x[1] - x[20], x[2] - x[21], x[10] - x[29],
                            x[6],   x[8],   commonSlip};
    for (int j = 0; j < 13; ++j) {
        u[0] += axial * k[j] * clip(drive[j], 3.);
        u[1] += lateral * k[j + 13] * clip(side[j], 3.);
    }
    if (balance)
        u[0] += react(x, p, balance);
    if (extra) {
        // Simultaneous wheel spin, unloading and body rates distinguish a
        // contact transient from a steady turn. No contact flags are used.
        const double split = sq(slip) + sq(yaw) + sq(bank / .11) + sq(x[14]);
        const double unloading = sq(std::min(0.f, x[12]) / .6);
        const double cross = (split / (1 + split)) * ((split + unloading) / (2 + split + unloading));
        const double recovery[] = {x[0],           x[1], v,   commonSlip, std::abs(slip), std::abs(yaw),
                                   std::abs(u[1]), slip, yaw, x[14],      x[18],          u[1],
                                   slip * x[12]};
        for (int j = 0; j < 13; ++j)
            u[j >= 7] += cross * extra[j] * clip(recovery[j], 4.);

        // A rapid change in the velocity of a point above the axle is a
        // longitudinal disturbance cue. Keep the command ramp out of it.
        double shockPeak = 0.;
        for (int j = 0; j < 5; ++j) {
            int a = j * width<false>, b = a + width<false>;
            double delta = x[a + 2] - x[b + 2] + .55 * (x[a + 1] - x[b + 1]);
            shockPeak = std::max(shockPeak, std::abs(delta) / (lags[j + 1] - lags[j]));
        }
        const double event = sq(shockPeak / .065) + sq(v / .25);
        const double driveGate = event / ((1 + event) * (1 + 4 * split + sq(x[116] / .45)));
        const double pulse[] = {x[0],         x[1],  v,     x[10], x[17], x[129], x[1] - x[20],
                                x[2] - x[21], x[20], x[39], x[59], x[77], x[97]};
        for (int j = 0; j < 13; ++j)
            u[0] += driveGate * extra[j + 13] * clip(pulse[j], 3.);
    }
    return u;
}

inline Pair driveMean(Actor<false> net, const Input<false> &x, const Params &p, History<false> &state) {
    net.stop = state.stop;
    auto u = adapt(net.mean(x), x, p, net.adapter, net.transient, net.balance);
    if (net.kernel)
        u[0] += temporal(x, p, net.kernel, state.response);
    return u;
}

// At high lateral load transfer, adding each increment directly to the
// encoder reading can keep accelerating an unloaded wheel. Blend the origins
// of the two increments toward the rolling speeds at the axle. The reference
// and the policy's requested changes of speed are left alone.
inline Four wheelGoal(const Params &p, const Observation &o, MotionCommand ref, DriveOptions options,
                      Pair raw) {
    const auto &rate = o.sensors.wheels.rate;
    Four last;
    auto goal = v73::target({raw[0], raw[1], 0, 0}, rate, last);
    if (!(options.flags & DriveOptions::turnSlip))
        return goal;
    const double cg = p.r + p.ml / p.mass;
    const double lateral = std::abs(ref.forward_mps * ref.yaw_radps);
    const double transfer = 2 * lateral * cg / (p.g * p.track);
    if (transfer <= .40)
        return goal;
    const double z = std::min(1., (transfer - .40) / .24);
    const double weight = z * z * (3 - 2 * z);
    const double common = .5 * (rate[0] + rate[1]) + o.sensors.body.gyro[1] - o.forward_mps / p.r;
    const double diff = .5 * (rate[1] - rate[0]) - p.track / (2 * p.r) * o.yaw_radps;
    last[0] = clip((12 * last[0] - weight * common) / 12, 1.);
    last[1] = clip((12 * last[1] - weight * diff) / 12, 1.);
    return v73::fromNormalized(rate, last);
}

struct Decision {
    Input<false> chassis{};
    Input<true> tray{};
    Pair wheelMean{}, trayMean{}, feed{};
    Four goal{};
};
struct Policy {
    History<false> chassis{};
    History<true> tray{};
    Decision decide(const Params &p, bool density, const Observation &o, MotionCommand ref,
                    Actor<false> drive, Actor<true> deck, Four noise = {}, Pair external = {}) {
        Decision d;
        d.chassis = chassis.sample(p, density, o, ref, {}, drive.options);
        d.wheelMean = driveMean(drive, d.chassis, p, chassis);
        if (drive.roadHead) {
            // PPO samples the residual before gating, never the clipped wheel target.
            auto base = d.wheelMean;
            d.wheelMean = drive.roadMean(d.chassis);
            double v = ref.forward_mps, w = ref.yaw_radps;
            double gain = -std::expm1(-25 * (v * v + w * w));
            Four normalized{};
            for (int i = 0; i < 2; ++i) {
                double delta = .5 * gain * float(float(d.wheelMean[i]) + float(noise[i]));
                normalized[i] = clip(std::tanh(.5 * base[i]) + delta, 1.);
            }
            d.goal = v73::fromNormalized(o.sensors.wheels.rate, normalized);
        } else {
            d.goal = wheelGoal(p, o, ref, drive.options,
                               {d.wheelMean[0] + noise[0], d.wheelMean[1] + noise[1]});
        }
        chassis.last = d.feed = incremental(o.sensors.wheels.rate, d.goal);
        if (deck.weights) {
            d.tray = tray.sample(p, density, o, ref, d.feed);
            d.trayMean = deck.mean(d.tray);
            for (int i = 0; i < 2; ++i) {
                tray.last[i] = std::tanh(.5 * (d.trayMean[i] + noise[i + 2]));
                d.goal[i + 2] = .48 * tray.last[i];
            }
        } else {
            for (int i = 0; i < 2; ++i)
                d.goal[i + 2] = clip(external[i], .48);
        }
        return d;
    }
};
} // namespace traybot::v76
