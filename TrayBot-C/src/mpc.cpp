#include "tb/mpc.hpp"
#include "tb/qp.hpp"
#include <atomic>
#include <chrono>
#include <stdexcept>
#include <thread>

namespace traybot {
namespace {
using Clock = std::chrono::steady_clock;
using Row = QP::Row;
using Vec = QP::Vector;
using Four = Eigen::Matrix<double, 4, QP::N + 1>;
constexpr int N = QP::N;
constexpr double dt = .01;
constexpr int knots[] = {0, 6, 17, 32};
constexpr double scale[] = {.25, .06, .05, .05};
constexpr double square(double a) {
    return a * a;
}
Row scalar(double v) noexcept {
    return QP::constant(v);
}
double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::micro>(Clock::now() - start).count();
}

// A request holds only estimator outputs and previously commanded states.
// Never a future setpoint, contact, position from the simulation, or a model pointer.
struct Request {
    Observation obs;
    MpcBias::Values preference{};
    MotionCommand command;
    double baseA{}, baseYawRate{}, priorA{}, priorYawRate{}, heading{};
    std::array<double, 3> profile{};
    Vec2 previousCorrection{}, accel{};
    double lastYaw{}, lastV{}, path{}, tilt{}, tiltRate{}, integral{};
    double load{}, residualAccel{}, bank{}, supportVy{};
    bool loadActive{};
    Clock::time_point sent;
};
struct Answer {
    Prediction trace;
    std::array<double, 4> delta{};
    double turnaround{};
};

class Planner {
    const Params p;
    const MpcSettings options;
    bool fixed{};
    QP qp;
    Vec warm = Vec::Zero();
    Eigen::Matrix4d transition;
    Eigen::Vector4d actuation;
    std::array<std::array<Row, 4>, QP::horizon> basis;
    std::array<Row, 7> near{}, far{};

    void predict(const Request &r) noexcept {
        const auto &o = r.obs;
        const auto &j = o.sensors.gimbal;
        const auto &D = p.lqr.D;
        const double C = D(1, 0) + p.r * D(0, 0), L = (D(1, 1) + p.r * D(0, 1)) / C;
        const double h = p.hO - p.r, hBall = 5. * p.surface / 7 + p.radius;
        const double profileTime = p.v22.has(V22::Profile) ? .100 : ControlGains::profileTime;
        const double filter = 1 - std::exp(-dt / profileTime);
        const double vmax = options.stress ? p.vStress : p.vNom;
        const double amax = options.stress || options.brake ? p.aStress : p.aNom;
        const double jerk = options.brake ? 8 : p.jerk;
        const double bound = p.clear / 2 - p.radius - options.margin;

        Four x;
        x.row(0) = scalar(o.distance_m);
        x.row(1) = scalar(o.pitch_rad);
        x.row(2) = scalar(o.forward_mps);
        x.row(3) = scalar(o.pitch_rate);
        Row q[] = {scalar(j.angle[0]), scalar(-j.angle[1])};
        Row dq[] = {scalar(j.rate[0]), scalar(-j.rate[1])};
        Row ball[] = {scalar(o.ball.xy[0]), scalar(o.ball.xy[1])};
        Row vel[] = {scalar(o.ball.velocity[0]), scalar(o.ball.velocity[1])};
        Row omega = scalar(o.yaw_radps), heading = scalar(r.heading);
        Row lag[] = {scalar(r.profile[0]), scalar(r.profile[1]), scalar(r.profile[2])};
        Row path = scalar(r.path), tilt = scalar(r.tilt), tiltRate = scalar(r.tiltRate),
            integral = scalar(r.integral);
        Row ax = scalar(r.accel[0]), ay = scalar(r.accel[1]), prevYaw = scalar(r.lastYaw),
            prevSpeed = scalar(r.lastV);
        Row lastYawRate = scalar(r.priorYawRate);
        Row lastA = scalar(r.priorA),
            lastCorr[] = {scalar(r.previousCorrection[0]), scalar(r.previousCorrection[1])};
        Row additional = scalar(r.residualAccel);
        double loadGain = 1 + p.lqr.K[1] / (p.ml * p.g);
        double feedLoad =
            loadGain * clip(r.load - clip(r.load, ControlGains::loadDeadband), p.loadLimit());
        // For a constant resistance, pitch=load/(ml*g) and total motor torque
        // equals load. This equilibrium fixes the discrete disturbance column.
        Eigen::Vector4d loadEffect =
            r.load *
            ((Eigen::Vector4d::Unit(1) - transition.col(1)) / (p.ml * p.g) - actuation * loadGain);
        Row offset = scalar(r.lastV - (r.command.forward_mps - dt * r.baseA));
        const double wn = p.servoFrequency(), kp = wn * wn, kd = 1.7 * wn;
        auto cost = [&](const Row &signal, double unit, double factor = 1.) {
            qp.penalize(signal, factor / square(unit));
        };
        auto limit = [&](const Row &signal, double cap, double unit, QP::Limit group) {
            qp.limit(signal, cap, 1. / square(unit), group);
        };
        qp.clear();
        if (!fixed && p.v22.has(V22::Reach)) {
            // Knot interpolation is linear. Check the extrema and each segment
            // slope, including the two ticks from last applied correction to
            // delivery. These are soft necessary bounds before blend/fallback.
            Row previous = scalar(r.previousCorrection[1]);
            int tick = -2;
            for (int knot : knots) {
                const Row &roll = basis[knot][3];
                limit(roll, .16, .005, QP::Angle);
                limit((roll - previous) / (knot - tick), p.jointSpeed * dt, .005, QP::Rate);
                previous = roll;
                tick = knot;
            }
        }
        double goal = r.command.forward_mps, desiredYaw = r.command.yaw_radps;
        auto extrapolate = [](double x, double dx, double bound, double jerk) {
            double room = bound - std::copysign(1., dx) * x;
            double half = .5 * dt * jerk;
            double maxRate = std::sqrt(std::max(0., room) * 2 * jerk + half * half) - half;
            return x + dt * clip(dx, maxRate);
        };
        // compensate() subtracts the pivot velocity. Restore only its finite
        // displacement in y. The stabilized velocity cost and fallback stay unchanged.
        constexpr double supportTime = .120;
        const double retention = std::exp(-dt / supportTime);
        double travel = r.supportVy * supportTime * (1 - retention);
        for (int k = 0; k < QP::horizon; k++) {
            // Local bounded extrapolation of already issued motion commands.
            if (k) {
                goal = extrapolate(goal, r.baseA, vmax, jerk);
                desiredYaw = extrapolate(desiredYaw, r.baseYawRate, p.yawNom, p.yawJerk);
            }
            const auto &u = basis[k];
            Row a = Row::Zero(), lateral = Row::Zero(), accelO = Row::Zero(), alpha = Row::Zero();
            Row servoRate[] = {Row::Zero(), Row::Zero()};
            Row baseTilt[] = {Row::Zero(), Row::Zero()};
            Row pitch = Row::Zero(), pitchW = Row::Zero();
            Row yawAcceleration = Row::Zero();
            if (!fixed) {
                offset = (1. - dt / .20) * offset + dt * u[0];
                Row speed = scalar(goal) + offset;
                Row yaw = scalar(desiredYaw) + u[1];
                Row requestA = (speed - prevSpeed) / dt, requestYawRate = (yaw - prevYaw) / dt;
                cost(offset, .040);
                cost(u[0] - scalar(r.preference[0]), .26);
                cost(u[1], .05);
                cost(requestA - lastA, jerk * dt, .045);
                cost(requestYawRate, p.yawAccel, .12);
                limit(speed, vmax, .008, QP::Speed);
                limit(yaw, p.yawNom, .008, QP::Rate);
                limit(requestA, amax, .08, QP::Accel);
                limit(requestYawRate, p.yawAccel, .16, QP::AngularAccel);
                limit((requestA - lastA) / dt, jerk, .65, QP::Jerk);
                if (p.v22.has(V22::YawJerk) && !p.sportDrive) {
                    // Compare the first requested rate with the last applied
                    // rate. One additional actuation tick is still in flight.
                    limit((requestYawRate - lastYawRate) / dt, (k ? 1. : 2.) * p.yawJerk,
                          p.yawJerk, QP::Jerk);
                    lastYawRate = requestYawRate;
                }

                // Causal speed filter and feasible reference for the closed wheel loop.
                Row old = lag[2], z = speed;
                for (auto &stage : lag) {
                    stage += filter * (z - stage);
                    z = stage;
                }
                a = (z - old) / dt;
                Row refTilt = (C / (p.ml * p.g)) * a;
                Row refW = (refTilt - tilt) / dt;
                Row refAlpha = (refW - tiltRate) / dt;
                path += dt * .5 * (old + z);
                Four target;
                target.row(0) = path - L * refTilt;
                target.row(1) = refTilt;
                target.row(2) = z - L * refW;
                target.row(3) = refW;
                Row feed = p.r * (D(0, 0) * (a - L * refAlpha) + D(0, 1) * refAlpha);
                Row drive = feed + p.lqr.K * target;
                if (r.loadActive)
                    drive[N] += feedLoad;
                Row common = .5 * (drive - p.lqr.K * x);
                Row yawError = yaw - omega;
                integral += dt * yawError;
                Row drag = std::abs(yaw[N]) < ControlGains::dragSpeed
                               ? Row(p.turnDrag / ControlGains::dragSpeed * yaw)
                               : scalar(std::copysign(p.turnDrag, yaw[N]));
                Row differential = drag + p.gains.yawP * yawError + p.gains.yawI * integral +
                                   p.gains.yawFF * requestYawRate;
                for (int side : {-1, 1}) {
                    Row motor = common + side * differential;
                    double wheelRate = (x(2, N) + side * .5 * p.track * omega[N]) / p.r - x(3, N);
                    limit(motor, p.wheel.capacity(wheelRate, motor[N]), .16, QP::Torque);
                }
                Four next = transition * x + actuation * drive;
                if (r.loadActive)
                    next.col(N) += loadEffect;
                alpha = (next.row(3) - x.row(3)) / dt;
                accelO = (next.row(2) - x.row(2)) / dt + h * alpha;
                pitch = .5 * (x.row(1) + next.row(1));
                pitchW = .5 * (x.row(3) + next.row(3));

                // Linearize v*omega at the current nominal point. Closed yaw
                // response coefficients were measured on V1, 10 ms samples.
                Row deltaOmega = p.gains.response * yawError + p.gains.change * (yaw - prevYaw);
                yawAcceleration = deltaOmega / dt;
                Row mid = omega + .5 * deltaOmega;
                Row v = .5 * (x.row(2) + next.row(2));
                lateral = v[N] * mid + mid[N] * v - scalar(v[N] * mid[N]);
                omega += deltaOmega;
                heading += dt * (omega - scalar(desiredYaw));
                Row ayCommand = z[N] * yaw + yaw[N] * z - scalar(z[N] * yaw[N]);
                servoRate[0] = (a - ax) / (p.g * dt) - refW;
                servoRate[1] = ControlGains::rollLead * (ayCommand - ay) / (p.g * dt);
                ax = a;
                ay = ayCommand;
                baseTilt[0] = (a + (h - L) * refAlpha) / p.g;
                if (r.loadActive) {
                    additional +=
                        (dt / ControlGains::pivotTime) * (accelO - a - (h - L) * refAlpha - additional);
                    QP::clampPrediction(additional, ControlGains::pivotLimit,
                                        p.study == ControlStudy::Gradient);
                    baseTilt[0] += Classical::pivotGain * additional / p.g;
                    servoRate[0] -= Classical::pitchRateGain * (pitchW - refW);
                }
                baseTilt[1] = ayCommand / p.g;
                if (p.sportDrive || p.enhanced) {
                    // Match the turning pivot in Classical::track. Freeze yaw rate at the
                    // nominal midpoint to keep the predicted accelerations affine.
                    const double w = mid[N];
                    accelO -= h * w * w * pitch;
                    lateral += h * (2 * w * pitchW + pitch[N] * yawAcceleration);
                    baseTilt[0] -= h * w * w * refTilt / p.g;
                    baseTilt[1] += ((2 * h - L) * w * refW + h * refTilt[N] * requestYawRate) / p.g;
                }
                tilt = refTilt;
                tiltRate = refW;
                prevYaw = yaw;
                prevSpeed = speed;
                lastA = requestA;
                x = next;
                cost(x.row(2) - scalar(goal), .26);
                cost(omega - scalar(desiredYaw), .065);
                cost(heading, .08);
                cost(x.row(1), p.bodyLimit, .15);
                cost(x.row(3), p.bodyRate, .08);
                limit(x.row(2), vmax + .10, .05, QP::Speed);
                limit(x.row(1), options.stress ? .40 : p.bodyLimit, .025, QP::Angle);
                limit(x.row(3), p.bodyRate, .18, QP::Rate);
                limit(alpha, p.bodyAccel, 2., QP::AngularAccel);
            }
            Row b0 = ball[0], b1 = ball[1], v0 = vel[0], v1 = vel[1];
            for (int axis = 0; axis < 2; axis++) {
                Row normal = baseTilt[axis] + u[2 + axis];
                // Hold measured axle roll across this short horizon. The encoder
                // angle alone describes neither a level tray nor a level chassis.
                Row body = axis == 0 ? pitch : scalar(-r.bank);
                Row bodyA = axis == 0 ? alpha : Row::Zero();
                Row bodyW = axis == 0 ? pitchW : Row::Zero();
                Row pivot = axis == 0 ? accelO : lateral;
                Row planned = axis == 0 ? ax : ay;
                if (r.loadActive && axis == 0)
                    planned += Classical::pivotGain * additional;
                Row command = normal - body;
                // Midpoint discretization of torque PD, inertia, gravity
                // cancellation and the translational moment of the pedestal.
                Row pd = kp * (command - q[axis]) + kd * (servoRate[axis] - dq[axis]);
                Row torque = p.jointI[axis] * pd + p.offsetMass * (planned - p.g * (body + q[axis]));
                Row dd = (pd - .5 * dt * kp * dq[axis] - bodyA +
                          (p.offsetMass / p.jointI[axis]) * (planned - pivot)) /
                         (1 + .5 * dt * kd + .25 * dt * dt * kp);
                Row midpoint = body + q[axis] + .5 * dt * dq[axis] + .125 * dt * dt * dd;
                q[axis] += dt * dq[axis] + .5 * dt * dt * dd;
                dq[axis] += dt * dd;
                Row roll = (5. / 7) * (p.g * midpoint - pivot) - hBall * (dd + bodyA);
                double w = omega[N];
                if (axis == 0)
                    roll += p.yawVelocityGain() * w * v1 + p.yawPositionGain() * w * w * b0 +
                            (p.yawPositionGain() * b1[N]) * yawAcceleration;
                else
                    roll += -p.yawVelocityGain() * w * v0 + p.yawPositionGain() * w * w * b1 -
                            (p.yawPositionGain() * b0[N]) * yawAcceleration;
                ball[axis] += dt * vel[axis] + .5 * dt * dt * roll;
                if (axis == 1 && travel != 0.) {
                    ball[axis][N] += travel;
                    travel *= retention;
                }
                vel[axis] += dt * roll;
                const double tail = k + 1 == QP::horizon ? 14 : 1;
                cost(ball[axis], p.enhanced ? .0045 : .009, tail);
                cost(vel[axis] + hBall * (bodyW + dq[axis]), .038, tail);
                cost(u[2 + axis] - scalar(r.preference[1 + axis]), .020);
                cost(u[2 + axis] - lastCorr[axis], .005);
                cost(q[axis], p.soft, .04);
                cost(dq[axis], p.jointSpeed, .10);
                lastCorr[axis] = u[2 + axis];
                limit(ball[axis], bound, .004, QP::Ball);
                limit(command, p.soft, .02, QP::Angle);
                limit(q[axis], p.soft, .01, QP::Angle);
                limit(dq[axis], p.jointSpeed, .18, QP::Rate);
                limit(dd, p.jointAccel, 4., QP::AngularAccel);
                limit(torque, p.gimbal.capacity(dq[axis][N], torque[N]), .18, QP::Torque);
            }
            if (k == 0 || k + 1 == QP::horizon) {
                auto &dest = k == 0 ? near : far;
                dest = {x.row(2), omega, x.row(1), q[0], -q[1], ball[0], ball[1]};
            }
        }
    }

  public:
    Planner(const Params &params, Stage s, MpcSettings config)
        : p(params), options(config), fixed(s == Stage::M2) {
        transition.setIdentity();
        actuation.setZero();
        Eigen::Matrix4d closed = p.lqr.Ad - p.lqr.Bd * p.lqr.K;
        for (int i = 0; i < 5; i++) {
            transition = (closed * transition).eval();
            actuation = closed * actuation + p.lqr.Bd;
        }
        for (int k = 0; k < QP::horizon; k++) {
            int i = 0;
            while (i < 3 && k >= knots[i + 1])
                ++i;
            double t = i == 3 ? 0. : double(k - knots[i]) / (knots[i + 1] - knots[i]);
            for (int j = 0; j < 4; j++) {
                auto &b = basis[k][j];
                b.setZero();
                b[4 * i + j] = scale[j] * (1 - t);
                if (i < 3)
                    b[4 * i + 4 + j] = scale[j] * t;
            }
        }
    }
    void reset() { warm.setZero(); }
    Answer solve(const Request &r) noexcept {
        const auto start = Clock::now();
        Answer output;
        auto &trace = output.trace;
        trace.sample = r.obs.now_us;
        predict(r);
        auto optimum = qp.solve(warm);
        bool good = optimum.converged && optimum.u.allFinite();
        trace.status = good ? SolveStatus::Solved : SolveStatus::Infeasible;
        trace.iterations = optimum.iterations;
        trace.objective = optimum.objective;
        trace.residual = optimum.residual;
        trace.slack = optimum.slack;
        if (good) {
            for (int i = 0; i < 4; i++)
                output.delta[i] = optimum.u[i] * scale[i];
            for (int i = 0; i < 7; i++) {
                trace.near[i] = QP::value(near[i], optimum.u);
                trace.far[i] = QP::value(far[i], optimum.u);
            }
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                    warm[4 * i + j] = QP::value(basis[knots[i] + 1][j], optimum.u) / scale[j];
        } else
            reset();
        trace.solveUs = elapsed(start);
        output.turnaround = elapsed(r.sent);
        return output;
    }
};
} // namespace
// One job maximum. A paced controller never waits for the optimizer. Offline
// evaluation uses the same one-decision delay for deterministic replay.
struct Predictive::State {
    const MpcSettings settings;
    Planner planner;
    double headingError{};
    bool requested = false;
    Request job{};
    Answer answer{};
    enum Slot { Empty, Pending, Ready, Stop };
    std::atomic<Slot> slot{Empty};
    std::jthread worker;
    State(const Params &p, Stage s, MpcSettings cfg) : settings(cfg), planner(p, s, cfg) {
        if (settings.paced) {
            worker = std::jthread([this] {
                for (;;) {
                    auto state = slot.load(std::memory_order_acquire);
                    if (state == Stop)
                        return;
                    if (state != Pending) {
                        slot.wait(state, std::memory_order_acquire);
                        continue;
                    }
                    answer = planner.solve(job);
                    slot.store(Ready, std::memory_order_release);
                    slot.notify_all();
                }
            });
        }
    }
    ~State() {
        if (worker.joinable()) {
            slot.wait(Pending, std::memory_order_acquire);
            slot.store(Stop, std::memory_order_release);
            slot.notify_all();
        }
        // worker is the last member, so its destructor joins before slot is destroyed.
    }
    void reset() noexcept {
        // Only reset and shutdown may wait for an outstanding solve.
        slot.wait(Pending, std::memory_order_acquire);
        planner.reset();
        slot = Empty;
        requested = false;
        headingError = 0;
    }
    Answer exchange(const Request &r, bool have) noexcept {
        Answer response;
        auto &log = response.trace;
        log.status = requested ? SolveStatus::Stale : SolveStatus::Waiting;
        const size_t k = r.obs.now_us / 10000;
        const auto *event = k < settings.deadlines.size() ? &settings.deadlines[k] : nullptr;
        // Offline solving finishes immediately. Keep the result in its slot until
        // the same decision tick that actually received it, even if it is stale.
        if ((!event || !event->deferReady) && slot.load(std::memory_order_acquire) == Ready) {
            response = answer;
            slot.store(Empty, std::memory_order_release);
            if (log.sample + 10000 != r.obs.now_us)
                log.status = SolveStatus::Stale;
            else if (settings.paced && response.turnaround > settings.budget)
                log.status = SolveStatus::Timeout;
            for (double u : response.delta)
                if (!std::isfinite(u))
                    log.status = SolveStatus::Invalid;
        }
        log.turnaroundUs = response.turnaround;
        if (!have)
            log.status = SolveStatus::Missing;
        bool submitted = have && slot.load(std::memory_order_acquire) == Empty;
        // Replay reconstructs only the external CPU availability events.
        // Successful actions are still recomputed by the optimizer.
        if (event) {
            submitted &= event->submitted;
            if (event->unavailable != SolveStatus::Off)
                log.status = event->unavailable;
        }
        log.submitted = submitted;
        if (submitted) {
            requested = true;
            if (settings.paced) {
                job = r;
                slot.store(Pending, std::memory_order_release);
                slot.notify_one();
            } else {
                answer = planner.solve(r);
                slot = Ready;
            }
        }
        return response;
    }
};
OuterServo::OuterServo(const Params &params, Stage s, MpcSettings options)
    : Classical(params, s, Mode::ClosedLoop), stress(options.stress), brake(options.brake) {
    if (params.rate.outer != 10000 || params.rate.inner != 2000)
        throw std::invalid_argument("linear MPC requires 10 ms outer and 2 ms inner loops");
}
Predictive::Predictive(const Params &params, Stage s, MpcSettings options)
    : OuterServo(params, s, options), state(std::make_unique<State>(params, s, options)) {
    if (!(options.margin > 0 && options.margin < params.clear / 2 - params.radius))
        throw std::invalid_argument("invalid MPC ball safety margin");
}
void MpcBias::advance() noexcept {
    if (!std::all_of(target.begin(), target.end(), [](double v) { return std::isfinite(v); }))
        target = {};
    for (int i = 0; i < 3; ++i) {
        const double goal = clip(target[i], maximum[i]);
        applied[i] += clip(goal - applied[i], slew[i] * dt);
    }
}
Predictive::~Predictive() = default;
void Predictive::reset(const Reset &metadata) noexcept {
    bias = {};
    OuterServo::reset(metadata);
    state->reset();
}
OuterMove Predictive::propose(const Observation &o, MotionCommand ref, double baseA) noexcept {
    auto &current = *state;
    Request request;
    bias.advance();
    request.preference = bias.applied;
    request.obs = o;
    request.bank = bank;
    if (p.v22.has(V22::Pivot) && p.enhanced && o.now_us < lateralUntil && stage != Stage::M2) {
        const double rate = o.sensors.body.gyro[0] + o.yaw_radps * std::tan(clip(o.pitch_rad, 85 * deg));
        request.supportVy = (5. / 7) * (p.hO - p.r) * rate;
    }
    request.loadActive = o.now_us < loadUntil;
    request.load = clip(loadTorque, p.loadLimit() + 1.);
    request.residualAccel = clip(extraAccel, 1.3);
    request.command = ref;
    request.baseA = baseA;
    request.baseYawRate = clip((ref.yaw_radps - tracking.command.yaw_radps) / dt, p.yawAccel);
    current.headingError = clip(current.headingError + dt * (o.yaw_radps - ref.yaw_radps), .25);
    request.heading = current.headingError;
    request.profile = profile;
    request.accel = info.accel;
    request.path = path;
    request.tilt = info.desiredPitch;
    request.tiltRate = tiltRate;
    request.integral = yawIntegral;
    request.lastV = info.demandV;
    request.lastYaw = info.demandYaw;
    request.previousCorrection = tracking.correction;
    request.priorA = tracking.lastA;
    request.priorYawRate = tracking.lastYawRate;
    request.sent = Clock::now();
    auto answer =
        current.exchange(request, o.ball.axis_valid[0] && o.ball.axis_valid[1] && !info.limited);
    auto &report = info.prediction;
    report = answer.trace;
    return {answer.delta, report.status == SolveStatus::Solved};
}

void OuterServo::reset(const Reset &metadata) noexcept {
    Classical::reset(metadata);
    tracking = {};
    move = {};
}
void OuterServo::outer(const Observation &o) noexcept {
    auto &current = tracking;
    auto &report = info.prediction;
    const bool fixed = stage == Stage::M2;
    MotionCommand ref = fixed ? MotionCommand{} : shape(o);
    const double accel = stress || brake ? p.aStress : p.aNom;
    const double jerk = brake ? 8 : p.jerk;
    const double vmax = stress ? p.vStress : p.vNom;
    const double baseA = clip((ref.forward_mps - current.command.forward_mps) / dt, accel);
    const auto estimated = compensate(o);
    move = propose(estimated, ref, baseA);
    const bool ok = move.valid;
    current.blend = std::clamp(current.blend + (ok ? .25 : -.25), 0., 1.);
    report.blend = current.blend;
    const auto &u = move.delta;
    // At a manual stop an optical edge change can repeatedly move the base.
    // After driving, fade out the MPC motion offsets and soften the tray correction
    // near equilibrium. Balance, disturbance rejection and acceleration limits stay on.
    double rest = 0;
    if (p.enhanced && stage == Stage::Drive && (o.reference.forward_mps || o.reference.yaw_radps))
        current.drove = true;
    if (current.drove && ok && ref.forward_mps == 0 && ref.yaw_radps == 0) {
        double level = std::max({std::abs(o.forward_mps) / .10, std::abs(o.pitch_rate) / .20,
                                 std::abs(o.yaw_radps) / .20, eigen(o.ball.xy).norm() / .012,
                                 eigen(o.ball.velocity).norm() / .06});
        rest = std::clamp(2. - 2 * level, 0., 1.);
    }
    if (!fixed) {
        // First move only. The common shapers enforce physical command bounds
        // even when the QP had to pay slack or a solve missed its deadline.
        double delta = info.demandV - current.command.forward_mps;
        double targetV =
            ref.forward_mps + (ok ? (.95 * delta + dt * clip(u[0], .35)) * current.blend : 0.);
        // Only allocate unused jerk to MPC corrections on the fast profile.
        // Delaying a saturated acceleration ramp also delays the braking ramp.
        if (p.adaptive && stress) {
            double headroom = std::clamp(1. - std::abs(baseA - current.lastA) / (dt * jerk), 0., 1.);
            // Keep the previous offset continuous. Forcing it to zero in one
            // tick produces a speed limit cycle when the jerk bound is active.
            targetV = ref.forward_mps + delta +
                      headroom * dt * ((ok ? clip(u[0], .35) * current.blend : 0.) - 5. * delta);
        }
        double targetYaw = ref.yaw_radps + (ok ? clip(u[1], .08) * current.blend : 0.);
        // The commanded point is already moving. Bound the stopping distance
        // to the speed envelope, not to the next 10 ms reference sample.
        auto advance = [](double value, double &rate, double target, double vmax, double amax,
                          double jerk) {
            auto brake = [&](double distance) {
                double half = jerk * dt * .5;
                return std::min(amax, std::sqrt(2 * jerk * std::max(0., distance) + half * half) - half);
            };
            double desired =
                std::clamp((target - value) / dt, -brake(vmax + value), brake(vmax - value));
            rate += clip(desired - rate, dt * jerk);
            return clip(value + dt * rate, vmax);
        };
        targetV *= 1 - rest;
        targetYaw *= 1 - rest;
        current.targetYaw = targetYaw;
        MotionCommand cmd{
            advance(info.demandV, current.lastA, targetV, vmax, accel, jerk),
            advance(info.demandYaw, current.lastYawRate, targetYaw, p.yawNom, p.yawAccel, p.yawJerk)};
        track(o, cmd);
    }
    current.command = ref;
    V2 safe = feedback(estimated);
    V2 center = {info.accel[0] + pivotCorrection, info.accel[1]};
    for (int i = 0; i < 2; i++) {
        double fallback = (safe[i] - center[i]) / p.g;
        double chosen = ok ? fallback + current.blend * (clip(u[2 + i], .16) - fallback) : fallback;
        chosen *= 1 - .6 * rest;
        current.correction[i] += clip(chosen - current.correction[i], p.jointSpeed * dt);
        correction[i] = center[i] + p.g * current.correction[i];
    }
    report.action = {current.lastA, info.demandYaw, correction.x() / p.g, correction.y() / p.g};
}
} // namespace traybot
