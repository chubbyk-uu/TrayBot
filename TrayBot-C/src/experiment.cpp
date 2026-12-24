#include "tb/experiment.hpp"
namespace traybot {
void Cost::add(const Frame &f, bool motor, double period) noexcept {
    auto &t = f.truth;
    double dt = seconds(f.dt);
    auto sq = [](double v) { return v * v; };
    ball += eigen(t.ball).squaredNorm() * dt;
    ballSpeed += eigen(t.velocity).squaredNorm() * dt;
    tilt += sq(t.lean) * dt;
    speed += sq(t.forward - f.obs.reference.forward_mps) * dt;
    yaw += sq(t.yaw - f.obs.reference.yaw_radps) * dt;
    auto a = values(f.applied), prev = values(f.obs.previous_applied);
    for (int i = 0; i < 4; ++i) {
        torque += sq(a[i]) * dt;
        if (motor)
            slew += sq(a[i] - prev[i]) / period;
        saturations[i] += f.saturated(i) * dt;
        double work = a[i] * f.rates[i] * dt;
        (work > 0 ? positive : negative)[i] += work;
    }
    touches += t.rim;
    falls += f.end == End::Angle || f.end == End::Ground;
}
Environment::Environment(const Model &sim, bool observe, PhysicsStep step)
    : model(sim), d(sim.data()), reuseForward(step == PhysicsStep::ReuseForward),
      observeTilt(observe) {
    if (reuseForward)
        require(model.m->opt.integrator == mjINT_IMPLICITFAST && !model.m->nplugin &&
                    !mjcb_control && !mjcb_passive && !mjcb_contactfilter && !mjcb_sensor &&
                    !mjcb_act_dyn && !mjcb_act_gain && !mjcb_act_bias,
                "forward reuse requires the callback-free implicitfast model");
    sphereGeom = index(model.m.get(), mjOBJ_GEOM, "ball");
    sphereV = model.fixture == Fixture::Locked || model.fixture == Fixture::FixedBall
                  ? -1
                  : model.m->jnt_dofadr[index(model.m.get(), mjOBJ_JOINT, "sphere")];
}
ResetResult Environment::reset(const Params &params, const Scenario &sc, double initialTrayRoll) {
    p = params;
    scenario = sc;
    require(sc.duration > 0 && sc.duration % p.rate.dt == 0, "invalid duration");
    require(model.m->opt.timestep == seconds(p.rate.dt), "simulation clock mismatch");
    require((sc.stage == Stage::ChassisTraining && model.fixture == Fixture::FixedBall) ||
                (sc.stage == Stage::M1 && model.fixture == Fixture::Locked) ||
                (sc.stage == Stage::M2 && model.fixture == Fixture::Base) ||
                ((sc.stage == Stage::M3 || sc.stage == Stage::M4 || sc.stage == Stage::Drive) &&
                 model.fixture == Fixture::Free),
            "wrong fixture");
    model.reset(d.get(), p, sc.tilt, eigen(sc.offset), initialTrayRoll);
    times.clear();
    times.reserve(sc.duration / p.rate.dt);
    obs = {};
    limited = {};
    previousRequest = {};
    attitude = {};
    frame = {};
    pending = {};
    counts = {};
    end = End::None;
    firstTilt = -1;
    warning = -1;
    filter = {};
    queued = 0;
    latest = {};
    beams = {};
    opticalTruth = {};
    // Keep the original initial conditions for paired trials. Sensor streams
    // must not reuse the draws that selected the initial ball offset and tilt.
    if (sc.legacySensors) {
        rng.seed(sc.seed);
    } else {
        auto seed = [&](std::mt19937_64 &engine, uint32_t domain) {
            std::seed_seq seq{uint32_t(sc.seed), uint32_t(sc.seed >> 32), domain};
            engine.seed(seq);
        };
        seed(rng, 1);
        seed(dropRng, 2);
        seed(edgeRng, 3);
    }
    sample();
    return {obs, {sc.seed, p.H}, p.rate};
}
void Environment::scan() noexcept {
    V3 local = rotation(d->xmat, model.tray).transpose() *
               (xyz(d->xpos, model.ball) - xyz(d->site_xpos, model.center));
    auto draw = [&](std::mt19937_64 &stream) {
        return std::generate_canonical<double, 53>(scenario.legacySensors ? rng : stream);
    };
    Us variation = std::llround((2 * draw(rng) - 1) * scenario.jitter);
    Stamp s{obs.now_us, obs.now_us + std::max(Us(0), p.latency + variation), true};
    auto b = intersect(p, local, s);
    pending.sampled = true;
    pending.generated = b;
    pending.sampledTruth = pairOf(local.head<2>());
    // Reserve four draws per scan, including dropped scans, so that changing
    // the dropout rate does not shift all subsequent edge errors.
    std::array<double, 4> errors{};
    if (!scenario.legacySensors)
        for (double &value : errors)
            value = draw(edgeRng);
    size_t edge = 0;
    if (draw(dropRng) < scenario.drop) {
        ++counts.dropped;
        pending.dropped = true;
        return;
    }
    for (auto *bits : {&b.along_y, &b.along_x}) {
        for (int i = 0; i < 160; i++)
            if ((*bits)[i]) {
                if ((scenario.legacySensors ? draw(rng) : errors[edge]) < scenario.edgeError)
                    bits->reset(i);
                break;
            }
        ++edge;
        for (int i = 159; i >= 0; i--)
            if ((*bits)[i]) {
                if ((scenario.legacySensors ? draw(rng) : errors[edge]) < scenario.edgeError)
                    bits->reset(i);
                break;
            }
        ++edge;
    }
    if (scanFault.axes && s.sample_us >= scanFault.begin && s.sample_us < scanFault.end) {
        if (scanFault.axes & 1)
            b.along_y.reset();
        if (scanFault.axes & 2)
            b.along_x.reset();
    }
    pending.generated = b;
    if (queued == queue.size()) {
        end = End::Numeric;
        return;
    }
    // Fixed storage, stable ordering by arrival time.
    size_t pos = queued++;
    while (pos > 0 && queue[pos - 1].scan.time.available_us > s.available_us) {
        queue[pos] = queue[pos - 1];
        --pos;
    }
    queue[pos] = {b, pairOf(local.head<2>())};
}
void Environment::deliver(bool consume) noexcept {
    latest.delivered = false;
    while (consume && queued && queue[0].scan.time.available_us <= obs.now_us) {
        ++counts.arrivals;
        auto &packet = queue[0];
        switch (filter.ingest(p, packet.scan, obs.now_us, latest)) {
        case Arrival::Future:
            end = End::Numeric;
            break;
        case Arrival::Late:
            ++counts.late;
            break;
        case Arrival::Duplicate:
            ++counts.duplicate;
            break;
        case Arrival::Invalid:
            ++counts.invalid;
            [[fallthrough]];
        case Arrival::Accepted:
            beams = packet.scan;
            opticalTruth = packet.truth;
            for (int k = 0; k < 2; k++)
                if ((latest.validMask & (1 << k)) && std::abs(opticalTruth[k]) <= .15) {
                    double mm = (latest.measured[k] - opticalTruth[k]) * 1000.;
                    pending.rawSquares[k] += mm * mm;
                    ++pending.rawCount[k];
                }
            break;
        }
        std::move(queue.begin() + 1, queue.begin() + queued, queue.begin());
        --queued;
    }
    obs.ball = filter.predict(obs.now_us);
    pending.ir = latest;
    pending.scanTruth = opticalTruth;
    pending.scan = beams;
}
void Environment::sample() noexcept {
    start = Clock::now();
    timing = {};
    pending = {};
    Due due = p.rate.at(obs.now_us);
    counts.motors += due.actuator;
    counts.imu += due.imu_encoder;
    counts.inner += due.inner;
    counts.ir += due.ir && scenario.stage != Stage::M1;
    counts.outer += due.outer;
    if (due.imu_encoder) {
        Stamp stamp{obs.now_us, obs.now_us, true};
        auto &s = obs.sensors;
        s.body.time = s.tray.time = s.wheels.time = s.gimbal.time = stamp;
        auto read = [&](Vec3 &out, int channel) {
            std::copy_n(d->sensordata + model.sensors[channel], 3, out.begin());
        };
        read(s.body.gyro, 0);
        read(s.body.specific_force, 1);
        read(s.tray.gyro, 2);
        read(s.tray.specific_force, 3);
        for (int i = 0; i < 4; ++i) {
            auto &a = model.axes[i];
            if (a.joint < 0)
                continue;
            auto &e = i < 2 ? s.wheels : s.gimbal;
            e.angle[i % 2] = d->qpos[a.q];
            e.rate[i % 2] = d->qvel[a.v];
        }
    }
    if (scenario.stage != Stage::M1 && due.ir)
        scan();
    auto sensed = Clock::now();
    timing.sense = micros(start, sensed);
    if (p.study == ControlStudy::Observer && obs.now_us > 0)
        attitude.accumulate(obs.previous_applied, p.rate.dt);
    if (due.imu_encoder)
        attitude.update(p, obs);
    if (p.enhanced && due.imu_encoder && scenario.stage != Stage::M1)
        filter.observe(p, obs.sensors.tray, obs.now_us);
    pending.inertial = attitude.inertial(obs.now_us);
    // On each motor tick, consume the IMU first, then all available scans.
    // A half integration step only holds the last controller observation.
    if (scenario.stage != Stage::M1)
        deliver(scenario.legacySensors || due.actuator);
    if (due.outer && (scenario.stage == Stage::M3 || scenario.stage == Stage::M4 ||
                      scenario.stage == Stage::ChassisTraining))
        obs.reference = trajectory(p, scenario, obs.now_us);
    pending.prePitch = obs.now_us ? frame.truth.pitch : scenario.tilt;
    if (due.imu_encoder) {
        auto &s = obs.sensors;
        // Independent FK vs tray gyro residual, expressed in the tray frame.
        V3 w = Eigen::Map<const V3>(s.body.gyro.data());
        V3 predicted =
            rx(-s.gimbal.angle[1]) * (ry(-s.gimbal.angle[0]) * w + V3::UnitY() * s.gimbal.rate[0]) +
            V3::UnitX() * s.gimbal.rate[1];
        pending.gyroResidual = (predicted - Eigen::Map<const V3>(s.tray.gyro.data())).norm();
    }
    pending.preBall = obs.now_us ? frame.truth.ball : scenario.offset;
    pending.preVelocity = frame.truth.velocity;
    timing.estimate = micros(sensed, Clock::now());
}
void Environment::contact() noexcept {
    auto &t = frame.truth;
    for (int i = 0; i < d->ncon; ++i) {
        const auto &c = d->contact[i];
        auto other = [&](int geom) {
            return c.geom[0] == geom ? c.geom[1] : c.geom[1] == geom ? c.geom[0] : -1;
        };
        int g = other(sphereGeom), ground = model.touchingGround(c);
        if (c.dist <= 0 && std::find(model.rim.begin(), model.rim.end(), g) != model.rim.end())
            t.rim = true;
        if (ground != -1 && ground != model.wheels[0] && ground != model.wheels[1] && c.dist <= 0 &&
            !t.ground) {
            t.ground = true;
            t.groundGeom = ground;
        }
        if (c.dist <= 0 && ground != -1)
            for (int j = 0; j < 2; ++j)
                t.wheelTouch[j] |= ground == model.wheels[j];
        if (c.efc_address < 0)
            continue;
        double w[6];
        mj_contactForce(model.m.get(), d.get(), i, w);
        if (g != -1)
            t.ballForce += xyz(w).norm();
        for (int j = 0; j < 2; j++)
            if (ground >= 0 && ground == model.wheels[j]) {
                t.normal[j] += w[0];
                if (model.finiteRoad() && w[0] > 0) {
                    // Contact-frame constraint velocity at t. The wheel bottom in the
                    // world Z direction is generally not the contact point on a ramp.
                    double twist[6];
                    mj_objectVelocity(model.m.get(), d.get(), mjOBJ_GEOM, ground, twist, 0);
                    V3 r = xyz(c.pos) - xyz(d->geom_xpos, ground);
                    V3 v = xyz(twist + 3) + xyz(twist).cross(r);
                    t.slip[j] = std::max(t.slip[j], v.cross(xyz(c.frame)).norm());
                }
            }
    }
}
void Environment::truth() noexcept {
    auto &t = frame.truth;
    M3 body = rotation(d->xmat, model.base);
    double yaw = std::atan2(body(1, 0), body(0, 0));
    M3 heading = rz(yaw);
    t.x = xyz(d->xpos, model.base).x();
    t.y = xyz(d->xpos, model.base).y();
    t.z = xyz(d->xpos, model.base).z();
    t.roll = std::atan2(body(2, 1), body(2, 2));
    t.pitch = std::asin(clip(-body(2, 0), 1));
    t.lean = std::acos(clip(body(2, 2), 1));
    if (model.axes[0].joint >= 0) {
        t.forward = heading.col(0).dot(xyz(d->qvel));
        t.yaw = (body * xyz(d->qvel + 3)).z();
        for (int i = 0; i < 2; i++) {
            auto center = xyz(d->geom_xpos, model.wheels[i]);
            t.wheelX[i] = center.x();
            t.wheelY[i] = center.y();
            if (model.finiteRoad())
                continue;
            double v[6];
            mj_objectVelocity(model.m.get(), d.get(), mjOBJ_GEOM, model.wheels[i], v, 0);
            V3 contactV = xyz(v + 3) + xyz(v).cross(-p.r * V3::UnitZ());
            t.slip[i] = contactV.head<2>().norm();
        }
    }
    M3 plate = rotation(d->xmat, model.tray);
    V3 delta = xyz(d->xpos, model.ball) - xyz(d->site_xpos, model.center);
    V3 local = plate.transpose() * delta;
    t.ball = pairOf(local.head<2>());
    t.ballHeight = local.z();
    if (sphereV >= 0) {
        double v[6];
        mj_objectVelocity(model.m.get(), d.get(), mjOBJ_SITE, model.center, v, 0);
        t.velocity = pairOf(
            (plate.transpose() * (xyz(d->qvel + sphereV) - xyz(v + 3) - xyz(v).cross(delta))).head<2>());
    }
    V3 n = heading.transpose() * plate.col(2);
    t.absolute = {std::atan2(n.x(), n.z()), -std::asin(clip(n.y(), 1))};
    for (int k = 2; k < 4; k++) {
        auto &a = model.axes[k];
        if (a.joint < 0)
            continue;
        t.angle[k - 2] = d->qpos[a.q];
        t.jointRate = std::max(t.jointRate, std::abs(d->qvel[a.v]));
    }
    auto check = [&](double value, double max, Budget b) {
        if (value > max + 1e-9)
            t.budget |= b;
    };
    check(t.lean, p.bodyLimit, Lean);
    check(t.bodyRate, p.bodyRate, BodyW);
    check(t.bodyAccel, p.bodyAccel, BodyA);
    check(t.axleAccel, p.axleAccel, AxleA);
    check(t.ballForce, p.ballForce, Contact);
    check(t.pivotAccel, pivotLimit(p), PivotA);
    check(eigen(t.angle).cwiseAbs().maxCoeff(), p.soft, JointAngle);
    check(t.jointRate, p.jointSpeed, JointW);
    check(t.jointAccel, p.jointAccel, JointA);
    check(eigen(t.ball).cwiseAbs().maxCoeff(), p.clear / 2 - p.radius, BallPos);
    // Contacts born exactly on the final state take priority over the time limit.
    for (int i = 0; i < d->ncon; i++) {
        const auto &c = d->contact[i];
        if (c.dist > 0)
            continue;
        int other = c.geom[0] == sphereGeom ? c.geom[1] : c.geom[1] == sphereGeom ? c.geom[0] : -1;
        if (std::find(model.rim.begin(), model.rim.end(), other) != model.rim.end())
            t.rim = true;
        int ground = model.touchingGround(c);
        if (ground >= 0 && ground != model.wheels[0] && ground != model.wheels[1] && !t.ground) {
            t.ground = true;
            t.groundGeom = ground;
        }
    }
    if (t.lean > 35 * deg && firstTilt < 0)
        firstTilt = obs.now_us;
    auto invalid = [](const double *data, int count) {
        return std::any_of(data, data + count, [](double x) { return mju_isBad(x); });
    };
    for (int i = 0; i < mjNWARNING; ++i)
        if (d->warning[i].number) {
            warning = i;
            break;
        }
    if (warning >= 0 || invalid(d->qpos, model.m->nq) || invalid(d->qvel, model.m->nv) ||
        invalid(d->qacc, model.m->nv) || invalid(t.normal.data(), t.normal.size()) ||
        invalid(d->qfrc_actuator, model.m->nv) ||
        !std::isfinite(t.lean + local.norm() + t.forward + t.yaw + d->time) ||
        std::abs(d->time - seconds(obs.now_us)) > 1e-6)
        end = End::Numeric;
    else if (t.rim && !trainingContinueRim)
        end = End::Rim;
    else if (local.z() < 0 || local.head<2>().cwiseAbs().maxCoeff() > p.clear / 2 + p.radius)
        end = End::Lost;
    else if (t.ground)
        end = End::Ground;
    else if (!observeTilt && firstTilt >= 0)
        end = End::Angle;
    // In free flight beyond the finite arena the ball can fall with the deck.
    // Neither the local ball radius nor the lean angle reliably detects that exit.
    else if (model.arena && (std::abs(t.wheelX[0]) > 30 || std::abs(t.wheelX[1]) > 30 ||
                             std::abs(t.wheelY[0]) > 30 || std::abs(t.wheelY[1]) > 30))
        end = End::OffMap;
    else if (obs.now_us >= scenario.duration)
        end = End::Time;
}
MotorCommand residualRequest(MotorCommand base, MotorCommand clipped, MotorCommand delta) noexcept {
    auto u = values(base), c = values(clipped), d = values(delta);
    // Keep the original request (and its saturation diagnostics) on untouched axes.
    for (int i = 0; i < 4; ++i)
        if (d[i] != 0)
            u[i] = c[i] + d[i];
    return motorsOf(u);
}
MotorCommand driveTorque(const Params &p, MotorCommand limited, MotorCommand old,
                         const std::array<double, 4> &rates, double retention) noexcept {
    if (retention <= 0)
        return limited;
    limited.pitch += retention * (old.pitch - limited.pitch);
    limited.roll += retention * (old.roll - limited.roll);
    return applyLimits(p, limited, rates);
}
void Environment::integrate(MotorCommand input, const ControlInfo &info,
                            const MotorCommand *delta) noexcept {
    auto integrationStart = Clock::now();
    const bool actuator = p.rate.at(obs.now_us).actuator;
    // Sample the diagnostics at the same boundary as the motor request.
    // Read the held data before replacing frame with the pending observation.
    pending.info = actuator ? info : frame.info;
    frame = pending;
    frame.t = obs.now_us;
    frame.dt = p.rate.dt;
    frame.obs = obs;
    auto &m = model.m;
    for (int i = 0; i < 4; i++) {
        const auto &a = model.axes[i];
        if (a.v >= 0)
            frame.rates[i] = d->qvel[a.v];
    }
    if (actuator) {
        frame.request = input;
        limited = applyLimits(p, input, frame.rates);
        if (delta) {
            frame.request = residualRequest(input, limited, *delta);
            limited = applyLimits(p, frame.request, frame.rates);
        }
        // Exact first-order torque response sampled on the motor clock. Keep
        // the pre-lag limit for diagnostics and enforce the current speed envelope
        // again if the available torque has fallen since the previous tick.
        auto drive = driveTorque(p, limited, obs.previous_applied, frame.rates, model.gimbalRetention);
        for (int i = 0; i < 4; i++) {
            auto &a = model.axes[i];
            if (a.motor >= 0)
                d->ctrl[a.motor] = values(drive)[i];
        }
    } else
        frame.request = previousRequest;
    previousRequest = frame.request;
    frame.limited = limited;
    auto t0 = Clock::now();
    V3 preW = model.axes[0].joint >= 0 ? V3(xyz(d->qvel + 3)) : V3::Zero();
    if (model.pulse.enabled()) {
        // A fixed, open-loop test load at the gimbal support on F. Its sign,
        // magnitude and duration never depend on the robot's response.
        mju_zero(d->qfrc_applied, m->nv);
        if (frame.t >= model.pulse.onset && frame.t < model.pulse.onset + Pulse::duration) {
            frame.truth.push = model.pulse.force;
            double force[3] = {model.pulse.force[0], model.pulse.force[1], 0};
            mj_applyFT(m.get(), d.get(), force, nullptr, d->xpos + 3 * model.pitch, model.base,
                       d->qfrc_applied);
        }
    }
    if (reuseForward) {
        // Model::reset and the end of every integration run mj_forward for
        // sensors. No qpos/qvel changes since then, only ctrl and applied force.
        // Recompute actuation, acceleration and constraints with the NEW input.
        mj_checkPos(m.get(), d.get());
        mj_checkVel(m.get(), d.get());
        mj_step2(m.get(), d.get());
    } else {
        mj_step(m.get(), d.get());
    }
    ++counts.steps;
    // mj_step advances qpos/qvel; constraint forces and qacc still describe [t,t+dt).
    contact();
    std::array<double, 4> torque{};
    auto &t = frame.truth;
    for (int i = 0; i < 4; i++) {
        auto &a = model.axes[i];
        if (a.v < 0)
            continue;
        torque[i] = d->qfrc_actuator[a.v];
        if (i >= 2)
            t.jointAccel = std::max(t.jointAccel, std::abs(d->qacc[a.v]));
    }
    if (model.axes[0].joint >= 0) {
        t.bodyAccel = xyz(d->qacc + 3).norm();
        t.axleAccel = xyz(d->qacc).norm();
        V3 w = rotation(d->xmat, model.base) * preW;
        t.bodyRate = w.norm();
        V3 r = xyz(d->xpos, model.pitch) - xyz(d->xpos, model.base);
        t.pivotAccel = (xyz(d->qacc) + (rotation(d->xmat, model.base) * xyz(d->qacc + 3)).cross(r) +
                        w.cross(w.cross(r)))
                           .norm();
    }
    frame.applied = motorsOf(torque);
    obs.previous_applied = frame.applied;
    obs.now_us += p.rate.dt;
    mj_forward(m.get(), d.get());
    timing.physics = micros(t0, Clock::now());
    std::copy_n(d->qpos, m->nq, frame.qpos.begin());
    std::copy_n(d->qvel, m->nv, frame.qvel.begin());
    truth();
    timing.step =
        timing.sense + timing.estimate + timing.control + micros(integrationStart, Clock::now());
    if (p.rate.at(frame.t).outer)
        timing.solve = frame.info.prediction.solveUs;
    times.push_back(timing);
    if (end == End::None)
        sample();
    // A queue fault in sample() belongs to this same boundary.
    frame.end = end;
    if (sink) {
        const auto writeStart = Clock::now();
        sink->write(frame);
        times.back().step += micros(writeStart, Clock::now());
    }
}
StepResult Environment::step(MotorCommand action, int K, const ControlInfo &info,
                             const MotorCommand *delta) {
    if (K <= 0)
        throw std::invalid_argument("step K must be positive");
    for (auto a : values(action))
        if (!std::isfinite(a))
            throw std::invalid_argument("nonfinite action");
    if (delta)
        for (auto a : values(*delta))
            if (!std::isfinite(a))
                throw std::invalid_argument("nonfinite residual");
    StepResult r;
    while (r.steps < K && end == End::None) {
        integrate(action, info, delta);
        r.cost.add(frame, p.rate.at(frame.t).actuator, seconds(p.rate.motor));
        ++r.steps;
    }
    r.observation = obs;
    r.end = end;
    return r;
}
StepResult Environment::tick(Controller &policy, bool single) {
    if (end != End::None)
        return {obs, {}, end, 0};
    if (!p.rate.at(obs.now_us).actuator)
        return step(previousRequest, 1);
    auto before = Clock::now();
    auto action = policy.update(obs, p.rate.at(obs.now_us));
    timing.control = micros(before, Clock::now());
    auto *c = dynamic_cast<Classical *>(&policy);
    return step(action, single ? 1 : p.rate.motor / p.rate.dt, c ? c->info : ControlInfo{});
}
} // namespace traybot
