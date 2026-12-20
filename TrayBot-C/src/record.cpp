#include "tb/eval.hpp"
#include "tb/mpc.hpp"
#include <charconv>
#include <iomanip>
#include <openssl/evp.h>
namespace traybot {
std::string digest(const fs::path &f) {
    std::ifstream in(f, std::ios::binary);
    require(in.good(), "hash: " + f.string());
    std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(), EVP_MD_CTX_free);
    require(ctx && EVP_DigestInit_ex(ctx.get(), EVP_sha256(), nullptr) == 1, "SHA-256 init");
    char buf[32768];
    while (in.read(buf, sizeof buf) || in.gcount())
        require(EVP_DigestUpdate(ctx.get(), buf, in.gcount()) == 1, "SHA-256");
    unsigned char hash[EVP_MAX_MD_SIZE];
    unsigned n = 0;
    require(in.eof() && EVP_DigestFinal_ex(ctx.get(), hash, &n) == 1, "SHA-256 read");
    std::ostringstream s;
    s << std::hex << std::setfill('0');
    for (unsigned i = 0; i < n; i++)
        s << std::setw(2) << int(hash[i]);
    return s.str();
}
Snapshot snapshot(const Frame &f, const Params &p) noexcept {
    Snapshot s;
    auto &t = f.truth;
    s.t = seconds(f.t + f.dt);
    s.qpos = f.qpos;
    s.qvel = f.qvel;
    s.torque = values(f.applied);
    for (int i = 0; i < 4; i++)
        s.capacity[i] = (i < 2 ? p.wheel : p.gimbal).capacity(f.rates[i], values(f.request)[i]);
    s.ball = t.ball;
    s.measured = f.ir.measured;
    s.estimated = f.obs.ball.xy;
    s.angle = t.angle;
    s.absolute = t.absolute;
    s.pitch = t.pitch;
    s.speed = t.forward;
    s.yaw = t.yaw;
    s.speedCmd = f.obs.reference.forward_mps;
    s.yawCmd = f.obs.reference.yaw_radps;
    s.age =
        f.obs.ball.last_measurement.valid ? seconds(f.t - f.obs.ball.last_measurement.sample_us) : -1;
    s.valid = f.ir.validMask;
    s.flags = t.budget | (f.info.guarded ? Snapshot::guarded : 0u);
    for (int i = 0; i < 160; i++) {
        if (f.scan.along_y[i])
            s.mask[i / 32] += double(1U << (i % 32));
        if (f.scan.along_x[i])
            s.mask[5 + i / 32] += double(1U << (i % 32));
    }
    return s;
}
Recorder::Recorder(const fs::path &dir, const Params &p, size_t capacity)
    : params(p), ring(capacity), telemetry(dir / "telemetry.csv"), events(dir / "events.csv"),
      replay(dir / "replay.bin", std::ios::binary), curtain(dir / "ir.csv"), plans(dir / "mpc.csv") {
    plans << "t_us,source_us,status,solve_us,iterations,residual,objective,blend,accel,yaw_cmd,nx,ny,"
             "ball_slack_m,speed_slack_mps,angle_slack_rad,rate_slack_radps,accel_slack_mps2,torque_"
             "slack_Nm,jerk_slack_mps3,angular_slack_radps2,"
             "v_10,w_10,pitch_10,qp_10,qr_10,bx_10,by_10,v_400,w_400,pitch_400,qp_400,qr_400,bx_400,by_"
             "400,turnaround_us,submitted\n"
          << std::setprecision(12);
    require(telemetry && events && replay && curtain && plans, "cannot open logs");
    replay.write("TBV1REP1", 8);
    curtain << "sample_us,available_us,drop,along_y_0_to_159,along_x_0_to_159,truth_x,truth_y\n"
            << std::setprecision(14);
    events << "t_us,event,detail\n";
    telemetry << "t_us,end_us,pitch,lean,forward,yaw,x,y,ball_x,ball_y,ball_z,ball_vx,ball_vy,abs_pitch,"
                 "abs_roll,q_pitch,q_roll,"
                 "ref_v,ref_yaw,desired_pitch,desired_qp,desired_qr,ff_x,ff_y,estimate_pitch,estimate_v,"
                 "estimate_yaw,estimate_s,"
                 "est_x,est_y,est_vx,est_vy,meas_x,meas_y,mask,ir_sample_us,ir_available_us,age_us,"
                 "width_x,width_y,truncated_x,truncated_y,"
                 "ir_delivered,ir_sampled,ir_truth_x,ir_truth_y,pre_x,pre_y,pre_vx,pre_vy,"
                 "req_L,req_R,req_P,req_T,lim_L,lim_R,lim_P,lim_T,tau_L,tau_R,tau_P,tau_T,"
                 "rate_L,rate_R,rate_P,rate_T,slip_L,slip_R,normal_L,normal_R,force,body_w,body_a,axle_"
                 "a,pivot_a,joint_w,joint_a,budget,degraded,limited,"
                 "imu_us,B_gx,B_gy,B_gz,B_fx,B_fy,B_fz,T_gx,T_gy,T_gz,T_fx,T_fy,T_fz,enc_L,enc_R,enc_P,"
                 "enc_T,enc_rate_L,enc_rate_R,enc_rate_P,enc_rate_T,"
                 "pre_pitch,estimate_valid_x,estimate_valid_y,demand_v,demand_yaw,gyro_fk_error,"
                 "axle_z,roll,wheel_L_x,wheel_R_x,wheel_L_y,wheel_R_y,inertial,estimate_roll,"
                 "load_est_Nm,axial_mps2,lateral_mps2,unloading_est,spin_trim_L,spin_trim_R,push_X_N,"
                 "push_Y_N,descent_L_Nm,descent_R_Nm,wheel_touch_L,wheel_touch_R,support_valid,"
                 "residual_valid,est_load_L_N,est_load_R_N,road_torque_L_Nm,road_torque_R_Nm,"
                 "est_air_L,est_air_R,est_light_L,est_light_R,target_qp,target_qr\n";
    worker = std::thread([this] { consume(); });
}
Recorder::~Recorder() {
    close();
}
void Recorder::close(End end, Us time) {
    done.store(true, std::memory_order_release);
    if (worker.joinable()) {
        worker.join();
        if (end == End::Reset || end == End::Takeover)
            event(time, "end", reason(end));
        telemetry.close();
        events.close();
        replay.close();
        curtain.close();
        plans.close();
        failed = failed || !telemetry || !events || !replay || !curtain || !plans;
    }
}
void Recorder::write(const Frame &f) noexcept {
    if (!ring.push(f))
        ++drops;
}
void Recorder::event(Us time, const std::string &code, const std::string &detail) {
    events << time << ',' << code << ',' << detail << '\n';
}
void Recorder::consume() {
    Frame f;
    unsigned budget = 0;
    bool sat = false, degraded = false;
    int unweighted = 0, recovery = 0;
    while (true) {
        bool final = done.load(std::memory_order_acquire);
        if (!ring.pop(f)) {
            if (final)
                break;
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            continue;
        }
        auto &t = f.truth;
        auto &o = f.obs;
        auto &ir = f.ir;
        int unloading =
            (t.normal[0] < 1) + 2 * (t.normal[1] < 1) + 4 * (t.ballHeight > params.radius + .001);
        if (unweighted != unloading) {
            unweighted = unloading;
            event(f.t, "unload_mask", std::to_string(unweighted));
        }
        auto &rec = f.info.prediction;
        if (rec.status != SolveStatus::Off && params.rate.at(f.t).outer) {
            plans << f.t << ',' << rec.sample << ',' << solverName(rec.status) << ',' << rec.solveUs
                  << ',' << rec.iterations << ',' << rec.residual << ',' << rec.objective << ','
                  << rec.blend;
            auto dump = [&](const auto &a) {
                for (auto x : a)
                    plans << ',' << x;
            };
            dump(rec.action);
            dump(rec.slack);
            dump(rec.near);
            dump(rec.far);
            plans << ',' << rec.turnaroundUs << ',' << rec.submitted << '\n';
        }
        if (f.sampled) {
            auto &b = f.generated;
            curtain << b.time.sample_us << ',' << b.time.available_us << ',' << f.dropped;
            for (auto *axis : {&b.along_y, &b.along_x}) {
                curtain << ',';
                for (int i = 0; i < 160; i++)
                    curtain << ((*axis)[i] ? '1' : '0');
            }
            curtain << ',' << f.sampledTruth[0] << ',' << f.sampledTruth[1] << '\n';
        }
        if (t.budget != budget) {
            event(f.t, "budget_mask", std::to_string(t.budget));
            budget = t.budget;
        }
        if ((f.request != f.applied) != sat) {
            sat = !sat;
            event(f.t, "saturation", std::to_string(sat));
        }
        if (f.info.degraded != degraded) {
            degraded = f.info.degraded;
            event(f.t, "degraded", std::to_string(degraded));
        }
        int active = f.info.steeringRecovery + 2 * f.info.brakingRecovery + 4 * f.info.rollRecovery +
                     8 * f.info.pitchRecovery + 16 * f.info.loadResponse;
        if (active != recovery) {
            recovery = active;
            event(f.t, "recovery_mask", std::to_string(active));
        }
        if (f.end != End::None)
            event(f.t + f.dt, "end", reason(f.end));
        char buf[8192];
        char *pos = buf;
        bool overflow = false;
        auto scalar = [&](auto x) {
            if (pos > buf + sizeof(buf) - 64) {
                overflow = true;
                return;
            }
            if constexpr (std::is_floating_point_v<decltype(x)>)
                pos = std::to_chars(pos, buf + sizeof buf, x, std::chars_format::general, 12).ptr;
            else
                pos = std::to_chars(pos, buf + sizeof buf, +x).ptr;
            if (pos >= buf + sizeof(buf)) {
                overflow = true;
                return;
            }
            *pos++ = ',';
        };
        auto cols = [&](auto... args) { (scalar(args), ...); };
        auto array = [&](auto a) {
            for (auto x : a)
                scalar(x);
        };
        cols(f.t, f.t + f.dt, t.pitch, t.lean, t.forward, t.yaw, t.x, t.y);
        array(t.ball);
        scalar(t.ballHeight);
        array(t.velocity);
        array(t.absolute);
        array(t.angle);
        cols(o.reference.forward_mps, o.reference.yaw_radps, f.info.desiredPitch);
        array(f.info.angles);
        array(f.info.accel);
        cols(o.pitch_rad, o.forward_mps, o.yaw_radps, o.distance_m);
        array(o.ball.xy);
        array(o.ball.velocity);
        array(ir.measured);
        cols(ir.validMask, ir.ir.sample_us, ir.ir.available_us,
             o.ball.last_measurement.valid ? f.t - o.ball.last_measurement.sample_us : -1);
        array(ir.width);
        array(ir.truncated);
        cols(ir.delivered, f.sampled);
        array(f.scanTruth);
        array(f.preBall);
        array(f.preVelocity);
        array(values(f.request));
        array(values(f.limited));
        array(values(f.applied));
        array(f.rates);
        array(t.slip);
        array(t.normal);
        cols(t.ballForce, t.bodyRate, t.bodyAccel, t.axleAccel, t.pivotAccel, t.jointRate, t.jointAccel,
             t.budget, f.info.degraded, f.info.limited);
        auto &s = o.sensors;
        scalar(s.body.time.sample_us);
        for (auto &imu : {s.body, s.tray}) {
            array(imu.gyro);
            array(imu.specific_force);
        }
        for (auto &e : {s.wheels, s.gimbal})
            array(e.angle);
        for (auto &e : {s.wheels, s.gimbal})
            array(e.rate);
        cols(f.prePitch, o.ball.axis_valid[0], o.ball.axis_valid[1], f.info.demandV, f.info.demandYaw,
             f.gyroResidual, t.z, t.roll);
        array(t.wheelX);
        array(t.wheelY);
        cols(f.inertial, f.info.bank, f.info.load, f.info.axial, f.info.lateral, f.info.unloading);
        array(f.info.spinTrim);
        array(f.truth.push);
        array(f.info.descentDrive);
        array(t.wheelTouch);
        const auto &support = f.info.support;
        cols(support.valid, support.torqueValid);
        array(support.load);
        array(support.roadTorque);
        array(support.airborne);
        array(support.light);
        array(f.info.trayTarget);
        if (overflow) {
            failed = true;
            continue;
        }
        pos[-1] = '\n';
        telemetry.write(buf, pos - buf);
        auto snap = snapshot(f, params);
        replay.write(reinterpret_cast<const char *>(&snap), sizeof snap);
        ++written;
    }
    if (budget)
        event(f.t + f.dt, "budget_mask", "0");
    if (sat)
        event(f.t + f.dt, "saturation", "0");
}
} // namespace traybot
