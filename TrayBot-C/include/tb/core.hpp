#pragma once
#include "control.hpp"
#include "tb/contact.hpp"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <string_view>

namespace traybot {
constexpr double deg = std::numbers::pi / 180., rpm = 30 / std::numbers::pi;
using V2 = Eigen::Vector2d;
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;
using Gain = Eigen::RowVector4d;
inline M3 ry(double q) {
    return Eigen::AngleAxisd(q, V3::UnitY()).toRotationMatrix();
}
inline M3 rx(double q) {
    return Eigen::AngleAxisd(q, V3::UnitX()).toRotationMatrix();
}
inline M3 rz(double q) {
    return Eigen::AngleAxisd(q, V3::UnitZ()).toRotationMatrix();
}
inline double clip(double v, double limit) {
    return std::clamp(v, -limit, limit);
}
inline double seconds(Us t) {
    return t * 1e-6;
}
struct Rates {
    Us dt{}, motor{}, imu{}, inner{}, ir{}, outer{};
    Due at(Us t) const noexcept {
        return {t % motor == 0, t % imu == 0, t % inner == 0, t % ir == 0, t % outer == 0};
    }
};
struct Motor {
    double limit{}, knee{}, noLoad{}, armature{};
    double capacity(double speed, double request) const noexcept {
        if (speed * request <= 0)
            return limit;
        return limit * std::clamp((noLoad - std::abs(speed)) / (noLoad - knee), 0., 1.);
    }
};
struct Lqr {
    Eigen::Matrix2d D{};
    Eigen::Matrix4d Ad{};
    Eigen::Vector4d Bd{};
    Gain K{};
    double radius{}, residual{};
};
Lqr solveLqr(double mass, double ml, double inertia, double r, double wheelI, double jr, double g,
             double dt);
enum class ControlStudy {
    Default,
    Yaw,
    Steering,
    Impact,
    Observer,
    Gradient,
    Allocation,
    Pivot,
    Coupled
};
inline constexpr std::string_view studyNames[]{
    "default", "yaw", "steering", "impact", "observer", "gradient", "allocation", "pivot", "coupled"};
struct ControlGains {
    static constexpr double profileTime = .120, pivotTime = .055, pivotLimit = 1.3, rollLead = 1.75;
    static constexpr double loadDeadband = .25, dragSpeed = .41;
    double yawP = .85, yawI = .75, yawFF = .11, steering = 1.;
    double response = .017, change = 1.05;
};
enum class ImpactFeedback { Off, Pitch, Weighted };
// Independent V2.2 development trials. Production and archive replay default to V2.1.
struct V22 {
    enum Trial : unsigned {
        Pivot = 1, Reach = 2, NoLead = 4, SportTurn = 8, YawJerk = 16, Profile = 32,
        FadeLead = 64, WorldRoll = 128, FullRollWn = 256,
        // 512 and 1024 are reserved for replaying historical servo travel.
        AngleKeepMpc = 2048, AngleKeepCommand = 4096, AngleAhead = 8192, AngleTarget = 16384,
    };
    unsigned mask{};
    bool has(Trial bit) const noexcept { return (mask & bit) != 0; }
};
struct Params {
    V22 v22{};
    bool adaptive = false, recovery = false;
    Rates rate{};
    Motor wheel{}, gimbal{};
    double H{}, hO{}, r{}, track{}, g{}, surface{}, radius{}, clear{}, pitch{}, beamHeight{}, first{};
    double turnDrag{}, vNom{}, aNom{}, yawNom{}, jerk{}, vStress{}, aStress{};
    double yawAccel{1.}, yawJerk{4.}, lateralAccel{};
    double standardSpeed{};
    bool sportDrive = false, enhanced = false, impactGuard = false;
    ImpactFeedback impactFeedback = ImpactFeedback::Off;
    bool rollingYaw{}, scaledLoad{};
    ControlStudy study{};
    // Differential wheel torque per unit yaw acceleration, including wheel spin.
    double yawEffort{};
    ControlGains gains{};
    void configureStudy(ControlStudy choice) noexcept {
        study = choice;
        gains = {};
        // Reference inertia from the 220 mm assembly. No height/terrain lookup.
        constexpr double reference = .0791918166017316;
        if (!(yawEffort > 0.))
            return;
        const double ratio = yawEffort / reference;
        if (study == ControlStudy::Yaw) {
            gains.response /= ratio;
            gains.change = 1. + (gains.change - 1.) / ratio;
        }
        if (study == ControlStudy::Steering) {
            gains.steering = ratio;
            gains.yawP *= ratio;
            gains.yawI *= ratio;
            gains.yawFF *= ratio;
        }
    }
    double impactScale() const noexcept { return study == ControlStudy::Impact ? wheel.limit / 4. : 1.; }
    double trayScale() const noexcept { return clear / .4; }
    // Load is a longitudinal resisting moment (mass * g * wheel radius * sin(grade)).
    // Preserve the base chassis' grade envelope and leave 25% of rated torque.
    double loadLimit() const noexcept {
        if (!scaledLoad)
            return 6.;
        return std::min(1.5 * wheel.limit, 6. * mass * g * r / (15. * 9.81 * .11));
    }
    // For a solid sphere on a rotating plane, I/(m R^2) = 2/5. The no-slip
    // constraint gives (1 + 2/5) a = (2/5) d(Omega x r)/dt in the lab frame.
    double yawPositionGain() const noexcept { return rollingYaw ? 5. / 7 : 1.; }
    double yawVelocityGain() const noexcept { return rollingYaw ? 12. / 7 : 2.; }
    double servoFrequency() const noexcept { return enhanced ? 39. : 20.; }
    double soft{}, hard{}, jointSpeed{}, jointAccel{}, ml{}, inertia{}, mass{}, wheelI{}, ballMass{},
        offsetMass{};
    Vec2 jointTargetLimit{}; // Servo travel only. Keep the nominal design and warning thresholds.
    double bodyLimit{}, bodyRate{}, bodyAccel{}, axleAccel{}, ballForce{};
    Us latency{};
    Vec2 jointI{};
    Lqr lqr;
    SupportModel support{};
};
} // namespace traybot
namespace traybot {
enum class Mode { Level, Feedforward, ClosedLoop };
enum class Stage { M1, M2, M3, M4, Drive, ChassisTraining };
enum class Maneuver { Turn, Straight, Brake, Slalom };
struct Scenario {
    Maneuver maneuver = Maneuver::Turn;
    Stage stage = Stage::M3;
    Mode mode = Mode::ClosedLoop;
    std::uint64_t seed = 0;
    Us duration = 16000000;
    double tilt = 0;
    Vec2 offset{};
    double speed = 0, yaw = 0;
    bool stress = false, reuseGain = false;
    double drop = 0, edgeError = 0;
    Us jitter = 0;
    bool legacySensors = false; // Only for reproducing recordings made before sensor clock v2.
};
inline std::array<double, 4> values(MotorCommand m) {
    return {m.left, m.right, m.pitch, m.roll};
}
inline MotorCommand motorsOf(const std::array<double, 4> &v) {
    return {v[0], v[1], v[2], v[3]};
}
inline V2 eigen(Vec2 a) {
    return {a[0], a[1]};
}
inline Vec2 pairOf(V2 v) {
    return {v.x(), v.y()};
}
// Drive requests pass through the same acceleration and jerk bounds as automatic runs.
struct Shaper {
    double value{}, rate{};
    double advance(double desired, double speed, double accel, double jerk, double dt,
                   bool discreteStop = false) noexcept;
};
enum class SolveStatus { Off, Waiting, Solved, Missing, Timeout, Infeasible, Invalid, Stale };
struct Prediction {
    SolveStatus status{};
    Us sample{};
    double solveUs{}, residual{}, objective{};
    int iterations{};
    std::array<double, 8> slack{};
    bool submitted{};
    double turnaroundUs{};
    // forward, yaw, body, relative pitch and roll, ball x and y
    std::array<double, 7> near{}, far{};
    std::array<double, 4> action{};
    double blend{};
};
struct ControlInfo {
    Prediction prediction{};
    WheelSupport support{};
    Vec2 angles{}, accel{}, trayTarget{};
    double desiredPitch{}, distance{}, demandV{}, demandYaw{};
    bool degraded{}, limited{}, guarded{};
    bool steeringRecovery{}, brakingRecovery{}, rollRecovery{}, pitchRecovery{}, loadResponse{};
    double bank{}, load{}, axial{}, lateral{}, unloading{};
    Vec2 spinTrim{}, descentDrive{};
};
struct EstimateInfo {
    Vec2 measured{};
    std::array<int, 2> width{};
    std::array<bool, 2> truncated{};
    Stamp ir{};
    int validMask{};
    bool delivered{};
};
// Hardware-facing estimator. No fixture state, pose, or contact is supplied.
class Attitude {
    double theta{}, yaw{}, vprev{}, distance{}, pitchRate{}, yawRate{};
    Us last = -1, aligned = -1;
    Us impactUntil = -1;
    double wheelPrev{}, roll{}, rollRate{}, yawDot{}, impulse{};

  public:
    void accumulate(const MotorCommand &u, Us dt) noexcept {
        impulse += (u.left + u.right) * seconds(dt);
    }
    void update(const Params &, Observation &) noexcept;
    bool inertial(Us t) const noexcept { return t < impactUntil; }
};
struct Classical : Controller {
    // Shared with the predictive model of the closed tray servo.
    static constexpr double pivotGain = .20, pitchRateGain = 1.5;
    Params p;
    Stage stage;
    Mode mode;
    MotorCommand held{};
    ControlInfo info{};
    SupportObserver supportObserver{};
    double shockLevel{}, lateralRisk{};
    double impactTorque(const Observation &, double pitchError, double rateError) noexcept;
    V2 target = V2::Zero(), rate = V2::Zero(), correction = V2::Zero();
    double worldRollRef{}, worldRollRate{};
    Vec2 trayTrim{}; // Optional relative angle correction, before the joint trajectory limits.
    double pivotCorrection{};
    Us lateralUntil = -1;
    Us rollUntil = -1;
    double rollImpact{}, peakBank{};
    bool loadMismatch{};
    double bank{}, leverRate{}, leverDerivative{}, vibration{};
    double centerSpeed{}, loadTorque{};
    double pivotResidual{}, extraAccel{};
    double predictedPivot{};
    double pivotFeedforward(const Observation &) noexcept;
    Us loadUntil = -1, spinUntil = -1, rejectUntil = -1;
    Vec2 jointFeedRate{}, turnCorrection{};
    double yawIntegral{}, yawBias{}, diff{}, path{}, tiltRate{}, wheelFF{}, axleSpeed{};
    Us steeringUntil = -1, roughUntil = -1;
    struct Course {
        double error{}, previousRate{}, blend{}, crossTrack{};
        Us activeUntil = -1, settlingUntil = -1, brakingUntil = -1;
    } course;
    std::array<double, 3> profile{};
    Shaper forward{}, turn{};
    bool slowing = false, pauseMpc = false;
    bool angleEdge(const Observation &) const noexcept;
    MotionCommand shape(const Observation &) noexcept;
    void track(const Observation &, MotionCommand) noexcept;
    void observeBank(const Observation &) noexcept;
    double recoverHeading(const Observation &, double) noexcept;
    double loadCompensation(const Observation &) noexcept;
    double nominalBlend() const noexcept;
    void wheels(const Observation &) noexcept;
    Observation compensate(const Observation &) const noexcept;
    V2 feedback(const Observation &) noexcept;
    virtual void outer(const Observation &) noexcept;
    void tray(const Observation &) noexcept;
    Classical(const Params &params, Stage s, Mode m) : p(params), stage(s), mode(m) {}
    void reset(const Reset &) noexcept override;
    MotorCommand update(const Observation &, Due) noexcept override;
};
Vec2 allocateWheels(const Params &, const Observation &, const WheelSupport &, Vec2 requested,
                    double bank, double yawTarget, double speedError, double pitchRateError) noexcept;
MotorCommand applyLimits(const Params &, MotorCommand requested,
                         const std::array<double, 4> &rate) noexcept;
} // namespace traybot
namespace traybot {
MotionCommand trajectory(const Params &, const Scenario &, Us t) noexcept;
}
