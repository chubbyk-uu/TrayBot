#pragma once
#include "tb/curtain.hpp"
#include "tb/model.hpp"
#include <chrono>
#include <cstdint>
#include <limits>
#include <random>
namespace traybot {
using Clock = std::chrono::steady_clock;
inline double micros(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double, std::micro>(b - a).count();
}
enum class End { None, Time, Angle, Ground, Rim, Lost, Numeric, Reset, Takeover, OffMap };
constexpr const char *reasons[] = {"running", "time",    "tilt",  "fallen",   "rim",
                                   "lost",    "numeric", "reset", "takeover", "off_map"};
inline const char *reason(End x) {
    return reasons[int(x)];
}
enum Budget : unsigned {
    Lean = 1,
    BodyW = 2,
    BodyA = 4,
    AxleA = 8,
    Contact = 16,
    JointAngle = 32,
    JointW = 64,
    JointA = 128,
    BallPos = 256,
    PivotA = 512
};
inline double pivotLimit(const Params &p) {
    return p.axleAccel + (p.hO - p.r) * (p.bodyAccel + p.bodyRate * p.bodyRate);
}
struct Truth {
    Vec2 push{};
    double pitch{}, lean{}, forward{}, yaw{}, x{}, y{}, z{}, roll{};
    Vec2 ball{}, velocity{}, absolute{}, angle{}, slip{}, normal{}, wheelX{}, wheelY{};
    double ballHeight{}, ballForce{}, bodyRate{}, bodyAccel{}, axleAccel{}, pivotAccel{}, jointRate{},
        jointAccel{};
    unsigned budget{};
    std::array<bool, 2> wheelTouch{};
    int groundGeom = -1;
    bool rim{}, ground{};
};
struct Frame {
    Us t{}, dt{};
    Observation obs{};
    ControlInfo info{};
    EstimateInfo ir{};
    LightCurtain scan{}, generated{};
    bool dropped{}, inertial{};
    Vec2 sampledTruth{};
    // Several delayed measurements may arrive on one tick. Keep all errors for scoring.
    Vec2 rawSquares{};
    std::array<int, 2> rawCount{};
    double prePitch{}, gyroResidual{};
    MotorCommand request{}, limited{}, applied{};
    std::array<double, 4> rates{};
    Truth truth{};
    std::array<double, 18> qpos{};
    std::array<double, 16> qvel{};
    End end{};
    bool sampled{};
    Vec2 scanTruth{}, preBall{}, preVelocity{};
    bool saturated(int i) const noexcept {
        return std::abs(values(limited)[i] - values(request)[i]) > 1e-8;
    }
};
struct Cost {
    double ball{}, ballSpeed{}, tilt{}, speed{}, yaw{}, torque{}, slew{};
    std::array<double, 4> saturations{}, positive{}, negative{};
    int touches{}, falls{};
    void add(const Frame &, bool actuator, double period) noexcept;
};
struct StepResult {
    Observation observation{};
    Cost cost{};
    End end{};
    int steps{};
    bool terminated() const { return end != End::None && end != End::Time; }
    bool truncated() const { return end == End::Time; }
};
// Actuator-side operations. The true shaft rates stay inside the plant.
MotorCommand residualRequest(MotorCommand base, MotorCommand clipped, MotorCommand delta) noexcept;
MotorCommand driveTorque(const Params &, MotorCommand limited, MotorCommand old,
                         const std::array<double, 4> &rates, double retention) noexcept;
struct ResetResult {
    Observation observation;
    Reset metadata;
    Rates rates;
};
struct TimeSample {
    double sense{}, estimate{}, control{}, physics{}, step{}, solve{};
};
struct Counts {
    int steps{}, motors{}, imu{}, inner{}, ir{}, outer{}, arrivals{}, invalid{}, late{}, duplicate{},
        dropped{};
};
class Sink {
  public:
    virtual ~Sink() = default;
    virtual void write(const Frame &) noexcept = 0;
};
enum class PhysicsStep { Full, ReuseForward };

class Environment {
    const Model &model;
    DataPtr d;
    const bool reuseForward;
    int sphereGeom, sphereV;
    Attitude attitude;
    BallFilter filter;
    struct Packet {
        LightCurtain scan{};
        Vec2 truth{};
    };
    std::array<Packet, 64> queue{};
    size_t queued{};
    std::mt19937_64 rng, dropRng, edgeRng;
    EstimateInfo latest{};
    LightCurtain beams{};
    Vec2 opticalTruth{};
    void scan() noexcept;
    void deliver(bool consume) noexcept;
    Frame frame{};
    Frame pending{};
    Observation obs{};
    MotorCommand limited{}, previousRequest{};
    Scenario scenario;
    Params p;
    TimeSample timing{};
    Clock::time_point start;
    void sample() noexcept;
    void contact() noexcept;
    void truth() noexcept;
    void integrate(MotorCommand, const ControlInfo &, const MotorCommand *) noexcept;

  public:
    // Optional optical outage at acquisition, before delivery and filtering.
    struct ScanFault {
        Us begin{}, end{};
        int axes{};
    } scanFault;
    // Training only. Contacts remain physical and are still logged.
    bool trainingContinueRim = false;
    Counts counts{};
    End end = End::None;
    Sink *sink = nullptr;
    std::vector<TimeSample> times;
    // A diagnostic run can continue after the first lean violation. Never an input to the policy.
    const bool observeTilt;
    Us firstTilt = -1;
    int warning = -1;
    explicit Environment(const Model &, bool observeTilt = false,
                         PhysicsStep = PhysicsStep::Full);
    ResetResult reset(const Params &, const Scenario &, double initialTrayRoll = 0);
    const Observation &observation() const { return obs; }
    const Frame &last() const { return frame; }
    StepResult step(MotorCommand, int K, const ControlInfo &info = {},
                    const MotorCommand *delta = nullptr);
    StepResult tick(Controller &, bool single = false);
    void setReference(MotionCommand command) { obs.reference = command; }
    void interrupt(End why) { end = why; }
};
} // namespace traybot
