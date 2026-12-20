#pragma once
#include "control.hpp"

namespace traybot {
struct Params;

// Nominal quantities about the axle. The wheel pair belongs to the chassis
// here. The two gimbal frames and the ball belong to the upper assembly.
struct SupportModel {
    double chassisMass{}, chassisMoment{}, rollInertia{}, yawMinusPitch{};
    double trayYawInertia{}, trayYawMinusPitch{}, pitchFrameYawInertia{}, pitchFrameRollInertia{};
    double wheelWidth{};
};

struct WheelSupport {
    Vec2 load{}, roadTorque{};
    // Low support is an early warning. A wheel on a lip can still transmit
    // torque. Confirm free spin separately before switching wheel control.
    std::array<bool, 2> light{}, airborne{};
    bool valid{}, torqueValid{};
};

// Called on every motor tick to integrate the applied shaft torques. Only a
// new, synchronized IMU/encoder sample can update the contact decision.
class SupportObserver {
    Us motorTime = -1, sampleTime = -1;
    bool complete = false;
    Vec2 impulse{}, rate{};
    double pitchRate{}, rollJointRate{}, yawRate{}, trayYawRate{};
    WheelSupport held{};

  public:
    const WheelSupport &update(const Params &, const Observation &) noexcept;
};
} // namespace traybot
