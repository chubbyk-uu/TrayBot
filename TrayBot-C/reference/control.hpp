#pragma once
// TrayBot Rev C. Example C++20 boundary, independent of physics and UI.
// SI units. Body axes forward, left, up. Quaternion order w,x,y,z.
#include <array>
#include <bitset>
#include <cstdint>
#include <type_traits>

namespace traybot {
using Us = std::int64_t;
using Vec2 = std::array<double, 2>;
using Vec3 = std::array<double, 3>;
using Quat = std::array<double, 4>;
struct Stamp {
    Us sample_us{}, available_us{};
    bool valid{};
    constexpr bool usable(Us now) const noexcept {
        return valid && sample_us >= 0 && sample_us <= available_us && available_us <= now;
    }
};
struct Imu { Stamp time{}; Vec3 gyro{}, specific_force{}; };
struct Encoders { Stamp time{}; Vec2 angle{}, rate{}; };
struct Sensors {
    Imu body{}, tray{};
    Encoders wheels{}, gimbal{};
};
struct LightCurtain {
    Stamp time{};
    std::bitset<160> along_y{}, along_x{}; // measures x and y respectively
};
struct BallEstimate {
    Stamp last_measurement{};
    Us predicted_to_us{};
    Vec2 xy{}, velocity{}; // in deck frame
    std::array<bool, 2> axis_valid{};
    // Latest accepted correction per axis, before propagation to predicted_to_us.
    std::array<Stamp, 2> axis_measurement{};
    Vec2 corrected_xy{};
};
struct MotionCommand { double forward_mps{}, yaw_radps{}; };
struct MotorCommand {
    double left{}, right{}, pitch{}, roll{}; // output shaft N m
    constexpr bool operator==(const MotorCommand&) const = default;
};
struct Observation {
    static constexpr unsigned schema = 2;
    Us now_us{};
    Sensors sensors{};
    Quat world_from_body{1,0,0,0}, world_from_tray{1,0,0,0}; // estimates
    double distance_m{}, forward_mps{}, yaw_radps{}, pitch_rad{}, pitch_rate{};
    BallEstimate ball{};
    MotionCommand reference{};
    MotorCommand previous_applied{};
};
struct Reset {
    std::uint64_t seed{};
    double nominal_height_m{};
    // Identified model and gains are injected at construction, never hidden perturbations.
};
struct Due { bool actuator{}, imu_encoder{}, inner{}, ir{}, outer{}; };
// Default timing fixture. Production scheduler derives periods from traybot.json.
constexpr Due nominal_schedule(Us t) noexcept {
    return {t%1000==0, t%2000==0, t%2000==0, t%5000==0, t%10000==0};
}
class Controller {
public:
    virtual ~Controller() = default;
    virtual void reset(const Reset&) noexcept = 0;
    // Called on actuator ticks. Hold requests between own decision instants.
    virtual MotorCommand update(const Observation&, Due) noexcept = 0;
};
static_assert(std::is_trivially_copyable_v<Observation>);
} // namespace traybot
