#pragma once
#include "tb/core.hpp"
#include <memory>
#include <span>
namespace traybot {
struct DeadlineEvent {
    bool submitted{};
    SolveStatus unavailable = SolveStatus::Off;
    bool deferReady{}; // The worker had not delivered the previous answer at this tick.
};
struct MpcSettings {
    bool paced = false;
    bool stress = false;
    bool brake = false;
    Us budget = 6000;
    std::span<const DeadlineEvent> deadlines{};
    double margin = .025; // clearance inside the geometric ball-center bound
};
// Preferences for the existing QP correction variables, in m/s² and
// plate-normal radians (longitudinal, lateral). Updated at the 100 Hz boundary.
struct MpcBias {
    using Values = std::array<double, 3>;
    static constexpr Values maximum{.5, .03, .03}, slew{5., .3, .3};
    Values target{}, applied{};
    void advance() noexcept;
};
struct Predictive final : Classical {
    Predictive(const Params &, Stage, MpcSettings);
    ~Predictive() override;
    void reset(const Reset &) noexcept override;
    void prefer(MpcBias::Values v) noexcept { bias.target = v; }
    MpcBias::Values preference() const noexcept { return bias.applied; }
    void outer(const Observation &) noexcept override;

  private:
    MpcBias bias{};
    struct State;
    std::unique_ptr<State> state;
};
inline const char *solverName(SolveStatus status) {
    constexpr const char *values[] = {"off",     "waiting",     "solved",  "no_measurement",
                                      "timeout", "no_solution", "invalid", "stale"};
    const auto i = static_cast<size_t>(status);
    return i < std::size(values) ? values[i] : "invalid";
}
} // namespace traybot
