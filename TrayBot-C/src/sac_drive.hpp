#pragma once

#include "../rl/v76.hpp"
#include "tb/eval.hpp"
#include <bit>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <vector>

namespace traybot {
// Standalone native adapter for the frozen RL-1/RL-2R3 pure-SAC vehicle
// (r4-200 chassis + RL-2R3-700 split tray, 50 Hz policy + 500 Hz v7::Servo).
class SacDrive final : public Controller {
    Params p;
    bool linear{};
    double aNom{};
    std::vector<float> driveWeights, trayWeights;
    v76::Actor<false> driveNet{nullptr};
    v76::Actor<true> trayNet{nullptr};
    v76::Policy policy{};
    Shaper speed{}, turn{};
    MotionCommand ref{};
    v7::Four goal{};
    MotorCommand hold{};

    static std::vector<float> loadNpy(const fs::path &file, const char *expectedSha,
                                      std::size_t expectedCount) {
        static_assert(std::endian::native == std::endian::little && sizeof(float) == 4);
        require(digest(file) == expectedSha, "missing or changed SAC weights: " + file.string());
        std::ifstream in(file, std::ios::binary);
        require(bool(in), "cannot open SAC weights: " + file.string());
        char magic[6]{};
        in.read(magic, 6);
        require(in && std::string_view(magic, 6) == "\x93NUMPY", "invalid NPY magic");
        std::uint8_t ver[2]{};
        in.read(reinterpret_cast<char *>(ver), 2);
        std::uint32_t headerLen = 0;
        if (ver[0] == 1) {
            std::uint16_t len16 = 0;
            in.read(reinterpret_cast<char *>(&len16), 2);
            headerLen = len16;
        } else if (ver[0] == 2) {
            in.read(reinterpret_cast<char *>(&headerLen), 4);
        } else {
            throw std::runtime_error("unsupported NPY version");
        }
        std::string header(headerLen, '\0');
        in.read(header.data(), headerLen);
        require(bool(in) && header.find("'<f4'") != std::string::npos,
                "expected float32 little-endian NPY");
        std::vector<float> data(expectedCount);
        in.read(reinterpret_cast<char *>(data.data()), expectedCount * sizeof(float));
        char extra = 0;
        require(bool(in) && !in.read(&extra, 1), "unexpected NPY float count");
        for (float v : data)
            require(std::isfinite(v), "nonfinite SAC weight");
        return data;
    }

  public:
    static constexpr const char *chassisFile = "reference/rl1-chassis/ema.npy";
    static constexpr const char *trayFile = "reference/rl2-tray/ema-rl2r3-0700.npy";
    static constexpr const char *chassisSha =
        "47183d68f471cf8578cf5122aeb153742e5ff04a8c6aaecd4fe7072e4c2b60fa";
    static constexpr const char *traySha =
        "b657adf4661c6e8b81ff3daf6fce701a086295f5b9e2fcee6c19a51107cabc48";

    SacDrive(const Params &params, bool linearDensity, double rawAccel)
        : p(params), linear(linearDensity), aNom(rawAccel),
          driveWeights(loadNpy(chassisFile, chassisSha, v76::Actor<false>::size)),
          trayWeights(loadNpy(trayFile, traySha, v76::Actor<true>::splitSize)),
          driveNet(v76::Actor<false>::pure(driveWeights.data(), int(driveWeights.size()))),
          trayNet(v76::Actor<true>::pure(trayWeights.data(), int(trayWeights.size()))) {}

    void reset(const Reset &) noexcept override {
        policy = {};
        speed = {};
        turn = {};
        ref = {};
        goal = {};
        hold = {};
    }

    MotorCommand update(const Observation &o, Due tick) noexcept override {
        if (tick.outer) {
            const double dt = seconds(p.rate.outer);
            ref = {speed.advance(o.reference.forward_mps, p.vNom, aNom, p.jerk, dt, true),
                   turn.advance(o.reference.yaw_radps, p.yawNom, p.yawAccel, p.yawJerk, dt, true)};
        }
        if (o.now_us % v76::period == 0)
            goal = policy.decide(p, linear, o, ref, driveNet, trayNet).goal;
        if (o.now_us % 2000 == 0)
            hold = v75::apply(v76::servo, p, o, goal, v75::world);
        return hold;
    }
};
} // namespace traybot
