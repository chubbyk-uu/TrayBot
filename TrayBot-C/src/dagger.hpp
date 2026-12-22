#pragma once

#include "../rl/student.hpp"
#include "tb/eval.hpp"
#include <bit>
#include <fstream>

namespace traybot {
// This adapter uses the same history, heading memory and action hold as E6.
class StudentDrive final : public Controller {
    rl::student::Policy policy;
    rl::student::Driver driver;

    static rl::student::Policy load(const std::string &name) {
        const fs::path file = name.starts_with("ppo41") ? "reference/rl-v41/ppo/ppo-16-0.npz"
                              : name != "dagger"        ? "reference/rl-v41/start/start-3.npz"
                                                        : "reference/rl-e25g/bounded-1249002.npz";
        require(digest(file) == sha(name), "missing or changed student model");
        // Each SHA-pinned NPZ stores weights.npy uncompressed as its first
        // member. The ZIP header is 61 bytes and the NPY v1 header is 128 bytes.
        static_assert(std::endian::native == std::endian::little && sizeof(float) == 4);
        rl::student::Policy net;
        static_assert(net.size + net.hidden + 1 == 53637);
        std::ifstream in(file, std::ios::binary);
        in.seekg(61 + 128);
        auto read = [&](auto &v) {
            in.read(reinterpret_cast<char *>(v.data()), v.size() * sizeof(float));
        };
        read(net.weights);
        read(net.headingWeights);
        float tag = 0;
        in.read(reinterpret_cast<char *>(&tag), sizeof(tag));
        require(in && tag == 2.f, "expected bounded student weights");
        net.useHeading = true;
        net.headingMode = rl::student::Heading::Mode::Bounded;
        return net;
    }

  public:
    static constexpr const char *sha(const std::string &name) {
        if (name.starts_with("ppo41"))
            return "7be57dc41dea00cf9d03699985293e748e1f8b484445167503bd4bd8a203c30c";
        if (name != "dagger")
            return "bc66c7c418ea159a3666a9c61c7ebd6b0f3e944e0fe0931c51a3f8da912bfada";
        return "b824842467a17a906d0524e414d7741c5f3378cbea53a66af36ca7848a3d1974";
    }
    StudentDrive(const Params &p, bool linear, const std::string &name, bool quiet)
        : policy(load(name)), driver(policy, p, linear, true, 200) {
        if (quiet)
            driver.rest = rl::student::RestFeedback::quiet();
    }
    void reset(const Reset &) noexcept override { driver.reset(); }
    MotorCommand update(const Observation &o, Due) noexcept override { return driver.update(o); }
};
} // namespace traybot
