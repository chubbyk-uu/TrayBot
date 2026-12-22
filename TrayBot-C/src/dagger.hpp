#pragma once

#include "../rl/student.hpp"
#include "tb/eval.hpp"
#include <bit>
#include <fstream>

namespace traybot {
// This adapter uses the same history, heading memory and action hold as E6.
class DAggerDrive final : public Controller {
    rl::student::Policy policy;
    rl::student::Driver driver;

    static rl::student::Policy load(bool joint) {
        const fs::path file =
            joint ? "reference/rl-v41/start/start-3.npz" : "reference/rl-e25g/bounded-1249002.npz";
        require(digest(file) == sha(joint), "missing or changed V4-DAgger model");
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
        require(in && tag == 2.f, "expected bounded V4-DAgger weights");
        net.useHeading = true;
        net.headingMode = rl::student::Heading::Mode::Bounded;
        return net;
    }

  public:
    static constexpr const char *sha(bool joint) {
        if (joint)
            return "bc66c7c418ea159a3666a9c61c7ebd6b0f3e944e0fe0931c51a3f8da912bfada";
        return "b824842467a17a906d0524e414d7741c5f3378cbea53a66af36ca7848a3d1974";
    }
    DAggerDrive(const Params &p, bool linear, bool joint, bool quiet)
        : policy(load(joint)), driver(policy, p, linear, true, 200) {
        if (quiet)
            driver.rest = rl::student::RestFeedback::quiet();
    }
    void reset(const Reset &) noexcept override { driver.reset(); }
    MotorCommand update(const Observation &o, Due) noexcept override { return driver.update(o); }
};
} // namespace traybot
