#include "tb/eval.hpp"
#include "tb/mpc.hpp"
#ifdef TB_CHECK_RESIDUAL
#include "../rl/actor_c.hpp"
#include "../rl/student.hpp"
#endif
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <new>
namespace {
thread_local bool active = false;
thread_local int cppAlloc = 0, cAlloc = 0, mjAlloc = 0;
} // namespace
extern "C" void *__real_malloc(size_t);
extern "C" void *__wrap_malloc(size_t n) {
    if (active)
        ++cAlloc;
    return __real_malloc(n);
}
extern "C" void *__real_calloc(size_t, size_t);
extern "C" void *__real_realloc(void *, size_t);
extern "C" void *__real_aligned_alloc(size_t, size_t);
extern "C" int __real_posix_memalign(void **, size_t, size_t);
extern "C" void *__wrap_calloc(size_t count, size_t n) {
    if (active)
        ++cAlloc;
    return __real_calloc(count, n);
}
extern "C" void *__wrap_realloc(void *p, size_t n) {
    if (active)
        ++cAlloc;
    return __real_realloc(p, n);
}
extern "C" void *__wrap_aligned_alloc(size_t align, size_t n) {
    if (active)
        ++cAlloc;
    return __real_aligned_alloc(align, n);
}
extern "C" int __wrap_posix_memalign(void **p, size_t align, size_t n) {
    if (active)
        ++cAlloc;
    return __real_posix_memalign(p, align, n);
}
void *operator new(size_t n, std::align_val_t align) {
    if (active)
        ++cppAlloc;
    void *p = nullptr;
    if (posix_memalign(&p, std::max(size_t(align), sizeof(void *)), n ? n : 1))
        throw std::bad_alloc();
    return p;
}
void *operator new[](size_t n, std::align_val_t align) {
    return ::operator new(n, align);
}
void operator delete(void *p, std::align_val_t) noexcept {
    std::free(p);
}
void operator delete[](void *p, std::align_val_t) noexcept {
    std::free(p);
}
void operator delete(void *p, size_t, std::align_val_t) noexcept {
    std::free(p);
}
void operator delete[](void *p, size_t, std::align_val_t) noexcept {
    std::free(p);
}
void *operator new(size_t n) {
    if (active)
        ++cppAlloc;
    if (void *p = std::malloc(n ? n : 1))
        return p;
    throw std::bad_alloc();
}
void *operator new[](size_t n) {
    return ::operator new(n);
}
void operator delete(void *p) noexcept {
    std::free(p);
}
void operator delete(void *p, size_t) noexcept {
    std::free(p);
}
void operator delete[](void *p) noexcept {
    std::free(p);
}
void operator delete[](void *p, size_t) noexcept {
    std::free(p);
}
using namespace traybot;
int main(int argc, char **argv) {
    // Exercise explicit small alignments before counting control-loop allocations.
    for (size_t alignment : {1, 2, 4, 8, 16, 64}) {
        const auto align = std::align_val_t(alignment);
        void *block = ::operator new(0, align);
        const bool aligned = reinterpret_cast<std::uintptr_t>(block) % alignment == 0;
        ::operator delete(block, align);
        if (!aligned)
            return 1;
    }
    auto config = readJson("traybot.json");
    if (argc > 3 && std::string_view(argv[3]) == "d250")
        selectHardware(config, readJson("hardware.json"), "d250");
    auto design = assemble(config, readJson("boxes_mm.json"));
    auto &p = design.p;
    p.enhanced = argc > 1 && std::string_view(argv[1]) == "mpc21";
    p.adaptive = argc > 2;
    p.recovery = p.adaptive && std::string_view(argv[2]) == "recovery";
    if (argc > 4 && std::string_view(argv[4]) == "allocation")
        p.configureStudy(ControlStudy::Allocation);
    if (argc > 4 && std::string_view(argv[4]) == "coupled")
        p.configureStudy(ControlStudy::Coupled);
    const bool recoil = p.recovery && argc > 3 && std::string_view(argv[3]) == "recoil";
#ifdef TB_CHECK_RESIDUAL
    if (argc > 4 && std::string_view(argv[4]) == "student") {
        // Record real observations before counting. Untrained requests must not
        // shorten the 16,000-tick inference test by terminating the vehicle early.
        std::vector<Observation> frames;
        {
            Model model(design, Fixture::Free);
            Environment env(model);
            Scenario sc;
            sc.speed = p.vNom;
            sc.yaw = p.yawNom;
            Predictive teacher(p, sc.stage, {});
            teacher.reset(env.reset(p, sc).metadata);
            while (env.end == End::None) {
                frames.push_back(env.observation());
                env.tick(teacher);
            }
        }
        if (frames.size() != 16000) return 1;
        rl::student::Policy net;
        net.weights.fill(.001f);
        net.headingWeights.fill(.001f);
        double checksum = 0;
        for (bool heading : {false, true}) {
            net.useHeading = heading;
            for (int hz : {200, 250, 500}) {
                rl::student::Driver driver(net, p, design.mode == "linear_density", true, hz);
                if (heading && hz == 200)
                    driver.rest = rl::student::RestFeedback::quiet();
                driver.update(frames.front());
                driver.reset();
                active = true;
                for (auto &o : frames)
                    checksum += std::abs(driver.update(o).left);
                active = false;
            }
        }
        std::cout << "6 x 16000 student ticks, new=" << cppAlloc << " linked malloc=" << cAlloc << "\n";
        return cppAlloc || cAlloc || !std::isfinite(checksum) || checksum == 0;
    }
#endif
    Road road;
    if (p.adaptive) {
        road.kind = "rough";
        if (recoil) {
            road.kind = "step";
            road.side = "right";
            road.speed = 2.2;
        } else if (p.recovery) {
            road.kind = "pit";
            road.side = "left";
            road.speed = p.vStress;
            road.amplitude = .04;
        }
        road.configure(p.track);
        design.config["road"] = road.config();
    }
    Model model(design, Fixture::Free);
    Environment env(model);
    Scenario sc;
    sc.stress = p.recovery;
    sc.speed = p.adaptive ? road.speed : p.vNom;
    sc.yaw = p.adaptive ? 0 : p.yawNom;
    if (p.adaptive)
        sc.maneuver = Maneuver::Straight;
    Evaluation eval(p, sc);
    if (p.adaptive)
        eval.road.emplace().road = road;
    env.sink = &eval;
    Classical base(p, sc.stage, sc.mode);
    MpcSettings settings{};
    settings.stress = sc.stress;
    Predictive next(p, sc.stage, settings);
    Classical &control = p.enhanced || (argc > 1 && std::string_view(argv[1]) == "mpc")
                             ? static_cast<Classical &>(next)
                             : base;
    control.reset({0, p.H});
    env.reset(p, sc);
    mju_user_malloc = [](size_t n) -> void * {
        ++mjAlloc;
        return std::aligned_alloc(64, (n + 63) / 64 * 64);
    };
    mju_user_free = std::free;
    bool rollRecovery = false, pitchRecovery = false;
#ifdef TB_CHECK_RESIDUAL
    const bool residual = argc > 4 && std::string_view(argv[4]) == "residual";
    rl::c::Policy policy;
    rl::c::Window state{};
    rl::Action previous{};
    policy.weights.fill(.001f);
    double checksum = 0;
#endif
    active = true;
    while (env.end == End::None) {
#ifdef TB_CHECK_RESIDUAL
        if (residual) {
            const auto &o = env.observation();
            const auto due = p.rate.at(o.now_us);
            const auto baseRequest = control.update(o, due);
            if (due.outer) {
                rl::c::append(state, p, o, baseRequest, previous);
                previous = policy.mean(state);
                checksum += rl::c::activity(state) * std::abs(previous[0]);
            }
            // Exercise inference and the zero-residual actuator path independently.
            const MotorCommand zero{};
            env.step(baseRequest, int(p.rate.motor / p.rate.dt), control.info, &zero);
        } else
#endif
            env.tick(control);
        rollRecovery |= control.info.rollRecovery;
        pitchRecovery |= control.info.pitchRecovery;
    }
    active = false;
    mju_user_malloc = nullptr;
    mju_user_free = nullptr;
#ifdef TB_CHECK_RESIDUAL
    if (residual && !(checksum > 0 && std::isfinite(checksum)))
        return 1;
#endif
    std::cout << env.counts.steps << " steps; allocations new=" << cppAlloc
              << " linked malloc=" << cAlloc << " MuJoCo=" << mjAlloc << "\n";
    return cppAlloc || cAlloc || mjAlloc || p.recovery != rollRecovery || (recoil && !pitchRecovery) ||
           !eval.metrics(env).at("pass").get<bool>();
}
