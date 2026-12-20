#include "tb/eval.hpp"
#include "tb/mpc.hpp"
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
int main(int argc, char **) {
    auto design = assemble(readJson("traybot.json"), readJson("boxes_mm.json"));
    auto &p = design.p;
    Model model(design, Fixture::Free);
    Environment env(model);
    Scenario sc;
    sc.speed = p.vNom;
    sc.yaw = p.yawNom;
    Evaluation eval(p, sc);
    env.sink = &eval;
    Classical base(p, sc.stage, sc.mode);
    Predictive next(p, sc.stage, {});
    Classical &control = argc == 2 ? static_cast<Classical &>(next) : base;
    control.reset({0, p.H});
    env.reset(p, sc);
    mju_user_malloc = [](size_t n) -> void * {
        ++mjAlloc;
        return std::aligned_alloc(64, (n + 63) / 64 * 64);
    };
    mju_user_free = std::free;
    active = true;
    while (env.end == End::None)
        env.tick(control);
    active = false;
    mju_user_malloc = nullptr;
    mju_user_free = nullptr;
    std::cout << env.counts.steps << " steps; allocations new=" << cppAlloc
              << " linked malloc=" << cAlloc << " MuJoCo=" << mjAlloc << "\n";
    return cppAlloc || cAlloc || mjAlloc || !eval.metrics(env).at("pass").get<bool>();
}
