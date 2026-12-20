// Test-only LD_PRELOAD. Offset CLOCK_REALTIME in this process, never set the host clock.
#include <atomic>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
extern "C" int clock_gettime(clockid_t id, timespec *t) noexcept {
    int ret = static_cast<int>(syscall(SYS_clock_gettime, id, t));
    if (!ret && id == CLOCK_REALTIME) {
        static std::atomic<long long> start{};
        timespec mono{};
        syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &mono);
        long long now = mono.tv_sec * 1000000000LL + mono.tv_nsec;
        long long empty = 0;
        start.compare_exchange_strong(empty, now);
        if (now - start.load() >= 3000000000LL)
            t->tv_sec -= 3;
    }
    return ret;
}
