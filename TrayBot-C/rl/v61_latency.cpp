// Replay recorded inputs outside of the simulator. Neither test changes the policy file.
#include "outer61.hpp"
#include <cstdio>

int main() {
    using namespace traybot::rl::v61;
    Policy net;
    if (std::fread(net.weights.data(), sizeof(float), net.weights.size(), stdin) != net.weights.size())
        return 1;
    Input x;
    using Clock = std::chrono::steady_clock;
    unsigned i = 0;
    while (std::fread(x.data(), sizeof(float), x.size(), stdin) == x.size()) {
        std::array<double, 10> row{};
        for (int j = 0; j < 2; ++j) {
            const int mode = (i + j) % 2;
            auto input = x;
            const auto start = Clock::now();
            if (mode)
                for (auto &v : input)
                    if (std::abs(v) < 1e-30f)
                        v = 0;
            auto y = net.mean(input);
            // The recorded gate and fixed ball feedback always use the original x.
            auto action = net.apply(x, y);
            const auto stop = Clock::now();
            row[mode] = std::chrono::duration<double, std::micro>(stop - start).count();
            std::copy(action.begin(), action.end(), row.begin() + 2 + 4 * mode);
        }
        if (std::fwrite(row.data(), sizeof(double), row.size(), stdout) != row.size())
            return 2;
        ++i;
    }
    return std::ferror(stdin) ? 3 : 0;
}
