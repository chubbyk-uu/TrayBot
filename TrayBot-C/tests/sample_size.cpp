#include "tb/pacing.hpp"
#include <cstdio>
int main() {
    std::printf("{\"time_sample\": %zu, \"input_entry\": %zu, \"frame_gap\": %zu}\n",
                sizeof(traybot::TimeSample), sizeof(traybot::InputLog::Entry), sizeof(double));
}
