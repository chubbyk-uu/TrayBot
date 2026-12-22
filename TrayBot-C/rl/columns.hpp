#pragma once
#include "trial.hpp"

namespace traybot::rl {
struct Columns {
    // The same serializer describes the layout once and writes the data at run time.
    double *dst{};
    Json *layout{};
    int size{};

    template <class... T> void fields(const char *name, T... x) {
        if (layout)
            (*layout)[name] = {size, size + int(sizeof...(T))};
        if (dst)
            ((dst[size++] = double(x)), ...);
        else
            size += int(sizeof...(T));
    }
    template <class T> void array(const char *name, const T &v) {
        if (layout)
            (*layout)[name] = {size, size + int(v.size())};
        if (dst)
            std::copy(v.begin(), v.end(), dst + size);
        size += int(v.size());
    }
    void stamp(const char *name, Stamp s) { fields(name, s.sample_us, s.available_us, s.valid); }
};
} // namespace traybot::rl
