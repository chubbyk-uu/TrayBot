#include "tb/road.hpp"
#include <iomanip>
#include <sstream>
namespace traybot {
void Road::configure(double wheelTrack) {
    track = wheelTrack;
    if (arena()) {
        require(spawn >= 0 && spawn < int(lanes.size()), "unknown arena spawn");
        auto order = stations;
        std::sort(order.begin(), order.end());
        require(order == Road{}.stations, "expected a permutation of five arena stations");
        dx = dy = .05;
        halfWidth = 30;
        return;
    }
    bool incline = kind == "uphill" || kind == "downhill";
    bool local = kind == "step" || kind == "groove" || kind == "pit";
    const bool series = kind == "repeat_step" || kind == "repeat_pit" ||
                        kind == "alternate_step" || kind == "alternate_pit" || kind == "bank_flip";
    require(series || local || incline || mixed() || kind == "flat" || kind == "wave",
            "unknown road type");
    require(side == "both" || side == "left" || side == "right", "invalid wheel side");
    require(series || local || side == "both", "side is for obstacles");
    require(!sharp || kind == "step" || kind == "groove", "--sharp requires step or groove");
    require(grade > 0 && grade <= 30 && amplitude > 0 && amplitude <= .18,
            "road angle or height out of range");
    require(speed >= .2 && speed <= 3.0, "target speed must be 0.2..3.0 m/s");
    require(cycles >= 1 && cycles <= 8, "invalid cycle count");
    if (start == 0)
        start = std::min(6., 2. * speed);
    if (length == 0)
        length = incline            ? 3.6
                 : kind == "wave"   ? 2.
                 : kind == "groove" ? .10
                 : kind == "flat"   ? 0.
                 : mixed()          ? 6.
                                    : .24;
    if (dx == 0)
        dx = series || local || mixed() ? .01 : .04;
    if (series) {
        require(side != "both" && cycles >= 2 && length / cycles >= .32 && dx <= .01,
                "expected a leading side, at least two features spaced >= 320 mm, dx <= 10 mm");
        if (dy == 0)
            dy = .03;
        require(dy <= .05, "lateral series need dy <= 50 mm");
    }
    bool detailed = kind == "pit" || side != "both" || mixed();
    if (halfWidth == 0)
        halfWidth = detailed ? 1.5 : 2.;
    if (dy == 0)
        dy = detailed ? .05 : .5;
    require(halfWidth >= 1. && halfWidth <= 32. && dy >= .01 && dy <= .5,
            "road width or lateral mesh out of range");
    require(!mixed() || (length >= 4. && dx <= .01),
            "mixed roads require at least 4 m and at most 10 mm grid");
    require(dx >= .005 && dx <= .10, "mesh spacing must be 5..100 mm");
    require(start >= .25 && start <= 22. && length >= 0 && length <= 12 && end() <= 29,
            "road out of range");
    require(kind != "flat" || length == 0, "flat ground takes no length");
    if (sharp)
        require(length >= .01, "box obstacle needs at least 10 mm length");
    else if (kind != "flat")
        require(length >= 4 * dx, "feature needs at least four intervals");
    // Bound both the elevation vector and the much larger embedded XML.
    if (!sharp)
        require(int64_t(rows()) * cols() <= 2000000,
                "road grid exceeds 2000000 samples; use a coarser mesh");
}
Json Road::config() const {
    if (arena()) {
        Json config = {{"kind", kind},   {"spawn", lanes.at(spawn).name},
                {"seed", seed},   {"track", track},
                {"dx_m", dx},     {"dy_m", dy},
                {"cols", cols()}, {"rows", rows()},
                {"grip", grip},   {"extent_m", 60}};
        if (stations != Road{}.stations)
            config["station_order"] = stations;
        return config;
    }
    return {{"kind", kind},
            {"sharp", sharp},
            {"side", side},
            {"target_mps", speed},
            {"grade_deg", grade},
            {"amplitude_m", amplitude},
            {"length_m", length},
            {"cycles", cycles},
            {"track", track},
            {"dx_m", dx},
            {"start_m", start},
            {"end_m", end()},
            {"half_width_m", halfWidth},
            {"dy_m", dy},
            {"effective_dy_m", 2 * halfWidth / (rows() - 1)},
            {"rows", rows()},
            {"cols", cols()}};
}
Road Road::load(const Json &v) {
    Road r;
    r.kind = v.at("kind");
    if (r.arena()) {
        r.seed = v.at("seed");
        r.stations = v.value("station_order", r.stations);
        while (r.spawn < int(lanes.size()) && lanes[r.spawn].name != v.at("spawn").get<std::string>())
            ++r.spawn;
        r.configure(v.at("track"));
        return r;
    }
    r.sharp = v.value("sharp", false);
    r.side = v.at("side");
    r.speed = v.at("target_mps");
    r.grade = v.at("grade_deg");
    r.amplitude = v.at("amplitude_m");
    r.length = v.at("length_m");
    r.cycles = v.at("cycles");
    r.dx = v.at("dx_m");
    r.halfWidth = v.value("half_width_m", 0.);
    r.dy = v.value("dy_m", 0.);
    r.start = v.at("start_m");
    r.configure(v.at("track"));
    return r;
}
double Road::end() const {
    return start + length * (kind == "wave" ? cycles : 1);
}
namespace {
// Five independent, progressively harder stations on each 4 m wide lane.
// The flat shoulders let the driver change lanes between stations.
double arenaHeight(double x, double y, double track, int seed, const std::array<int, 5> &stations) {
    int lane = laneAt(y);
    if (!lane || lane == 5 || std::abs(x) >= 25)
        return 0;
    const int station = int((x + 25) / 10);
    const double u = x + 20 - 10 * station, v = y - lanes[lane].y;
    const double amount = stations[station];
    const double pi = std::numbers::pi;
    auto blend = [pi](double t) { return .5 - .5 * std::cos(pi * std::clamp(t, 0., 1.)); };
    const double shoulder = blend((1.95 - std::abs(v)) / .95);
    const double window = blend((3.8 - std::abs(u)) / .8);
    if (window == 0 || shoulder == 0)
        return 0;
    auto hill = [pi](double s) {
        // Integral of a smooth ramp, with flat summit and tangent foothills.
        constexpr double ramp = .5, length = 3.25;
        auto start = [pi](double t) { return .5 * (t - ramp * std::sin(pi * t / ramp) / pi); };
        double t = std::clamp(3.5 - std::abs(s), 0., length);
        return t < ramp            ? start(t)
               : t < length - ramp ? t - .5 * ramp
                                   : length - ramp - start(length - t);
    };
    double h = .005 * amount;
    switch (lane) {
    case 1:
        return shoulder * std::tan(deg * 4 * amount) * hill(u);
    case 2:
        return shoulder * window * std::tan(deg * 2 * amount) * v * std::tanh(2 * u);
    case 3:
        return shoulder * window * 2 * h * std::sin(pi * u);
    case 4:
        return shoulder * (std::tan(deg * 2 * amount) * hill(u) +
                           window * h * (std::sin(5 * u) + .5 * std::sin(7 * u + 4 * v)));
    case 6:
    case 7: {
        // Full width, followed by a left and a right wheel strike.
        double side = u < -1 ? 1. : blend((.18 - std::abs(v - (u < 1 ? .5 : -.5) * track)) / .08);
        double half = lane == 6 ? .15 : .10;
        double dist = std::abs(u - std::clamp(std::round(.5 * u), -1., 1.) * 2);
        return shoulder * side * h * (lane == 6 ? 1 : -1) * blend((half - dist) / .05);
    }
    case 8: {
        double t = std::clamp(std::round(.5 * u), -1., 1.);
        double r = std::hypot((u - 2 * t) / .20, (v - (t == 0 ? -.5 : .5) * track) / .18);
        return -2 * h * blend(1 - r);
    }
    case 9:
        return shoulder * window * .5 * h * std::sin(2 * pi * u / .4);
    default: {
        double phase = (seed % 10007) * .017;
        return shoulder * window * h *
               (.5 * std::sin(9 * u - 2 * v + phase) + .3 * std::sin(16 * u + 6 * v - phase) +
                .2 * std::sin(23 * u - 13 * v + 2 * phase));
    }
    }
}
} // namespace
double Road::height(double x, double y) const {
    if (arena())
        return arenaHeight(x, y, track, seed, stations);
    double s = x - start;
    if (s <= 0 || kind == "flat")
        return 0;
    constexpr double pi = std::numbers::pi;
    if (kind == "uphill" || kind == "downhill") {
        // Integral of a half-cosine slope transition. Both ends are tangent to flat ground.
        double blend = std::min(.60, length * .25);
        auto ramp = [&](double t) { return .5 * (t - blend * std::sin(pi * t / blend) / pi); };
        double z = s < blend            ? ramp(s)
                   : s < length - blend ? s - .5 * blend
                                        : length - blend - ramp(std::max(0., length - s));
        return (kind == "uphill" ? 1 : -1) * std::tan(deg * grade) * z;
    }
    if (x >= end())
        return 0;
    if (kind == "bank_flip") {
        // Smoothly exchange the high and low wheels. At the two nominal
        // tracks the heights are +amplitude and -amplitude, then reversed.
        double across = std::clamp(2 * y / track, -1., 1.);
        return (side == "left" ? 1 : -1) * amplitude * across * std::sin(pi * s * cycles / length);
    }
    if (kind == "repeat_step" || kind == "repeat_pit" || kind == "alternate_step" ||
        kind == "alternate_pit") {
        const double gap = length / cycles;
        const int index = int(s / gap);
        const double center = (index + .5) * gap;
        const double first = side == "left" ? 1 : -1;
        const double sign = kind.starts_with("alternate") && index % 2 ? -first : first;
        const double v = std::abs(y - sign * .5 * track);
        if (kind.ends_with("pit")) {
            double r = std::hypot((s - center) / .14, v / .17);
            return r < 1 ? -.5 * amplitude * (1 + std::cos(pi * r)) : 0.;
        }
        double edge = std::clamp((.125 - std::abs(s - center)) / .04, 0., 1.);
        return amplitude * edge * std::clamp((.17 - v) / .05, 0., 1.);
    }
    if (kind == "route") {
        // Mirror the ramp about a flat tangent at the crest. The surface
        // returns to zero and carries exactly the same obstacles as rough.
        Road section = *this;
        section.kind = "rough";
        double bumps = section.height(x, y);
        section.kind = "uphill";
        section.length = .5 * length;
        return section.height(start + std::min(s, length - s), y) + bumps;
    }
    if (kind == "rough") {
        // Five consecutive obstacles on the same open-loop course. No reset
        // or intervention between wheel impacts.
        Road piece = *this;
        if (s < .2 * length) {
            piece.kind = "step";
            piece.length = .24;
        } else if (s < .38 * length) {
            piece.kind = "groove";
            piece.start += .2 * length;
            piece.length = .10;
        } else if (s < .76 * length) {
            int index = s < .58 * length ? 0 : 1;
            piece.kind = "pit";
            piece.side = index == 0 ? "left" : "right";
            piece.start = targetCenter(index) - .14;
            piece.length = .28;
        } else {
            piece.kind = "wave";
            piece.start += .76 * length;
            piece.length = .24 * length / cycles;
        }
        return piece.height(x, y);
    }
    if (kind == "wave") {
        double fade = std::min({1., s / (.25 * length), (end() - x) / (.25 * length)});
        return amplitude * std::sin(2 * pi * s / length) * (.5 - .5 * std::cos(pi * fade));
    }
    double dy = std::abs((side == "both" ? std::abs(y) : side == "left" ? y : -y) - track * .5);
    if (sharp)
        return side == "both" || dy <= .135 ? (kind == "step" ? amplitude : -amplitude) : 0.;
    if (kind == "pit") {
        double a = 2 * s / length - 1, b = dy / .16;
        double d = std::sqrt(a * a + b * b);
        return d < 1 ? -.5 * amplitude * (1 + std::cos(pi * d)) : 0.;
    }
    double across = side == "both" ? 1 : std::clamp((.16 - dy) / .05, 0., 1.);
    double edge = std::min(.01, length * .20);
    double profile = std::min({1., s / edge, (length - s) / edge});
    return amplitude * across * profile * (kind == "step" ? 1 : -1);
}
std::string Road::generate(std::string xml) const {
    auto at = xml.find("<geom name=\"floor\"");
    require(at != std::string::npos, "missing ground");
    if (sharp) {
        // Flat shoulders are continuous under the unaffected wheel. Split
        // the affected lane into three adjoining, non-overlapping boxes.
        std::ostringstream slabs;
        slabs.imbue(std::locale::classic());
        slabs << std::setprecision(17);
        int i = 0;
        auto block = [&](double x0, double x1, double y0, double y1, double top) {
            constexpr double bottom = -.3;
            slabs << "<geom name=\"" << surfaceName(i++) << "\" type=\"box\" pos=\"" << .5 * (x0 + x1)
                  << " " << .5 * (y0 + y1) << " " << .5 * (top + bottom) << "\" size=\""
                  << .5 * (x1 - x0) << " " << .5 * (y1 - y0) << " " << .5 * (top - bottom)
                  << "\" material=\"floor\"/>\n";
        };
        double y = side == "right" ? -.5 * track : .5 * track;
        double lo = side == "both" ? -halfWidth : y - .135, hi = side == "both" ? halfWidth : y + .135;
        block(-2., start, lo, hi, 0.);
        block(start, end(), lo, hi, kind == "step" ? amplitude : -amplitude);
        block(end(), lastX(), lo, hi, 0.);
        if (side != "both") {
            block(-2., lastX(), -halfWidth, lo, 0.);
            block(-2., lastX(), hi, halfWidth, 0.);
        }
        require(i == surfaces(), "missing ground segment");
        xml.replace(at, xml.find("/>", at) - at + 2, slabs.str());
        return xml;
    }
    // Normalized elevations are embedded, so replay needs no external asset.
    int nx = cols();
    double width = (nx - 1) * dx;
    const int ny = rows();
    const double halfY = this->halfY();
    const double left = arena() ? -30. : -2.;
    const double midY = arena() ? -3. : 0.;
    std::vector<double> z;
    z.reserve(nx * ny);
    for (int j = ny - 1; j >= 0; --j) {
        double y = midY - halfY + j * (2 * halfY / (ny - 1));
        for (int i = 0; i < nx; i++)
            z.push_back(height(i * dx + left, y));
    }
    auto [low, high] = std::minmax_element(z.begin(), z.end());
    double span = std::max(1.e-6, *high - *low);
    std::ostringstream asset, ground;
    asset.imbue(std::locale::classic());
    ground.imbue(std::locale::classic());
    asset << std::setprecision(15) << "<hfield name=\"road\" size=\"" << width / 2 << " " << halfY << " "
          << span << " .3\" nrow=\"" << ny << "\" ncol=\"" << nx << "\" elevation=\"";
    if (arena())
        asset << std::setprecision(9);
    for (double v : z)
        asset << (v - *low) / span << " ";
    asset << "\"/>\n";
    ground << std::setprecision(15) << "<geom name=\"floor\" type=\"hfield\" hfield=\"road\" pos=\""
           << width / 2 + left << " " << midY << " " << *low << "\" material=\"floor\"/>";
    if (arena()) {
        for (int i = 1; i < surfaces(); ++i)
            ground << "<geom name=\"" << surfaceName(i) << "\" type=\"box\" pos=\"" << 20 * (i - 2)
                   << " 27 -.15\" size=\"10 3 .15\" material=\"floor\"/>\n";
    }
    xml.replace(at, xml.find("/>", at) - at + 2, ground.str());
    xml.insert(xml.find("</asset>"), asset.str());
    return xml;
}
} // namespace traybot
