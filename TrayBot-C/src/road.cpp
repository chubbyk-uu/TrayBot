#include "tb/road.hpp"
#include <iomanip>
#include <sstream>
namespace traybot {
void Road::configure(double wheelTrack) {
    track = wheelTrack;
    bool incline = kind == "uphill" || kind == "downhill";
    bool local = kind == "step" || kind == "groove" || kind == "pit";
    require(local || incline || mixed() || kind == "flat" || kind == "wave",
            "expected flat, uphill, downhill, wave, step, groove, pit, rough or route");
    require(side == "both" || side == "left" || side == "right", "invalid wheel side");
    require(local || side == "both", "side is for obstacles");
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
        dx = local || mixed() ? .01 : .04;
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
}
Json Road::config() const {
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
            {"rows", rows()},
            {"cols", cols()}};
}
Road Road::load(const Json &v) {
    Road r;
    r.kind = v.at("kind");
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
double Road::height(double x, double y) const {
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
    std::vector<double> z;
    z.reserve(nx * ny);
    for (int j = ny - 1; j >= 0; --j) {
        double y = -halfY + j * (2 * halfY / (ny - 1));
        for (int i = 0; i < nx; i++)
            z.push_back(height(i * dx - 2., y));
    }
    auto [low, high] = std::minmax_element(z.begin(), z.end());
    double span = std::max(1.e-6, *high - *low);
    std::ostringstream asset, ground;
    asset << std::setprecision(15) << "<hfield name=\"road\" size=\"" << width / 2 << " " << halfY << " "
          << span << " .3\" nrow=\"" << ny << "\" ncol=\"" << nx << "\" elevation=\"";
    for (double v : z)
        asset << (v - *low) / span << " ";
    asset << "\"/>\n";
    ground << std::setprecision(15) << "<geom name=\"floor\" type=\"hfield\" hfield=\"road\" pos=\""
           << width / 2 - 2 << " 0 " << *low << "\" material=\"floor\"/>";
    xml.replace(at, xml.find("/>", at) - at + 2, ground.str());
    xml.insert(xml.find("</asset>"), asset.str());
    return xml;
}
} // namespace traybot
