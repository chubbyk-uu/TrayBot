#include "tb/design.hpp"
#include <fstream>
#include <set>
namespace traybot {
void require(bool ok, const std::string &why) {
    if (!ok)
        throw std::runtime_error(why);
}
Json readJson(const fs::path &file) {
    std::ifstream in(file);
    require(in.good(), "cannot open " + file.string());
    return Json::parse(in);
}
void save(const fs::path &f, const std::string &content) {
    std::ofstream out(f);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out << content;
    out.close();
}
static V3 v3(const Json &a) {
    require(a.size() == 3, "expected three coordinates");
    return V3(a.at(0), a.at(1), a.at(2));
}
static Json array(const V3 &v) {
    return {v.x(), v.y(), v.z()};
}
static bool close(double x, double y) {
    return std::abs(x - y) < 1e-9;
}
static double positive(const Json &j, const char *name) {
    double v = j.at(name);
    require(v > 0 && std::isfinite(v), std::string("invalid ") + name);
    return v;
}
static Rates schedule(const Json &c) {
    const auto &r = c.at("rates_hz");
    auto period = [&](const char *name) {
        double h = positive(r, name);
        require(h <= 1e6 && h == std::floor(h) && 1000000 % int(h) == 0, "rate must divide 1 MHz");
        return 1000000 / int(h);
    };
    Rates t{period("physics"), period("motor"), period("imu"),
            period("balance"), period("ir"),    period("motion")};
    require(close(seconds(t.dt), positive(c, "physics_dt")) && t.imu == period("encoder") &&
                t.inner == period("tray") && t.outer == period("ball_control") &&
                r.at("ir") == c.at("ir").at("rate_hz"),
            "conflicting rates");
    double display = positive(r, "display");
    require(display >= 30 && display <= 1000 && display == std::floor(display),
            "display must be 30..1000 Hz");
    require(t.motor % t.dt == 0 && t.imu % t.dt == 0 && t.ir % t.dt == 0 && t.inner % t.motor == 0 &&
                t.outer % t.inner == 0 && t.inner % t.imu == 0,
            "incompatible sampling intervals");
    return t;
}
void selectHardware(Json &config, const Json &catalog, const std::string &name) {
    require(!config.contains("hardware") && catalog.contains(name), "unknown or repeated hardware");
    const auto &spec = catalog.at(name);
    require(spec.is_object() && !spec.empty(), "empty hardware configuration");
    for (const auto &[key, value] : spec.items()) {
        require(key == "drive_pack" || key == "axle_case" || key == "wheel_radius" ||
                    key == "wheel_mass" || key == "track" || key == "reflected_inertia_per_wheel" ||
                    key == "wheel_motor",
                "unsupported hardware override: " + key);
        config[key] = value;
    }
    config["hardware"] = name;
}
Design assemble(Json c, const Json &geom, bool computeLqr) {
    Design d;
    d.config = c;
    d.envelopes = geom;
    auto &p = d.p;
    require(c.value("gimbal_tau_s", 0.) >= 0., "invalid gimbal torque time constant");
    auto &t = c.at("tray");
    auto &ir = c.at("ir");
    auto &s = c.at("sizing_only");
    auto &motion = c.at("motion");
    p.rate = schedule(c);
    require(p.rate.imu * 512 >= 250000, "IMU history shorter than filter reset window");
    double h = positive(c, "tray_height_mm");
    require(h >= 630 && h <= 1030 && h >= c.at("range_mm").at(0).get<double>() &&
                h <= c.at("range_mm").at(1).get<double>(),
            "height must be 630..1030 mm");
    d.mode = c.at("mast_mass_mode");
    require(d.mode == "fixed_mass" || d.mode == "linear_density", "unknown mast mode");
    p.g = positive(c, "g");
    p.H = h * .001;
    p.r = positive(c, "wheel_radius");
    d.width = positive(c, "wheel_width");
    p.track = positive(c, "track");
    p.surface = positive(t, "pitch_to_surface_mm") * .001;
    p.hO = p.H - p.surface;
    p.clear = positive(t, "clear");
    p.radius = positive(c, "ball_radius");
    p.ballMass = positive(c, "ball_mass");
    p.soft = positive(t, "soft_deg") * deg;
    p.hard = positive(t, "hard_deg") * deg;
    require(p.soft < p.hard && p.hard < 45 * deg && p.radius * 2 < p.clear, "invalid ball or limits");
    // Old recordings used the nominal angle for both servo targets.
    auto target = [&](const char *key) {
        double a = t.contains(key) ? positive(t, key) * deg : p.soft;
        require(a >= p.soft && a < p.hard, "invalid joint target limit");
        return a;
    };
    p.jointTargetLimit = {target("pitch_target_deg"), target("roll_target_deg")};
    p.jointSpeed = positive(s, "axis_speed");
    p.jointAccel = positive(s, "axis_acceleration");
    p.bodyLimit = positive(s, "body_tilt_deg") * deg;
    p.bodyRate = positive(s, "body_speed_norm");
    p.bodyAccel = positive(s, "body_alpha_norm");
    p.axleAccel = positive(s, "axle_accel_norm");
    p.ballForce = positive(s, "ball_force_cap");
    p.first = ir.at("first");
    p.pitch = positive(ir, "pitch");
    p.beamHeight = positive(ir, "beam_z_above_deck");
    double latency = ir.at("latency");
    require(latency >= 0 && latency <= .1, "invalid delay");
    p.latency = std::llround(latency * 1e6);
    // Worst-case optical jitter is 100 ms. Scans are enqueued before delivery.
    require((p.latency + 100000 + p.rate.motor - 1) / p.rate.ir < 64,
            "optical latency and sample rate exceed delivery queue capacity");
    require(ir.at("count_per_axis") == 160 && close(p.pitch * 160, p.clear) &&
                close(p.first, -(p.clear - p.pitch) / 2) && p.beamHeight < 2 * p.radius,
            "invalid light curtain");
    d.muWheel = positive(c.at("sliding_mu"), "wheel_floor");
    d.muBall = positive(c.at("sliding_mu"), "ball_deck");
    p.vNom = p.standardSpeed = positive(motion, "v_nominal");
    p.aNom = positive(motion, "a_nominal");
    p.jerk = positive(motion, "jerk_nominal");
    p.yawNom = positive(motion, "yaw_rate_nominal");
    p.vStress = positive(motion, "v_stress");
    p.aStress = positive(motion, "a_stress");
    // Old recordings have neither the selector nor the optional sport settings.
    p.sportDrive = c.value("drive_profile", "standard") == "sport";
    p.impactGuard = c.value("impact_guard", false);
    if (p.sportDrive) {
        const auto &sport = c.at("sport_drive");
        p.vNom = positive(sport, "v_max");
        p.aNom = positive(sport, "a_max");
        p.jerk = positive(sport, "jerk");
        p.yawNom = positive(sport, "yaw_rate");
        p.yawAccel = positive(sport, "yaw_accel");
        p.yawJerk = positive(sport, "yaw_jerk");
        p.lateralAccel = positive(sport, "lateral_accel");
        require(p.vNom <= p.vStress && p.aNom <= p.aStress, "sport exceeds stress limits");
    }
    auto motor = [](const Json &m, double inertia, double ceiling) {
        Motor a{positive(m, "continuous"), positive(m, "knee_rpm") / rpm,
                positive(m, "no_load_rpm") / rpm, inertia};
        require(a.limit <= ceiling && a.limit <= positive(m, "peak") && a.knee < a.noLoad,
                "invalid continuous motor curve");
        return a;
    };
    // A separate wheel rating is only available on explicitly selected chassis.
    // The actuator never draws on the transient peak, including during braking.
    const double wheelCeiling = c.value("hardware", "base") == "base" ? 4.
                                : c.at("hardware") == "d250"          ? 8.
                                                                      : 6.;
    p.wheel = motor(c.at("wheel_motor"), positive(c, "reflected_inertia_per_wheel"), wheelCeiling);
    p.gimbal = motor(c.at("tray_motor_each"), positive(c.at("tray_motor_each"), "armature"), 4.);
    if (c.contains("drive_probe")) {
        // Counterfactual curves for diagnosis only. Keep the physical BOM,
        // control gains, commands, gear inertia and shared limiter unchanged.
        const auto &probe = c.at("drive_probe");
        require(c.contains("road") && c.contains("hardware") && p.wheel.limit == 6. &&
                    (probe == "torque" || probe == "speed" || probe == "both"),
                "invalid drive probe configuration");
        if (probe != "speed")
            p.wheel.limit = 8.;
        if (probe != "torque") {
            p.wheel.knee = 420. / rpm;
            p.wheel.noLoad = 560. / rpm;
        }
    }
    auto add = [&](std::string n, char g, double m, const V3 &pos, const V3 &size) {
        require(!n.empty() && n.find_first_not_of(
                                  "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-") ==
                                  std::string::npos,
                "invalid MJCF box name");
        require(m >= 0 && std::isfinite(m) && pos.allFinite() && size.allFinite() && size.minCoeff() > 0,
                "invalid box " + n);
        require(d.boxes.emplace(n, Box{g, m, pos, size}).second, "duplicate box " + n);
    };
    for (const auto &row : geom.at("boxes")) {
        const auto g = row.at(1).get<std::string>();
        require(g == "F" || g == "P" || g == "T", "invalid group");
        add(row.at(0), g[0], row.at(2), v3(row.at(3)) * .001, v3(row.at(4)) * .001);
    }
    if (c.contains("challenge")) {
        // Extra mass is uniformly distributed within the existing deck envelope.
        // Only the plant gets these parameters. Recompute its full inertia below.
        const auto &a = c.at("challenge");
        require(std::hypot(a.value("push_x_Ns", 0.), a.value("push_y_Ns", 0.)) <= 10.,
                "invalid free-body pulse");
        double kg = a.value("payload_kg", 0.);
        require(kg >= 0 && kg <= 5, "payload must be in [0,5] kg");
        d.boxes.at("deck").mass += kg;
        d.muWheel = a.value("wheel_mu", d.muWheel);
        d.muBall = a.value("ball_mu", d.muBall);
        require(d.muWheel >= .02 && d.muWheel <= 2 && d.muBall >= .02 && d.muBall <= 2,
                "test friction must be in [0.02,2]");
    }
    const auto &deck = d.boxes.at("deck");
    const double outer = t.at("outer"), thickness = (outer - p.clear) / 2, height = t.at("rim_height");
    const auto &bridge = d.boxes.at("bridge");
    require(deck.group == 'T' && close(deck.pos.z() + deck.size.z() / 2, p.surface) &&
                close(deck.size.x(), outer) && close(deck.size.y(), outer) &&
                close(deck.size.z(), t.at("deck_thickness")),
            "tray dimensions mismatch");
    for (int axis : {0, 1})
        for (int sign : {-1, 1}) {
            const auto &rim = d.boxes.at(axis ? (sign > 0 ? "edge_left" : "edge_right")
                                              : (sign > 0 ? "edge_fore" : "edge_aft"));
            require(rim.group == 'T' && close(rim.size.z(), height) &&
                        close(rim.pos.z(), p.surface + height / 2) && close(rim.pos[1 - axis], 0) &&
                        close(rim.size[axis], thickness) &&
                        close(rim.size[1 - axis], axis ? p.clear : outer) &&
                        close(2 * sign * rim.pos[axis] - thickness, p.clear),
                    "rim dimensions mismatch");
        }
    auto &pack = c.at("drive_pack");
    auto &col = c.at("column_reference");
    V3 size = .001 * v3(pack.at("size_mm"));
    double bottom = positive(pack, "bottom_mm") * .001, top = bottom + size.z();
    d.mast = p.hO + bridge.pos.z() - bridge.size.z() * .5 - top;
    require(d.mast > 0 && bottom >= .03 && (p.track - d.width - size.y()) * .5 >= .003,
            "drive clearance");
    add("drive_pack", 'F', positive(pack, "mass"), {0, 0, bottom + size.z() * .5 - p.hO}, size);
    // A stepped housing has a narrower, load-bearing axle case directly under
    // the main cabinet. Both are physical solids in the same rigid body.
    if (c.contains("axle_case")) {
        const auto &axle = c.at("axle_case");
        V3 dims = .001 * v3(axle.at("size_mm"));
        require(dims.x() <= size.x() && (p.track - d.width - dims.y()) * .5 >= .003 &&
                    bottom - dims.z() >= .03,
                "axle case clearance");
        add("axle_case", 'F', positive(axle, "mass"), {0, 0, bottom - dims.z() * .5 - p.hO}, dims);
    }
    const auto &seat = d.boxes.at(c.contains("axle_case") ? "axle_case" : "drive_pack");
    const double axleOffset = std::abs(p.r - p.hO - seat.pos.z());
    require(seat.size.z() * .5 - axleOffset >= .018 - 1e-9 && seat.size.x() >= .036,
            "axle outside bearing housing");
    double m =
        positive(col, "kg") * (d.mode == "fixed_mass" ? 1 : 1000 * d.mast / positive(col, "length_mm"));
    auto &section = col.at("section_mm");
    add("mast", 'F', m, {0, 0, top + d.mast / 2 - p.hO},
        {section.at(0).get<double>() * .001, section.at(1).get<double>() * .001, d.mast});
    double w = positive(c, "wheel_mass");
    for (int side : {1, -1})
        add(side > 0 ? "wheel_L" : "wheel_R", 'W', w, {0, side * p.track * .5, p.r - p.hO},
            {2 * p.r, d.width, 2 * p.r});
    p.wheelI = w * p.r * p.r / 2;
    d.ballI = .4 * p.ballMass * p.radius * p.radius;
    double z = p.H + p.radius - p.r;
    p.mass = p.ballMass + 2 * w;
    p.ml = p.ballMass * z;
    p.inertia = d.ballI + p.ballMass * z * z;
    for (char g : std::string("FPT")) {
        Group &a = d.groups[g];
        for (auto &[n, b] : d.boxes)
            if (b.group == g) {
                a.mass += b.mass;
                a.center += b.mass * b.pos;
            }
        require(a.mass > 0, "empty group");
        a.center /= a.mass;
        M3 I = M3::Zero();
        for (auto &[n, b] : d.boxes)
            if (b.group == g) {
                V3 q = b.pos - a.center;
                I += b.mass * (M3::Identity() * q.squaredNorm() - q * q.transpose());
                I.diagonal().array() += b.mass * (b.size.squaredNorm() - b.size.array().square()) / 12;
            }
        a.I = I.diagonal();
        require(a.center.head<2>().norm() < 1e-9 && (I - M3(a.I.asDiagonal())).norm() < 1e-10 &&
                    a.I.minCoeff() > 0,
                "asymmetric or invalid inertia");
        double rel = p.hO + a.center.z() - p.r;
        p.mass += a.mass;
        p.ml += a.mass * rel;
        p.inertia += a.I.y() + a.mass * rel * rel;
    }
    d.cg = p.r + p.ml / p.mass;
    p.turnDrag = d.muWheel * p.mass * p.g * d.width * .5 * p.r / p.track;
    auto P = d.group('P'), T = d.group('T');
    p.offsetMass = T.mass * T.center.z();
    const double pitchFrameI = P.I.y() + P.mass * P.center.z() * P.center.z();
    p.jointI = {pitchFrameI + T.I.y() + p.offsetMass * T.center.z(),
                T.I.x() + p.offsetMass * T.center.z()};
    const auto &frame = d.group('F');
    const double arm = p.hO + frame.center.z() - p.r;
    const double wheels = 2 * w * ((3 * p.r * p.r + d.width * d.width) / 12 + p.track * p.track / 4);
    const double spin = .5 * (p.wheelI + p.wheel.armature) * std::pow(p.track / p.r, 2);
    p.yawEffort = (frame.I.z() + P.I.z() + T.I.z() + d.ballI + wheels + spin) * p.r / p.track;
    p.support = {frame.mass + 2 * w,
                 frame.mass * arm,
                 frame.I.x() + frame.mass * arm * arm + wheels,
                 frame.I.z() + wheels - frame.I.y() - frame.mass * arm * arm - 2 * p.wheelI,
                 T.I.z(),
                 T.I.z() - p.jointI[0] + pitchFrameI,
                 P.I.z(),
                 P.I.x(),
                 d.width};
    if (!computeLqr)
        return d;
    p.lqr =
        solveLqr(p.mass, p.ml, p.inertia, p.r, p.wheelI, p.wheel.armature, p.g, seconds(p.rate.inner));
    if (p.sportDrive) {
        // Short masts need more pitch per unit acceleration. Leave 9% of the sizing
        // angle for transients in the same lean model used by Classical::track.
        const double C = p.lqr.D(1, 0) + p.r * p.lqr.D(0, 0);
        const double scale = std::min(1., .91 * p.bodyLimit * p.ml * p.g / (C * p.aNom));
        p.aNom *= scale;
        // Diagonal stick reversals also load the pivot laterally. Derate v*yaw
        // more than straight acceleration without reducing the in-place spin.
        p.lateralAccel *= scale * scale;
    }
    return d;
}
Params Design::controllerParams() const {
    if (!config.contains("challenge"))
        return p;
    auto nominal = config;
    nominal.erase("challenge");
    return assemble(nominal, envelopes).p;
}
Json Design::summary() const {
    Json groupsOut;
    for (auto &[k, b] : groups)
        groupsOut[std::string(1, k)] = {
            {"kg", b.mass}, {"z_O_m", b.center.z()}, {"I_C_kgm2", array(b.I)}};
    Json specs;
    for (auto &[n, b] : boxes)
        specs[n] = {{"group", std::string(1, b.group)},
                    {"kg", b.mass},
                    {"center_O_m", array(b.pos)},
                    {"size_xyz_m", array(b.size)}};
    const auto &k = p.lqr.K;
    auto &s = config.at("sizing_only");
    double aO = p.axleAccel + (p.hO - p.r) * (p.bodyAccel + p.bodyRate * p.bodyRate);
    auto moment = [&](char name, double w, double a, double tilt) {
        auto b = group(name);
        V3 I = b.I;
        I.head<2>().array() += b.mass * b.center.z() * b.center.z();
        return b.mass * std::abs(b.center.z()) * (p.g * std::sin(std::min(tilt, 90 * deg)) + aO) +
               I.maxCoeff() * a + .5 * (I.maxCoeff() - I.minCoeff()) * w * w;
    };
    double w = p.jointSpeed, acc = p.jointAccel + p.bodyRate * w;
    double M2 = moment('T', p.bodyRate + std::sqrt(2.) * w, p.bodyAccel + std::sqrt(2.) * acc + w * w,
                       p.bodyLimit + std::acos(std::pow(std::cos(p.soft), 2))) +
                p.ballForce * std::hypot(std::sqrt(2.) * (p.clear * .5 - p.radius), p.surface) +
                positive(s, "joint_drag_allowance") + p.gimbal.armature * p.jointAccel;
    double M1 = M2 + moment('P', p.bodyRate + w, p.bodyAccel + acc, p.bodyLimit + p.soft);
    return {{"mode", mode},
            {"H_mm", config.at("tray_height_mm")},
            {"O_z_mm", 1000 * p.hO},
            {"mast_mm", 1000 * mast},
            {"mast_kg", boxes.at("mast").mass},
            {"loaded_kg", p.mass},
            {"cg_z_mm", cg * 1000},
            {"ml", p.ml},
            {"J", p.inertia},
            {"groups", groupsOut},
            {"cylinder_y_I", p.wheelI},
            {"sphere_I", ballI},
            {"assembly_zero", {{"geometry", specs}}},
            {"lqr",
             {{"K", {k(0), k(1), k(2), k(3)}},
              {"spectral_radius", p.lqr.radius},
              {"residual", p.lqr.residual}}},
            {"motor", {{"gimbal", {{"M1_Nm", M1}, {"M2_Nm", M2}, {"aO", aO}}}}}};
}
// Separating-axis projection bounds with a Lipschitz deduction between grid points.
static double gap(const Box &a, const Box &b, const M3 &R) {
    V3 d = R * b.pos - a.pos, ha = a.size * .5, hb = b.size * .5;
    M3 C = R.cwiseAbs();
    double best = std::max((d.cwiseAbs() - ha - C * hb).maxCoeff(),
                           ((R.transpose() * d).cwiseAbs() - hb - C.transpose() * ha).maxCoeff());
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            int u = (i + 1) % 3, v = (i + 2) % 3, k = (j + 1) % 3, l = (j + 2) % 3;
            double mag = std::sqrt(C(u, j) * C(u, j) + C(v, j) * C(v, j));
            if (mag > 1e-8)
                best = std::max(best, (std::abs(d(v) * R(u, j) - d(u) * R(v, j)) - ha(u) * C(v, j) -
                                       ha(v) * C(u, j) - hb(k) * C(i, l) - hb(l) * C(i, k)) /
                                          mag);
        }
    return best;
}
Json Design::sweep() const {
    auto &s = config.at("sweep");
    double step = positive(s, "step_deg");
    require(step >= .25 && step <= 2, "sweep resolution");
    int n = std::ceil(p.hard / (step * deg) - 1e-12);
    double dq = p.hard / n;
    double worst = 1e9, bound = 1e9;
    Json rows = Json::array(), critical;
    auto isF = [](char g) { return g == 'W' ? 'F' : g; };
    auto radius = [](const Box &a) { return (a.pos.cwiseAbs() + a.size * .5).norm(); };
    int seats = 0;
    for (auto &[na, a] : boxes)
        for (auto &[nb, b] : boxes) {
            char A = isF(a.group), B = isF(b.group);
            if (A >= B)
                continue;
            auto &faces = envelopes.at("mating_faces_only");
            if (std::find(faces.begin(), faces.end(), Json::array({na, nb})) != faces.end()) {
                int k = A == 'F' ? 1 : 0;
                require(close(std::abs(a.pos(k) - b.pos(k)), .5 * (a.size(k) + b.size(k))) &&
                            b.pos.cross(V3::Unit(k)).norm() < 1e-10,
                        "joint seat mismatch");
                ++seats;
                continue;
            }
            double smallest = 1e9, qp = 0, qr = 0;
            int np = A == 'F' ? n : 0, nr = B == 'T' ? n : 0;
            for (int i = -np; i <= np; i++) {
                auto R = ry(i * dq);
                for (int j = -nr; j <= nr; j++) {
                    double value = gap(a, b, R * rx(j * dq));
                    if (value < smallest) {
                        smallest = value;
                        qp = i * dq;
                        qr = j * dq;
                    }
                }
            }
            double between = smallest - std::min(radius(a), radius(b)) * dq * (np && nr ? 1 : .5);
            Json row = {{"a", na},
                        {"b", nb},
                        {"p_deg", qp / deg},
                        {"r_deg", qr / deg},
                        {"grid_mm", smallest * 1000},
                        {"between_grid_bound_mm", between * 1000}};
            rows.push_back(row);
            if (between < bound) {
                critical = row;
                bound = between;
            }
            worst = std::min(worst, smallest);
        }
    require(seats == 4 && seats == int(envelopes.at("mating_faces_only").size()), "missing shaft seats");
    return {{"pairs", rows.size()},
            {"grid_mm", worst * 1000},
            {"bound_mm", bound * 1000},
            {"critical", critical},
            {"rows", rows},
            {"pass", bound * 1000 >= positive(s, "min_clearance_mm")}};
}
} // namespace traybot
