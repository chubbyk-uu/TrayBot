#include "tb/model.hpp"
#include "tb/road.hpp"
#include <iomanip>
#include <iostream>
#include <sstream>
namespace traybot {
namespace {
constexpr const char *joints[] = {"left", "right", "pitch", "roll"};
constexpr const char *motors[] = {"motor_L", "motor_R", "motor_P", "motor_T"};
const char *material(const std::string &n, char group) {
    if (n == "deck")
        return "porcelain";
    if (n.starts_with("edge"))
        return "teal";
    if (n == "M1" || n == "M2")
        return "drive";
    if (n.starts_with("stub"))
        return "chrome";
    if (group == 'P')
        return "blue";
    if (group == 'T')
        return "amber";
    if (n == "drive_pack" || n == "mast" || n == "axle_case")
        return "alloy";
    return "slate";
}
std::string vec(const V3 &v) {
    std::ostringstream o;
    o.imbue(std::locale::classic());
    o << std::setprecision(17) << v.x() << " " << v.y() << " " << v.z();
    return o.str();
}
} // namespace
void checkVersion() {
    static_assert(mjVERSION_HEADER == 4002000);
    require(mj_version() == mjVERSION_HEADER && std::string(mj_versionString()) == "4.2.0",
            "MuJoCo SDK mismatch");
}
ModelPtr loadModel(const std::string &xml) {
    checkVersion();
    mjVFS vfs;
    mj_defaultVFS(&vfs);
    char err[2048] = {};
    int added = mj_addBufferVFS(&vfs, "tb.xml", xml.c_str(), xml.size());
    ModelPtr m(added ? nullptr : mj_loadXML("tb.xml", &vfs, err, sizeof err), mj_deleteModel);
    mj_deleteVFS(&vfs);
    require(bool(m), std::string("MJCF: ") + err);
    return m;
}
// Only the training fixture combines a mobile chassis, active gimbal and rigid ball.
static bool mobile(Fixture f) {
    return f == Fixture::Free || f == Fixture::FixedBall;
}
static bool fixedBall(Fixture f) {
    return f == Fixture::Locked || f == Fixture::FixedBall;
}
static Road surfaceFor(const Design &d, Fixture f) {
    return mobile(f) && d.config.contains("road") ? Road::load(d.config.at("road")) : Road{};
}
std::string makeModel(const Design &d, Fixture f) {
    const auto surface = surfaceFor(d, f);
    const auto &start = lanes.at(surface.spawn);
    const auto &p = d.p;
    bool hasBase = mobile(f) || f == Fixture::Locked;
    bool active = mobile(f) || f == Fixture::Base;
    bool fixed = fixedBall(f);
    V3 up = V3::UnitZ(), o = up * (p.hO - p.r);
    std::ostringstream x;
    x.imbue(std::locale::classic());
    x << std::setprecision(17);
    x << R"(<mujoco model="TrayBot TB-01">
 <compiler angle="radian" inertiafromgeom="false" autolimits="true"/>
 <option integrator="implicitfast" solver="Newton" cone="elliptic" impratio="1" iterations="50" tolerance="1e-10" timestep=")"
      << seconds(p.rate.dt) << "\" gravity=\"0 0 " << -p.g << "\"/>\n";
    x << R"( <statistic center="0 0 )" << p.H * .53 << "\" extent=\"" << p.H * 1.5 << R"("/>
 <visual>
   <headlight ambient=".38 .4 .44" diffuse=".65 .65 .65" specular=".24 .24 .24"/>
   <global azimuth="145" elevation="-21" offwidth="1600" offheight="1000"/>
   <quality shadowsize="2048" numslices="24" numstacks="12"/>
   <map znear=".005" zfar="40" shadowscale=".65"/>
 </visual>
 <default>
   <geom condim="3" solref=".005 1" solimp=".95 .99 .001"/>
   <default class="trim"><geom contype="0" conaffinity="0" group="1" material="chrome"/></default>
 </default>
 <asset>
   <texture type="skybox" builtin="gradient" rgb1=".06 .11 .17" rgb2=".36 .46 .55" width="512" height="3072"/>
   <texture name="grid" type="2d" builtin="checker" mark="edge" rgb1=".22 .28 .34" rgb2=".24 .3 .36" markrgb=".38 .47 .54" width="512" height="512"/>
   <material name="floor" texture="grid" texuniform="true" texrepeat="1 1" specular=".05"/>
   <material name="alloy" rgba=".63 .73 .79 1" shininess=".55" specular=".8"/>
   <material name="chrome" rgba=".78 .85 .92 1" shininess=".7" specular=".95"/>
   <material name="slate" rgba=".21 .29 .37 1"/>
   <material name="tire" rgba=".045 .06 .08 1" specular=".1"/>
   <material name="drive" rgba=".035 .13 .19 1"/>
   <material name="teal" rgba=".01 .45 .43 1"/>
   <material name="blue" rgba=".015 .37 .77 1"/>
   <material name="amber" rgba="1 .32 .045 1"/>
   <material name="porcelain" rgba=".73 .87 .88 1" specular=".2"/>
   <material name="gold" rgba="1 .34 .02 1" specular=".6" shininess=".4"/>
 </asset>
 <worldbody>
 <light pos="1 -2 4" dir="-.35 .5 -1" type="directional" diffuse=".7 .68 .64" castshadow="true"/>
 <geom name="floor" type="plane" size="0 0 1" material="floor"/>
 <body name="F" pos=")"
      << start.x << " " << start.y << " " << p.r << "\">\n";
    if (hasBase)
        x << "<freejoint name=\"chassis\"/>\n";
    auto inertial = [&](V3 pos, double m, V3 i) {
        x << "<inertial pos=\"" << vec(pos) << "\" mass=\"" << m << "\" diaginertia=\"" << vec(i)
          << "\"/>\n";
    };
    const auto &mating = d.envelopes.at("mating_faces_only");
    require(mating.is_array() && mating.size() <= 30, "too many mating groups");
    const unsigned mask = (1u << (mating.size() + 1)) - 1;
    auto group = [&](char g, V3 offset) {
        auto a = d.group(g);
        inertial(a.center + offset, a.mass, a.I);
        for (auto &[n, b] : d.boxes)
            if (b.group == g) {
                bool hideable = n == "deck" || n.starts_with("edge");
                // A fixture welded to world is not covered by the normal parent filter.
                // Only the verified coaxial mating pairs share a bit.
                unsigned bit = 1;
                for (size_t i = 0; i < mating.size(); ++i) {
                    const auto &pair = mating.at(i);
                    if (pair.at(0) == n || pair.at(1) == n) {
                        require(bit == 1, "multiple mating groups for one body");
                        bit = 2u << i;
                    }
                }
                x << "<geom contype=\"" << bit << "\" conaffinity=\"" << (bit == 1 ? mask : mask ^ bit)
                  << "\" name=\"" << n << "\" type=\"box\" material=\"" << material(n, g) << "\" pos=\""
                  << vec(b.pos + offset) << "\" size=\"" << vec(b.size / 2) << "\" group=\""
                  << (hideable ? 2 : 0) << "\"/>\n";
            }
    };
    group('F', o);
    auto cylinder = [&](V3 pos, double radius, double half, bool y, const char *mat) {
        x << "<geom class=\"trim\" type=\"cylinder\" material=\"" << mat << "\" size=\"" << radius << " "
          << half << "\" pos=\"" << vec(pos) << "\" zaxis=\"" << (y ? "0 1 0" : "1 0 0") << "\"/>\n";
    };
    auto panel = [&](V3 pos, V3 size, const char *mat) {
        x << "<geom class=\"trim\" type=\"box\" material=\"" << mat << "\" pos=\"" << vec(pos)
          << "\" size=\"" << vec(size) << "\"/>\n";
    };
    // Decorative parts have no collision or inertia contribution.
    auto &pack = d.boxes.at("drive_pack");
    auto &mast = d.boxes.at("mast");
    for (int s : {1, -1}) {
        panel(pack.pos + o + V3(s * (pack.size.x() / 2 + .0004), 0, .015), {.0005, .124, .061}, "drive");
        for (int j = -4; j <= 4; ++j)
            panel(pack.pos + o + V3(s * (pack.size.x() / 2 + .001), .023 * j, .012), {.0004, .004, .03},
                  "slate");
        panel(mast.pos + o + V3(s * (mast.size.x() / 2 + .0005), 0, 0), {.0006, .03, d.mast * .44},
              "drive");
        panel(mast.pos + o + V3(s * (mast.size.x() / 2 + .0012), 0, 0), {.0004, .003, d.mast * .38},
              "teal");
        cylinder(o + V3(0, s * .096, 0), .014, .0006, true, "chrome");
        cylinder(o + V3(0, s * .097, 0), .009, .0006, true, "drive");
        cylinder(o + V3(0, s * .056, 0), .011, .0006, true, "chrome");
    }
    cylinder({0, 0, 0}, .018, p.track / 2, true, "drive");
    x << R"(<site name="imu_B" pos="0 0 0" size=".002" rgba="0 0 0 0"/>)";
    auto joint = [&](int i) {
        const Motor &motor = i < 2 ? p.wheel : p.gimbal;
        x << "<joint name=\"" << joints[i] << "\" type=\"hinge\" axis=\"" << (i == 3 ? "1 0 0" : "0 1 0")
          << "\" armature=\"" << motor.armature << "\"";
        if (i >= 2)
            x << " range=\"" << -p.hard << " " << p.hard << "\" solreflimit=\".004 1\"";
        x << "/>\n";
    };
    for (int i = 0; i < 2; ++i) {
        const char *n = i == 0 ? "wheel_L" : "wheel_R";
        auto &b = d.boxes.at(n);
        int side = i == 0 ? 1 : -1;
        x << "<body name=\"" << n << "\" pos=\"" << vec(b.pos + o) << "\">\n";
        if (hasBase)
            joint(i);
        double transverse = b.mass * (3 * p.r * p.r + d.width * d.width) / 12;
        inertial(V3::Zero(), b.mass, {transverse, p.wheelI, transverse});
        x << "<geom name=\"" << n << "\" type=\"cylinder\" material=\"tire\" zaxis=\"0 1 0\" size=\""
          << p.r << " " << d.width / 2 << "\"/>\n";
        double y = side * d.width * .5;
        cylinder({0, y, 0}, .8 * p.r, .001, true, "chrome");
        cylinder({0, y + side * .001, 0}, .65 * p.r, .001, true, "drive");
        cylinder({0, y + side * .002, 0}, .34 * p.r, .001, true, "teal");
        cylinder({0, y + side * .003, 0}, .18 * p.r, .001, true, "alloy");
        for (int k = 0; k < 8; ++k)
            cylinder(
                {.5 * p.r * std::sin(k * 45 * deg), y + side * .002, .5 * p.r * std::cos(k * 45 * deg)},
                .004, .001, true, "chrome");
        x << "</body>\n";
    }
    x << "<body name=\"P\" pos=\"" << vec(o) << "\"";
    if (f == Fixture::Slope)
        x << " euler=\"0 " << 5 * deg << " 0\"";
    x << ">\n";
    if (active)
        joint(2);
    group('P', V3::Zero());
    for (int s : {1, -1}) {
        cylinder({s * .042, 0, 0}, .009, .0005, false, "chrome");
        cylinder({s * .082, 0, 0}, .015, .0005, false, "chrome");
        cylinder({s * .083, 0, 0}, .009, .0005, false, s < 0 ? "blue" : "drive");
    }
    x << "<body name=\"T\">\n";
    if (active)
        joint(3);
    group('T', V3::Zero());
    x << "<site name=\"center\" pos=\"0 0 " << p.surface << "\" size=\".002\" rgba=\"0 0 0 0\"/>\n";
    if (!fixed)
        x << "</body></body></body>\n";
    x << "<body name=\"ball\" pos=\"" << (fixed ? 0. : start.x) << " " << (fixed ? 0. : start.y) << " "
      << (fixed ? p.surface : p.H) + p.radius << "\">\n";
    if (!fixed)
        x << "<freejoint name=\"sphere\"/>\n";
    inertial(V3::Zero(), p.ballMass, V3::Constant(d.ballI));
    x << "<geom name=\"ball\" type=\"sphere\" size=\"" << p.radius << "\"";
    if (f == Fixture::FixedBall)
        x << R"( contype="0" conaffinity="0")";
    x << " material=\"gold\"/></body>\n";
    if (fixed)
        x << "</body></body></body>\n";
    x << "</worldbody>\n<contact>\n";
    auto pair = [&](const char *a, const char *b, double mu) {
        x << "<pair geom1=\"" << a << "\" geom2=\"" << b << "\" condim=\"3\" solref=\""
          << (std::string_view(a).starts_with("floor") ? ".009 1" : ".005 1") << "\" solimp=\""
          << (std::string_view(a).starts_with("floor") ? ".55 .65 .001" : ".95 .99 .001")
          << "\" friction=\"" << mu << " " << mu << " 0 0 0\"/>\n";
    };
    if (hasBase) {
        int count = surface.surfaces();
        for (int i = 0; i < count; ++i) {
            auto name = Road::surfaceName(i);
            pair(name.c_str(), "wheel_L", surface.friction(i, d.muWheel));
            pair(name.c_str(), "wheel_R", surface.friction(i, d.muWheel));
        }
    }
    if (!fixed)
        pair("deck", "ball", d.muBall);
    x << "</contact><actuator>\n";
    for (int i = 0; i < 4; i++)
        if (i < 2 ? hasBase : active) {
            double limit = (i < 2 ? p.wheel : p.gimbal).limit;
            x << "<motor name=\"" << motors[i] << "\" joint=\"" << joints[i]
              << "\" gear=\"1\" ctrlrange=\"" << -limit << " " << limit << "\"/>\n";
        }
    x << R"(</actuator>
 <sensor>
 <gyro site="imu_B" name="body_gyro"/><accelerometer site="imu_B" name="body_acc"/>
 <gyro site="center" name="tray_gyro"/><accelerometer site="center" name="tray_acc"/>
 </sensor>
</mujoco>)";
    if (mobile(f) && d.config.contains("road"))
        return surface.generate(x.str());
    return x.str();
}
int index(const mjModel *m, mjtObj t, const char *n) {
    int i = mj_name2id(m, t, n);
    require(i >= 0, std::string("missing ") + n);
    return i;
}
Model::Model(const Design &d, Fixture f) : xml(makeModel(d, f)), m(loadModel(xml)), fixture(f) {
    arena = surfaceFor(d, f).arena();
    double tau = d.config.value("gimbal_tau_s", 0.);
    require(std::isfinite(tau) && tau >= 0, "invalid gimbal torque time constant");
    if (tau > 0)
        gimbalRetention = std::exp(-seconds(d.p.rate.motor) / tau);
    if (d.config.contains("challenge")) {
        const auto &a = d.config.at("challenge");
        const double jx = a.value("push_x_Ns", 0.), jy = a.value("push_y_Ns", 0.);
        require(mobile(f) && std::hypot(jx, jy) <= 10. && Pulse::start % d.p.rate.dt == 0 &&
                    Pulse::duration % d.p.rate.dt == 0,
                "invalid free-body pulse");
        pulse.force = {jx / seconds(Pulse::duration), jy / seconds(Pulse::duration)};
    }
    auto id = [&](mjtObj t, const char *n) { return index(m.get(), t, n); };
    base = id(mjOBJ_BODY, "F");
    pitch = id(mjOBJ_BODY, "P");
    tray = id(mjOBJ_BODY, "T");
    center = id(mjOBJ_SITE, "center");
    ball = id(mjOBJ_BODY, "ball");
    deck = id(mjOBJ_GEOM, "deck");
    floor = id(mjOBJ_GEOM, "floor");
    wheels = {id(mjOBJ_GEOM, "wheel_L"), id(mjOBJ_GEOM, "wheel_R")};
    rim = {id(mjOBJ_GEOM, "edge_fore"), id(mjOBJ_GEOM, "edge_aft"), id(mjOBJ_GEOM, "edge_left"),
           id(mjOBJ_GEOM, "edge_right")};
    const char *names[] = {"body_gyro", "body_acc", "tray_gyro", "tray_acc"};
    for (int i = 0; i < 4; i++) {
        sensors[i] = m->sensor_adr[id(mjOBJ_SENSOR, names[i])];
        bool present = i < 2 ? mobile(f) || f == Fixture::Locked : mobile(f) || f == Fixture::Base;
        if (!present)
            continue;
        int j = id(mjOBJ_JOINT, joints[i]);
        axes[i] = {j, m->jnt_qposadr[j], m->jnt_dofadr[j], id(mjOBJ_ACTUATOR, motors[i])};
    }
}
DataPtr Model::data() const {
    DataPtr d(mj_makeData(m.get()), mj_deleteData);
    require(bool(d), "mj_makeData");
    return d;
}
void Model::reset(mjData *d, const Params &p, double tilt, V2 offset, double trayRoll) const {
    mj_resetData(m.get(), d);
    if (mobile(fixture) || fixture == Fixture::Locked) {
        int q = m->jnt_qposadr[index(m.get(), mjOBJ_JOINT, "chassis")];
        d->qpos[q + 3] = std::cos(tilt / 2);
        d->qpos[q + 5] = std::sin(tilt / 2);
    }
    if (fixture == Fixture::FixedBall)
        require(offset.isZero(0), "fixed ball offset");
    if (trayRoll != 0) {
        require(mobile(fixture) && std::abs(trayRoll) < p.soft, "initial tray roll");
        d->qpos[axes[3].q] = trayRoll;
    }
    if (!fixedBall(fixture)) {
        mj_kinematics(m.get(), d);
        int q = m->jnt_qposadr[index(m.get(), mjOBJ_JOINT, "sphere")];
        Eigen::Map<V3> ballCenter(d->qpos + q);
        ballCenter = xyz(d->xpos, tray) +
                     rotation(d->xmat, tray) * V3(offset.x(), offset.y(), p.surface + p.radius);
    }
    mj_normalizeQuat(m.get(), d->qpos);
    mj_forward(m.get(), d);
}
Json Model::verify(const Design &d) const {
    auto state = data();
    auto &p = d.p;
    reset(state.get(), p);
    const auto surface = surfaceFor(d, fixture);
    const auto &start = lanes.at(surface.spawn);
    V3 origin(start.x, start.y, 0);
    double total = mj_getTotalmass(m.get()), height = xyz(state->xpos, pitch).z(),
           cg = xyz(state->subtree_com).z();
    require(std::abs(total - p.mass) < 1e-8 && std::abs(height - p.hO) < 1e-9,
            "assembly mass or height");
    if (fixture != Fixture::Slope)
        require(std::abs(cg - d.cg) < 1e-8, "COM mismatch");
    if (mobile(fixture)) {
        const bool rigid = fixedBall(fixture);
        require(m->nq == (rigid ? 11 : 18) && m->nv == (rigid ? 10 : 16) && m->nu == 4 &&
                    m->njnt == (rigid ? 5 : 6) && m->neq == 0 && m->ntendon == 0,
                "unexpected constraints");
        require(m->jnt_type[0] == mjJNT_FREE && (rigid || m->jnt_type[5] == mjJNT_FREE), "free joints");
        require(m->nexclude == 0 && m->body_parentid[pitch] == base && m->body_parentid[tray] == pitch &&
                    m->body_parentid[ball] == (rigid ? tray : 0) && m->body_parentid[base] == 0,
                "unexpected kinematic tree");
        if (rigid) {
            int geom = index(m.get(), mjOBJ_GEOM, "ball");
            require(!m->geom_contype[geom] && !m->geom_conaffinity[geom] && m->body_jntnum[ball] == 0 &&
                        std::abs(m->body_mass[ball] - p.ballMass) < 1e-12 &&
                        (xyz(m->body_inertia, ball) - V3::Constant(d.ballI)).norm() < 1e-12,
                    "fixed ball binding");
            for (int i = 0; i < m->npair; ++i)
                require(m->pair_geom1[i] != geom && m->pair_geom2[i] != geom, "fixed ball pair");
        }
        require((xyz(state->site_xpos, center) - origin - V3(0, 0, p.H)).norm() < 1e-9 &&
                    m->site_bodyid[center] == tray,
                "tray sensor frame");
        for (int i = 0; i < 4; i++)
            require(axes[i].q == 7 + i && axes[i].v == 6 + i && axes[i].motor == i,
                    "wrong motor order or joint address");
        for (int b = 1; b < m->nbody; b++)
            require(m->body_gravcomp[b] == 0 && m->body_mocapid[b] < 0, "assisted body");
        for (int j = 0; j < m->njnt; ++j)
            require(m->jnt_stiffness[j] == 0, "joint spring");
    }
    auto pairFriction = [&](int u, int v, double expected) {
        for (int j = 0; j < m->npair; j++) {
            int a = m->pair_geom1[j], b = m->pair_geom2[j];
            if ((u == a && v == b) || (u == b && v == a)) {
                require(m->pair_dim[j] == 3 && m->pair_friction[5 * j] == expected &&
                            m->pair_friction[5 * j + 1] == expected,
                        "sliding friction");
                return;
            }
        }
        throw std::runtime_error("missing contact pair");
    };
    if (mobile(fixture) || fixture == Fixture::Locked)
        for (auto wheel : wheels)
            for (int i = 0; i < m->body_geomnum[0]; ++i)
                pairFriction(wheel, m->body_geomadr[0] + i, surface.friction(i, d.muWheel));
    if (!fixedBall(fixture))
        pairFriction(deck, index(m.get(), mjOBJ_GEOM, "ball"), d.muBall);
    Json bindings = Json::array();
    for (int i = 0; i < 4; i++) {
        const auto &[j, q, v, u] = axes[i];
        if (j < 0)
            continue;
        const auto &spec = i < 2 ? p.wheel : p.gimbal;
        require(m->jnt_type[j] == mjJNT_HINGE && q >= 0 && q < m->nq && v >= 0 && v < m->nv &&
                    m->actuator_trnid[2 * u] == j && m->actuator_gear[6 * u] == 1 &&
                    xyz(m->jnt_axis, j).isApprox(V3::Unit(i == 3 ? 0 : 1)) &&
                    std::abs(m->dof_armature[v] - spec.armature) < 1e-12 &&
                    m->dof_frictionloss[v] == 0 && m->dof_damping[v] == 0 &&
                    m->actuator_ctrllimited[u] && m->actuator_ctrlrange[2 * u + 1] == spec.limit &&
                    m->actuator_ctrlrange[2 * u] == -spec.limit,
                "joint binding");
        if (i >= 2)
            require(m->jnt_limited[j] && m->jnt_range[2 * j] == -p.hard &&
                        m->jnt_range[2 * j + 1] == p.hard,
                    "gimbal limit");
        bindings.push_back({{"name", joints[i]},
                            {"axis", i == 3 ? "+X" : "+Y"},
                            {"qpos", q},
                            {"dof", v},
                            {"motor", u}});
    }
    if (fixture != Fixture::Slope) {
        int blocked = 0;
        for (auto &[n, b] : d.boxes) {
            int id = index(m.get(), mjOBJ_GEOM, n.c_str());
            for (auto &[other, unused] : d.boxes)
                if (n < other) {
                    int next = index(m.get(), mjOBJ_GEOM, other.c_str());
                    if ((m->geom_contype[id] & m->geom_conaffinity[next]) ||
                        (m->geom_contype[next] & m->geom_conaffinity[id]))
                        continue;
                    bool seat = false;
                    for (auto &pair : d.envelopes.at("mating_faces_only"))
                        seat |= (pair[0] == n && pair[1] == other) || (pair[0] == other && pair[1] == n);
                    require(seat, "unexpected collision mask: " + n + "/" + other);
                    ++blocked;
                }
            require(m->geom_contype[id] && m->geom_conaffinity[id] &&
                        (xyz(state->geom_xpos, id) - origin - b.pos - p.hO * V3::UnitZ()).norm() < 1e-9,
                    "geom pose: " + n);
            if (b.group != 'W')
                require((2 * xyz(m->geom_size, id) - b.size).norm() < 1e-9, "geom size: " + n);
            else
                require(m->geom_type[id] == mjGEOM_CYLINDER &&
                            std::abs(rotation(state->geom_xmat, id)(1, 2) - 1) < 1e-10 &&
                            m->geom_size[3 * id] == p.r && m->geom_size[3 * id + 1] == d.width * .5,
                        "wheel");
        }
        require(blocked == 4, "wrong seat exclusions");
        for (auto &[name, b] : d.groups) {
            int id = index(m.get(), mjOBJ_BODY, std::string(1, name).c_str());
            require(std::abs(m->body_mass[id] - b.mass) < 1e-9 &&
                        (xyz(m->body_inertia, id) - b.I).norm() < 1e-9,
                    "body inertia");
        }
        for (int i = 0; i < state->ncon; i++)
            require(state->contact[i].dist >= -1e-8, "reset penetration");
    }
    return {{"nq", m->nq}, {"nv", m->nv},   {"nu", m->nu},       {"mass", total},
            {"cg_m", cg},  {"O_m", height}, {"joints", bindings}};
}
} // namespace traybot
