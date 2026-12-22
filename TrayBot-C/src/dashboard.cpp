#include "tb/ui.hpp"
#include <GLFW/glfw3.h>
#include <cstdio>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <implot.h>

namespace traybot {
namespace {
constexpr ImU32 ink = IM_COL32(14, 24, 35, 255), card = IM_COL32(23, 36, 50, 255),
                edge = IM_COL32(49, 68, 86, 255);
constexpr ImU32 text = IM_COL32(234, 242, 248, 255), soft = IM_COL32(153, 176, 196, 255),
                mint = IM_COL32(69, 224, 192, 255), gold = IM_COL32(255, 174, 82, 255),
                blue = IM_COL32(98, 174, 255, 255), coral = IM_COL32(250, 115, 109, 255);
constexpr ImU32 series[] = {mint, blue, gold, coral};
ImFont *regular, *bold;
bool cn = false;
const char *language(const char *zh, const char *en) {
    return cn ? zh : en;
}
std::string fmt(const char *format, double value) {
    char s[64];
    std::snprintf(s, sizeof s, format, value);
    return s;
}
struct Canvas {
    ImDrawList *draw;
    float scale;
    bool over(float x, float y, float w, float h) {
        return ImGui::IsMouseHoveringRect({x, y}, {x + w, y + h}, false);
    }
    void box(float x, float y, float w, float h, ImU32 color, float rounding = 0) {
        draw->AddRectFilled({x, y}, {x + w, y + h}, color, rounding);
    }
    void label(float x, float y, std::string_view s, ImU32 color = text, float size = 15,
               bool heavy = false) {
        draw->AddText(heavy ? bold : regular, size * scale, {x, y}, color, s.data(),
                      s.data() + s.size());
    }
    bool button(float x, float y, float width, const char *name, bool selected = false) {
        float h = 29 * scale;
        bool hover = over(x, y, width, h);
        box(x, y, width, h, selected ? mint : hover ? edge : IM_COL32(34, 50, 66, 255), 6 * scale);
        float sz = 14 * scale;
        float dx = regular->CalcTextSizeA(sz, 1000, 0, name).x;
        label(x + (width - dx) / 2, y + 6 * scale, name, selected ? ink : text, 14);
        return hover && ImGui::IsMouseClicked(ImGuiMouseButton_Left);
    }
    void arenaMap(float x, float y, const VisualState &v) {
        const float k = scale, unit = 3.3f * k;
        auto point = [&](double a, double b) {
            return ImVec2(x + 111 * k + float(a) * unit, y + 139 * k - float(b) * unit);
        };
        const auto &s = v.frame;
        auto &q = s.qpos;
        const int lane = laneAt(q[1]);
        const char *names[] = {"自由区", "上下坡", "横坡", "起伏", "混合", "变摩擦",
                               "凸台",   "凹槽",   "凹坑", "搓板", "碎石"};
        auto title = cn ? std::string_view(names[lane]) : lanes[lane].name;
        box(x, y, 222 * k, 302 * k, IM_COL32(12, 24, 35, 231), 10 * k);
        label(x + 12 * k, y + 11 * k, title, text, 16);
        label(x + 113 * k, y + 12 * k, "60 m   /   +Y", soft, 13);
        box(x + 12 * k, y + 40 * k, 198 * k, 198 * k, card);
        for (int i = 1; i < int(lanes.size()); ++i) {
            auto col = i == lane ? text : i <= 4 ? mint : gold;
            const double b = lanes[i].y;
            if (i == 5) {
                for (int j = 0; j < 3; j++)
                    draw->AddRectFilled(point(-30 + j * 20, 30), point(-10 + j * 20, 24),
                                        j == 0   ? IM_COL32(38, 107, 109, 255)
                                        : j == 1 ? IM_COL32(46, 84, 135, 255)
                                                 : IM_COL32(138, 91, 42, 255));
            } else {
                for (int j = 0; j < 5; ++j) {
                    float h = .5f + .26f * j;
                    draw->AddRectFilled(point(-23.5 + 10 * j, b + h), point(-16.5 + 10 * j, b - h),
                                        (col & 0xffffff) | (ImU32(i == lane ? 185 : 95) << 24), 1.5 * k);
                }
            }
            draw->AddCircleFilled(point(-26, b), 2 * k, col, 10);
        }
        draw->AddCircle(point(-16, 0), 5.4f * unit, edge, 32, 1.6f * k);
        for (int i = 0; i < 48; ++i) {
            auto curve = [&](int j) { return point(3 + .5 * j, 3 * std::sin(.27 * j)); };
            draw->AddLine(curve(i), curve(i + 1), edge, 1.5 * k);
        }
        auto start = lanes[v.road->spawn];
        draw->AddCircle(point(start.x, start.y), 4 * k, blue, 16, 1.5 * k);
        for (size_t i = 1; i < v.trail.size(); ++i)
            draw->AddLine(point(v.trail[i - 1].x(), v.trail[i - 1].y()),
                          point(v.trail[i].x(), v.trail[i].y()), mint, 2 * k);
        auto p = point(q[0], q[1]);
        double yaw = std::atan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] * q[5] + q[6] * q[6]));
        auto arrow = [&](double theta, float r) {
            return ImVec2(p.x + k * r * float(std::cos(theta)), p.y - k * r * float(std::sin(theta)));
        };
        draw->AddCircleFilled(p, 9 * k, ink, 24);
        draw->AddTriangleFilled(arrow(yaw, 9), arrow(yaw + 2.5, 7), arrow(yaw - 2.5, 7), gold);
        label(x + 12 * k, y + 246 * k, fmt("X  %+.1f", q[0]) + fmt("     Y  %+.1f m", q[1]), soft, 14);
        auto station = std::clamp(int((q[0] + 25) / 10) + 1, 1, 5);
        std::string info;
        if (lane == 5)
            info = fmt("MU    %.2f", grip[q[0] < -10 ? 0 : q[0] < 10 ? 1 : 2]);
        else if (lane == 1 || lane == 2)
            info = fmt("LV %.0f", station) + fmt("   %.0f°", station * (lane == 1 ? 4 : 2));
        else if (lane == 3 || lane == 6 || lane == 7 || lane == 8)
            info =
                fmt("LV %.0f", station) + fmt("   %.0f mm", station * (lane == 3 || lane == 8 ? 10 : 5));
        else if (lane > 0)
            info = fmt("LV  %.0f / 5", station);
        else
            info = fmt("HDG  %+.0f°", yaw / deg);
        bool near = std::max(std::abs(q[0]), std::abs(q[1])) > 27.5;
        label(x + 12 * k, y + 271 * k, near ? language("接近边界", "EDGE") : info, near ? coral : mint,
              14);
        label(x + 113 * k, y + 271 * k, v.gamepad ? "LB / RB" : "TAB", text, 14);
    }
    void profile(float x, float y, const Road &r, double position) {
        const float k = scale, w = 236 * k, h = 108 * k;
        box(x, y, w, h, IM_COL32(13, 26, 39, 225), 9 * k);
        bool slope = r.kind == "uphill" || r.kind == "downhill";
        const char *name = r.kind == "uphill"     ? language("上坡", "Uphill")
                           : r.kind == "downhill" ? language("下坡", "Downhill")
                           : r.kind == "wave"     ? language("起伏路", "Wave")
                           : r.kind == "step"     ? language("凸台", "Step")
                           : r.kind == "groove"   ? language("凹槽", "Groove")
                           : r.kind == "route"    ? language("坡道颠簸", "Hilly route")
                           : r.kind == "pit"      ? language("凹坑", "Pit")
                           : r.kind == "rough"    ? language("连续颠簸", "Mixed")
                                                  : language("平地对照", "Flat");
        std::string title = name;
        if (r.sharp)
            title = language("直角", "Box ") + title;
        if (r.side != "both")
            title += r.side == "left" ? language("  左轮", "  L") : language("  右轮", "  R");
        label(x + 13 * k, y + 9 * k, title, text, 17);
        if (r.kind != "flat") {
            std::string dimension = slope ? fmt("%+.1f°", r.kind == "uphill" ? r.grade : -r.grade)
                                          : fmt("%.1f mm", r.amplitude * 1000);
            if (r.kind == "route")
                dimension = fmt("%.1f°", r.grade) + " / " + fmt("%.0f mm", r.amplitude * 1000);
            label(x + (r.kind == "route" ? 105 : 143) * k, y + 8 * k, dimension, mint, 17, true);
        }
        double pad = std::max(.22, .15 * (r.end() - r.start)), a = r.start - pad, b = r.end() + pad;
        double track = r.side == "right" ? -r.track * .5 : r.track * .5;
        double bottom = slope ? std::min(0., r.height(b, track)) : r.kind == "step" ? 0 : -r.amplitude;
        double top = slope                                     ? std::max(0., r.height(b, track))
                     : (r.kind == "pit" || r.kind == "groove") ? 0
                                                               : r.amplitude;
        if (r.kind == "route")
            top += r.height(.5 * (r.start + r.end()), 0);
        auto point = [&](double X) {
            double z = r.height(X, track);
            if (r.mixed())
                z = std::min(z, r.height(X, -track));
            return ImVec2(x + float(14 + 208 * (X - a) / (b - a)) * k,
                          y + float(72 - 30 * (z - bottom) / (top - bottom)) * k);
        };
        auto start = point(a), end = point(b);
        draw->AddLine({start.x, start.y}, {end.x, start.y}, edge, 1.5 * k);
        for (int i = 1; i <= 208; i++) {
            auto next = point(a + (b - a) * i / 208.);
            draw->AddLine(start, next, mint, 2 * k);
            start = next;
        }
        auto axle = point(std::clamp(position, a, b));
        draw->AddCircleFilled(axle, 5 * k, gold, 18);
        label(x + 13 * k, y + 82 * k, fmt("X   %.2f m", position), soft, 14);
        auto where = position < r.start   ? language("接近", "Approach")
                     : position > r.end() ? language("驶离", "Exit")
                                          : language("通过中", "Crossing");
        label(x + 146 * k, y + 82 * k, where, gold, 14);
    }
    void grid(float x, float y, float w, float h, const VisualState &v) {
        auto &s = v.frame;
        float k = scale;
        box(x, y, w, h, card, 10 * k);
        if (v.illustration) {
            label(x + 16 * k, y + 13 * k, language("双轴运动示意", "Gimbal kinematics"), text, 19);
            label(x + 16 * k, y + 51 * k, language("仅演示几何关系", "Illustration only"), gold, 16);
            label(x + 16 * k, y + 95 * k, language("蓝框    俯仰轴    +Y", "Blue   pitch  +Y"), blue,
                  16);
            label(x + 224 * k, y + 95 * k, fmt("%+.1f°", s.angle[0] / deg), text, 18, true);
            label(x + 16 * k, y + 130 * k, language("橙座    横滚轴    +X", "Orange   roll  +X"), gold,
                  16);
            label(x + 224 * k, y + 130 * k, fmt("%+.1f°", s.angle[1] / deg), text, 18, true);
            label(x + 16 * k, y + 184 * k,
                  language("此视图不参与动力学评分", "Excluded from evaluation"), soft, 14);
            return;
        }
        label(x + 15 * k, y + 11 * k, language("托盘俯视", "Ball position"), text, 16);
        double span = v.p.clear;
        if (v.magnify && eigen(s.ball).cwiseAbs().maxCoeff() < span * .11)
            span /= 4;
        label(x + 114 * k, y + 13 * k, fmt("±%.0f mm   [Z]", span * 500), soft, 13);
        label(x + w - 94 * k, y + 13 * k, "XY   /   mm", soft, 13);
        float side = std::min(w * .56f, h - 58 * k), unit = side / float(span);
        ImVec2 c{x + 16 * k + side * .5f, y + 39 * k + side / 2};
        box(c.x - side / 2, c.y - side / 2, side, side, ink, 5 * k);
        auto at = [&](Vec2 a) { return ImVec2(c.x - a[1] * unit, c.y - a[0] * unit); };
        draw->PushClipRect({c.x - side / 2, c.y - side / 2}, {c.x + side / 2, c.y + side / 2}, true);
        for (int i = -4; i <= 4; i++) {
            float q = side * i / 8;
            auto color = i == 0 ? edge : IM_COL32(33, 50, 65, 255);
            draw->AddLine({c.x - side / 2, c.y + q}, {c.x + side / 2, c.y + q}, color);
            draw->AddLine({c.x + q, c.y - side / 2}, {c.x + q, c.y + side / 2}, color);
        }
        draw->AddCircle(c, .03 * unit, IM_COL32(60, 110, 113, 255), 40, 1.5);
        for (size_t i = 1; i < v.history.size(); i++)
            draw->AddLine(at(v.history[i - 1].ball), at(v.history[i].ball), IM_COL32(204, 133, 62, 240),
                          1.6 * k);
        auto a = at(s.ball), b = at(s.measured), e = at(s.estimated);
        draw->AddCircleFilled(a, 4 * k, gold, 24);
        if (s.valid == 3 && s.age >= 0 && s.age <= .05) {
            draw->AddRect({b.x - 6 * k, b.y - 6 * k}, {b.x + 6 * k, b.y + 6 * k}, blue, 2, 0, 1.4 * k);
            draw->AddCircle(e, 9 * k, mint, 24, 1.6 * k);
            // A display-only tangent from time-stamped estimates, also available on old replays.
            for (auto it = v.history.rbegin(); it != v.history.rend(); ++it) {
                double dt = s.t - it->t;
                if (dt < .04)
                    continue;
                if (dt <= .10 && it->valid == 3 && it->age >= 0 && it->age <= .05) {
                    V2 velocity = (eigen(s.estimated) - eigen(it->estimated)) / dt;
                    for (int i = 1; i <= 6; ++i)
                        draw->AddCircleFilled(at(pairOf(eigen(s.estimated) + (.025 * i) * velocity)),
                                              1.5 * k, mint);
                }
                break;
            }
        }
        draw->PopClipRect();
        label(c.x + 4 * k, c.y - side / 2 + 4 * k, "+X", soft, 11);
        label(c.x - side / 2 + 4 * k, c.y + 4 * k, "+Y", soft, 11);
        float left = x + side + 32 * k;
        label(left, y + 40 * k, language("偏心距", "RADIUS"), soft, 13);
        label(left, y + 59 * k, fmt("%.1f mm", eigen(s.ball).norm() * 1000), gold, 25, true);
        label(left, y + 92 * k, fmt("X  %+.1f", s.ball[0] * 1000), text, 16);
        label(left, y + 114 * k, fmt("Y  %+.1f", s.ball[1] * 1000), text, 16);
        if (h > 233 * k && !v.history.empty()) {
            int centered = 0;
            for (auto &f : v.history)
                centered += eigen(f.ball).squaredNorm() <= .0001;
            label(left, y + 138 * k, fmt("10 mm   %.0f%%", 100. * centered / v.history.size()), mint,
                  13);
        }
        float pos = y + h - 78 * k;
        if (pos > y + 133 * k) {
            label(left, pos, language("真实轨迹", "Truth"), gold, 14);
            label(left, pos + 20 * k, language("光幕测量", "Curtain"), blue, 14);
            label(left, pos + 40 * k, language("滤波估计", "Estimate"), mint, 14);
        }
    }
    void plot(float x, float y, float w, float h, const VisualState &v, int which) {
        float k = scale;
        const char *names[] = {language("行驶", "Motion"), language("姿态", "Pose"),
                               language("力矩", "Torque")};
        box(x, y, w, h, card, 10 * k);
        label(x + 15 * k, y + 11 * k, names[which], text, 16);
        const char *tags[][4] = {
            {"v (m/s)", "w (rad/s)"}, {"Body", "Pitch", "Roll", "qP / qR"}, {"L", "R", "Pitch", "Roll"}};
        float step = (w - 95 * k) / (which == 0 ? 2 : 4);
        for (int j = 0; j < (which == 0 ? 2 : 4); ++j) {
            float a = x + (which == 0 ? 115 : 85) * k + j * step;
            draw->AddCircleFilled({a, y + 20 * k}, 3.2 * k, series[j]);
            label(a + 8 * k, y + 12 * k, tags[which][j], soft, 12);
        }
        double t = v.frame.t;
        std::array<double, 700> time;
        std::array<std::array<double, 700>, 5> channels;
        int count = 0;
        for (const auto &s : v.history) {
            if (count == int(time.size()))
                break;
            time[count] = s.t;
            if (which == 0) {
                channels[0][count] = s.speed;
                channels[1][count] = s.yaw;
                channels[2][count] = s.speedCmd;
                channels[3][count] = s.yawCmd;
            } else if (which == 1) {
                channels[0][count] = s.pitch / deg;
                channels[1][count] = s.absolute[0] / deg;
                channels[2][count] = s.absolute[1] / deg;
                channels[3][count] = s.angle[0] / deg;
                channels[4][count] = s.angle[1] / deg;
            } else
                for (int j = 0; j < 4; j++)
                    channels[j][count] = s.torque[j];
            ++count;
        }
        double minimum = -.75;
        double extent = which == 0 ? 1.6 : which == 1 ? 10 : 1.4;
        for (int j = 0; j < (which == 1 ? 5 : 4); j++)
            for (int i = 0; i < count; i++) {
                extent = std::max(extent, std::ceil(std::abs(channels[j][i]) * 1.1));
                minimum = std::min(minimum, std::floor(channels[j][i] * 1.1));
            }
        ImGui::SetCursorScreenPos({x + 9 * k, y + 37 * k});
        ImPlot::PushStyleVar(ImPlotStyleVar_PlotPadding, {3, 9});
        ImPlot::PushStyleColor(ImPlotCol_FrameBg, ImVec4(0, 0, 0, 0));
        ImPlot::PushStyleColor(ImPlotCol_PlotBg, ImGui::ColorConvertU32ToFloat4(ink));
        ImPlot::PushStyleColor(ImPlotCol_PlotBorder, ImGui::ColorConvertU32ToFloat4(edge));
        if (ImPlot::BeginPlot(names[which], {w - 18 * k, h - 46 * k},
                              ImPlotFlags_CanvasOnly | ImPlotFlags_NoInputs)) {
            auto flags =
                ImPlotAxisFlags_NoLabel | ImPlotAxisFlags_NoTickMarks | ImPlotAxisFlags_NoHighlight;
            ImPlot::SetupAxes(nullptr, nullptr, flags | ImPlotAxisFlags_NoTickLabels, flags);
            ImPlot::SetupAxisLimits(ImAxis_X1, std::max(0., t - 6.), std::max(6., t), ImPlotCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, which == 0 ? minimum : -extent, extent,
                                    ImPlotCond_Always);
            ImPlot::SetupAxisFormat(ImAxis_Y1, which == 1 ? "%.0f°" : which == 2 ? "%.1f" : "%.1f");
            for (int j = which == 1 ? 4 : 3; j >= 0; --j) {
                bool faint = which == 0 && j >= 2;
                ImVec4 color = ImGui::ColorConvertU32ToFloat4(series[faint ? j - 2 : std::min(3, j)]);
                if (faint)
                    color.w = .28;
                if (which == 1 && j == 4)
                    color.w = .65;
                ImPlot::SetNextLineStyle(color, (faint ? 1.2f : 1.8f) * k);
                const char *key[] = {"##1", "##2", "##3", "##4", "##5"};
                ImPlot::PlotLine(key[j], time.data(), channels[j].data(), count);
            }
            ImPlot::EndPlot();
        }
        ImPlot::PopStyleVar();
        ImPlot::PopStyleColor(3);
    }
};
} // namespace
void Dashboard::init(GLFWwindow *window) {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    auto &io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.LogFilename = nullptr;
    auto font = [](const char *custom, const char *backup) {
        auto *fonts = ImGui::GetIO().Fonts;
        for (auto file : {fs::path(custom), fs::path(TB_FONTS) / backup}) {
            if (std::ifstream(file).good())
                if (auto *loaded = fonts->AddFontFromFileTTF(file.c_str(), 18))
                    return loaded;
        }
        return fonts->AddFontDefault();
    };
    regular = font("/usr/share/fonts/truetype/lato/Lato-Regular.ttf", "Roboto-Medium.ttf");
    auto file = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc";
    require(regular, "no default font");
    auto mergeChinese = [&] {
        if (!std::ifstream(file).good())
            return false;
        ImFontConfig cfg;
        cfg.MergeMode = true;
        cfg.OversampleH = 1;
        cfg.FontNo = 2;
        return io.Fonts->AddFontFromFileTTF(file, 18, &cfg, io.Fonts->GetGlyphRangesChineseFull()) !=
               nullptr;
    };
    cn = mergeChinese();
    bold = font("/usr/share/fonts/truetype/lato/Lato-Heavy.ttf", "Roboto-Medium.ttf");
    if (!bold || (cn && !mergeChinese()))
        bold = regular;
    auto &style = ImGui::GetStyle();
    style.WindowPadding = {0, 0};
    style.WindowBorderSize = 0;
    style.Colors[ImGuiCol_Text] = ImGui::ColorConvertU32ToFloat4(soft);
    require(ImGui_ImplGlfw_InitForOpenGL(window, true), "GLFW backend init");
    require(ImGui_ImplOpenGL3_Init("#version 330 core"), "OpenGL backend init");
}
void Dashboard::shutdown() {
    if (!ImGui::GetCurrentContext())
        return;
    if (ImGui::GetIO().BackendRendererUserData)
        ImGui_ImplOpenGL3_Shutdown();
    if (ImGui::GetIO().BackendPlatformUserData)
        ImGui_ImplGlfw_Shutdown();
    if (ImPlot::GetCurrentContext())
        ImPlot::DestroyContext();
    ImGui::DestroyContext();
}
void Dashboard::draw(VisualState &v, Layout l, Session *link) {
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    auto &flags = ImGui::GetIO().ConfigFlags;
    if (v.bench)
        flags |= ImGuiConfigFlags_NoMouse;
    else
        flags &= ~ImGuiConfigFlags_NoMouse;
    ImGui::NewFrame();
    auto &io = ImGui::GetIO();
    float k = l.scale;
    float w = l.width, h = l.height, right = l.viewWidth;
    ImGui::SetNextWindowPos({0, 0});
    ImGui::SetNextWindowSize({w, h});
    ImGui::Begin("TrayBot", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
    Canvas c{ImGui::GetWindowDrawList(), k};
    auto &s = v.frame;
    c.box(0, 0, w, l.top, ink);
    c.box(right, l.top, w - right, h - l.top, ink);
    c.box(0, h - l.bottom, right, l.bottom, ink);
    float x = 22 * k, cy = l.top * .5f;
    // Two rails and a ball form the panel mark.
    c.box(x, cy - 10 * k, 28 * k, 4 * k, mint, 2 * k);
    c.box(x + 4 * k, cy - 2 * k, 20 * k, 4 * k, mint, 2 * k);
    c.draw->AddCircleFilled({x + 14 * k, cy + 10 * k}, 4 * k, gold, 20);
    c.label(62 * k, cy - 14 * k, "TRAYBOT", text, 23, true);
    c.label(190 * k, cy - 10 * k, "TB-01   /   REV C", soft, 15);
    c.label(335 * k, cy - 10 * k, v.badge, mint, 16);
    c.label(right - 191 * k, cy - 10 * k, fmt("H   %.0f mm", v.p.H * 1000), text, 16, true);
    if (!v.algorithm.empty())
        c.label(535 * k, cy - 10 * k, v.algorithm, soft, 16);
    c.label(right + 15 * k, cy - 10 * k,
            v.playback ? language("记录回放", "Replay") : language("实时遥测", "Telemetry"), text, 17);
    c.label(w - 235 * k, cy - 9 * k,
            v.exportFps ? language("离线导出", "Export") : fmt("%.2fx RTF", v.rtf), soft, 15);
    c.label(w - 110 * k, cy - 9 * k, fmt("%.0f FPS", v.exportFps ? v.exportFps : v.fps), mint, 15);
    float sw = w - right - 24 * k, sy = l.top, sh = h - sy - 12 * k, gap = 10 * k,
          box = std::min(265 * k, sh * .33f);
    c.grid(right + 12 * k, sy, sw, box, v);
    float ph = (sh - box - 3 * gap) / 3;
    for (int i = 0; i < 3; i++)
        c.plot(right + 12 * k, sy + box + gap + i * (ph + gap), sw, ph, v, i);
    // Camera controls and mode indicator.
    const char *labels[] = {language("跟随", "Track"),  language("侧视", "Side"),
                            language("正视", "Front"),  language("俯视", "Top"),
                            language("云台", "Gimbal"), language("轮地", "Wheel")};
    float ty = l.top + 15 * k;
    for (int i = 0; i < 6; i++)
        if (c.button((18 + i * 68) * k, ty, 63 * k, labels[i], v.camera == i + 1))
            v.resetCamera(i + 1);
    if (c.button(right - 245 * k, ty, 72 * k, language("隐藏盘", "Hide"), v.hidden))
        v.hidden = !v.hidden;
    if (c.button(right - 168 * k, ty, 72 * k, language("光幕", "IR"), v.beams))
        v.beams = !v.beams;
    if (c.button(right - 91 * k, ty, 72 * k, language("轴向", "Axes"), v.axes))
        v.axes = !v.axes;
    float lower = h - l.bottom;
    c.box(17 * k, lower - 77 * k, right - 34 * k, 63 * k, IM_COL32(12, 24, 35, 229), 10 * k);
    float stride = (right - 50 * k) / 5;
    std::string labels2[] = {language("车速", "Forward"), language("转向角速度", "Yaw rate"),
                             language("车身俯仰", "Body pitch"),
                             language("盘面俯仰 / 横滚", "Deck P / R"), language("观测年龄", "IR age")};
    std::string numbers[] = {
        fmt("%.2f m/s", s.speed), fmt("%.2f rad/s", s.yaw), fmt("%+.2f°", s.pitch / deg),
        fmt("%+.1f°", s.absolute[0] / deg) + " / " + fmt("%+.1f°", s.absolute[1] / deg),
        s.age < 0 ? "--" : fmt("%.0f ms", s.age * 1000)};
    for (int i = 0; i < 5; i++) {
        c.label(33 * k + stride * i, lower - 71 * k, labels2[i], soft, 13);
        c.label(33 * k + stride * i, lower - 51 * k, numbers[i], i == 0 ? mint : text, 19, true);
    }
    if (v.road && v.road->arena() && !v.illustration) {
        // Display telemetry never feeds back into the control loop.
        double reserve = std::numeric_limits<double>::infinity();
        for (int i = 0; i < 4; ++i)
            reserve = std::min(reserve, s.capacity[i] - std::abs(s.torque[i]));
        double accel = 0;
        for (auto it = v.history.rbegin(); it != v.history.rend(); ++it) {
            double dt = s.t - it->t;
            if (dt < .10)
                continue;
            accel = (s.speed - it->speed) / dt;
            break;
        }
        float bottom = lower - 117 * k;
        c.box(17 * k, bottom, 441 * k, 33 * k, IM_COL32(12, 24, 35, 226), 7 * k);
        c.label(31 * k, bottom + 8 * k, fmt("CMD   %+.1f", s.speedCmd) + fmt("  /  %+.1f", s.yawCmd),
                text, 14);
        c.label(183 * k, bottom + 8 * k, fmt("a    %+.2f m/s²", accel), blue, 14);
        c.label(313 * k, bottom + 8 * k, fmt("MIN   %.2f Nm", reserve), reserve < .3 ? coral : mint, 14);
    }
    if ((unsigned(s.flags) & Snapshot::guarded) && !v.illustration) {
        c.box(right - 186 * k, ty + 40 * k, 167 * k, 32 * k, ink, 7 * k);
        c.label(right - 174 * k, ty + 47 * k, language("颠簸或球偏移限速", "Speed protection"), gold,
                15);
    }
    if (v.driving && !v.connected)
        c.label(20 * k, ty + 40 * k, language("输入断开，缓停", "Input lost / braking"), gold, 18);
    if (v.road && v.road->arena() && !v.illustration)
        c.arenaMap(18 * k, ty + (v.outcome.empty() && (!v.driving || v.connected) ? 43 : 90) * k, v);
    else if (v.road && !v.illustration)
        c.profile(18 * k, ty + (v.outcome.empty() && (!v.driving || v.connected) ? 43 : 90) * k, *v.road,
                  s.qpos[0]);
    if (!v.outcome.empty()) {
        c.box(18 * k, ty + 41 * k, 212 * k, 39 * k, ink, 7 * k);
        c.label(30 * k, ty + 49 * k,
                v.outcome == "rim"        ? language("碰框失败", "Rim contact")
                : v.outcome == "tilt"     ? language("倾角越界", "Tilt limit")
                : v.outcome == "fallen"   ? language("倒地", "Fallen")
                : v.outcome == "reset"    ? language("手动重置", "Reset")
                : v.outcome == "takeover" ? language("人工接管", "Takeover")
                : v.outcome == "lost"     ? language("落球", "Ball lost")
                : v.outcome == "numeric"  ? language("数值异常", "Invalid")
                : v.outcome == "off_map"  ? language("驶出场地", "Off map")
                                          : language("未通过", "Failed"),
                coral, 17);
        c.label(144 * k, ty + 50 * k, fmt("%.3f s", v.duration), text, 15);
    }
    float row = lower + 15 * k;
    auto toggle = [&](Action a) {
        if (link)
            link->send(a);
        else if (a == Action::Pause)
            v.paused = !v.paused;
        else {
            v.paused = true;
            v.seek = s.t + seconds(v.p.rate.dt);
        }
    };
    if (c.button(18 * k, row, 67 * k, v.paused ? language("继续", "Play") : language("暂停", "Pause"),
                 v.paused))
        toggle(Action::Pause);
    if (c.button(90 * k, row, 63 * k, language("单步", "Step")))
        toggle(Action::Step);
    float left = 171 * k, end = right - 242 * k;
    c.box(left, row + 12 * k, end - left, 5 * k, edge, 3 * k);
    const float f = v.duration > 0 ? std::clamp(float(s.t / v.duration), 0.f, 1.f) : 0.f;
    c.box(left, row + 12 * k, (end - left) * f, 5 * k, mint, 3 * k);
    if (!link && c.over(left, row, end - left, 25 * k) && ImGui::IsMouseDown(0)) {
        v.paused = true;
        v.seek = v.duration * std::clamp((io.MousePos.x - left) / (end - left), 0.f, 1.f);
    }
    c.label(end + 15 * k, row + 4 * k, fmt("%.2f", s.t) + fmt(" / %.1f s", v.duration), text, 16);
    if (c.button(right - 95 * k, row, 75 * k, v.factor > 0 ? fmt("%.2gx", v.factor).c_str() : "MAX")) {
        double val = v.factor == .1    ? .25
                     : v.factor == .25 ? 1
                     : v.factor == 1   ? 5
                     : v.factor == 5   ? 10
                     : v.factor == 10  ? 0
                                       : .1;
        if (link)
            link->send(Action::Rate, {}, val);
        else
            v.factor = val;
    }
    const char *hint =
        v.gamepad
            ? language("左杆 驾驶    ·    右杆 视角    ·    LT / RT 远近    ·    R3 跟随    ·    Y 切换",
                       "LS  Drive    RS  Orbit    LT / RT  Zoom    R3  Follow    Y  Camera")
            : language("空格 暂停    ·    R 重置    ·    1–6 视角    ·    B 光幕    ·    F12 截图",
                       "Space  Pause    R  Reset    1-6  Camera    B  Beams    F12  Capture");
    if (v.road && v.road->arena() && v.driving)
        hint = v.gamepad ? language("左杆 驾驶   右杆 视角   LB / RB 换区   A 重开   Y 镜头",
                                    "LS Drive    RS Orbit    LB / RB Lane    A Restart    Y Camera")
                         : language("WASD 驾驶   Tab 下一起点   Shift + Tab 上一起点   R 重开",
                                    "WASD Drive    Tab Next    Shift + Tab Previous    R Restart");
    if (v.ros2)
        hint = language("ROS 2 终端    i / , 前后    j / l 转向    k 停车    Tab 换区",
                        "ROS 2 terminal    i / , Drive    j / l Steer    k Stop    Tab Lane");
    c.label(19 * k, row + 41 * k, hint, soft, 13);
    if (c.button(right - 95 * k, row + 36 * k, 75 * k, language("按键", "Keys"), v.guide))
        v.guide = !v.guide;
    if (v.guide) {
        c.box(18 * k, ty + 45 * k, 380 * k, 265 * k, IM_COL32(11, 23, 33, 242), 10 * k);
        const char *help[] = {
            v.ros2      ? language("终端 i / , 前后   j / l 转向", "Terminal i / , Drive    j / l Turn")
            : v.gamepad ? language("左杆 驾驶    右杆 旋转和俯仰", "LS   Drive     RS   Orbit and tilt")
                        : language("W / S   前进和后退    A / D   向左和向右",
                                   "W / S   Forward / reverse    A / D   Steer"),
            v.ros2 ? language("k 停车    u / o 前进转弯", "k Stop    u / o Forward turn")
            : v.gamepad
                ? language("LT 拉远    RT 拉近    R3 跟随    Y 切换视角",
                           "LT / RT   Out / in     R3   Follow     Y   Next")
                : language("方向键   驾驶     自动模式下接管单独记分", "Arrow keys   Drive / take over"),
            language("空格   暂停     .   单步     + / -   播放倍率",
                     "Space   Pause     .   Step     + / -   Speed"),
            language("R   重置     [ / ]   改变高度后重置",
                     "R   Reset     [ / ]   Change height and reset"),
            language("H   隐藏盘面     B   光幕     X   轴向",
                     "H   Hide deck     B   Beams     X   Axes"),
            language("1–6 视角   Z 小球放大   F12 截图", "1-6 Camera    Z Ball zoom    F12 Capture"),
            v.gamepad ? language("A 重置    场地内 LB / RB 换区", "A Restart    LB / RB Arena lane")
                      : language("场地内 Tab / Shift+Tab 换区", "Tab / Shift+Tab   Arena lane"),
            language("鼠标拖动旋转   滚轮缩放   Esc 退出",
                     "Drag   Orbit     Scroll   Zoom     Esc   Exit"),
            language("电机余量    左 / 右 / 俯仰 / 横滚    (Nm)",
                     "Reserves   L / R / pitch / roll   (Nm)")};
        for (int i = 0; i < int(std::size(help)); i++)
            c.label(32 * k, ty + (56 + i * 24) * k, help[i], i == 8 ? soft : text, 14);
        for (int i = 0; i < 4; i++)
            c.label((32 + 72 * i) * k, ty + 274 * k, fmt("%.2f", s.capacity[i] - std::abs(s.torque[i])),
                    series[i], 17, true);
    }
    auto onScene = [&](ImVec2 pos) {
        return pos.x >= 0 && pos.x < right && pos.y > ty + 38 * k && pos.y < lower - 80 * k &&
               !(v.guide && pos.x < 398 * k && pos.y < ty + 310 * k);
    };
    if (!v.bench && onScene(io.MousePos)) {
        const bool drag = ImGui::IsMouseDragging(0) && onScene(io.MouseClickedPos[0]);
        if (drag || io.MouseWheel)
            v.adjustCamera(drag ? -.35 * io.MouseDelta.x : 0, drag ? -.35 * io.MouseDelta.y : 0,
                           -.1 * io.MouseWheel);
    }
    ImGui::End();
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}
} // namespace traybot
