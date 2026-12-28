#include "tb/ui.hpp"
#include "tb/pad.hpp"
#include "tb/twist.hpp"
#include <GLFW/glfw3.h>
#include <cctype>
#include <cerrno>
#include <climits>
#include <fcntl.h>
#include <future>
#include <iomanip>
#include <iostream>
#include <link.h>
#include <mutex>
#include <png.h>
#include <set>
#include <sys/stat.h>
#include <unistd.h>
namespace traybot {
namespace {
bool pressed(GLFWwindow *w, int k) {
    return glfwGetKey(w, k) == GLFW_PRESS;
}
// A short tap may start and finish in a single poll. ImGui chains this
// callback, while continuous steering still follows the current key state.
struct Presses {
    std::array<unsigned, GLFW_KEY_LAST + 1> pending{};
    static void key(GLFWwindow *w, int code, int, int action, int) {
        if (action == GLFW_PRESS && code >= 0 && code <= GLFW_KEY_LAST)
            ++static_cast<Presses *>(glfwGetWindowUserPointer(w))->pending[code];
    }
};
struct View {
    GLFWwindow *window = nullptr;
    ModelPtr m;
    DataPtr d;
    mjvScene scene{};
    mjrContext context{};
    Dashboard panel;
    Presses presses;
    std::unique_ptr<Gpu> renderer;
    int width, height;
    bool ready = false;
    Json gpu;
    std::future<void> capture;
    bool manualCapture{};
    unsigned captureNumber{};
    Moments sceneTime, panelTime, presentTime;
    fs::path frameDir;
    View(std::string xml, const Options &o)
        : m(loadModel(xml)), d(mj_makeData(m.get()), mj_deleteData), width(o.width), height(o.height) {
        glfwSetErrorCallback(
            [](int code, const char *error) { std::cerr << "GLFW " << code << " " << error << "\n"; });
        require(glfwInit(), "cannot open display. Use --headless for tests.");
        try {
            // Native MuJoCo also uses fixed-function OpenGL.
            glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
            glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
            glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);
            glfwWindowHint(GLFW_SAMPLES, 4);
            if (!o.frames.empty())
                glfwWindowHint(GLFW_VISIBLE, 0);
            window =
                glfwCreateWindow(width, height, "TrayBot   |   TB-01   /   REV C", nullptr, nullptr);
            require(window, "OpenGL window unavailable");
            glfwSetWindowUserPointer(window, &presses);
            glfwSetKeyCallback(window, Presses::key);
            glfwSetWindowSizeLimits(window, 1060, 680, GLFW_DONT_CARE, GLFW_DONT_CARE);
            glfwMakeContextCurrent(window);
            glfwSwapInterval(0);
            mjv_defaultScene(&scene);
            mjr_defaultContext(&context);
            graphics(o.native);
            mjv_makeScene(m.get(), &scene, 1800);
            if (!o.native)
                renderer = std::make_unique<Gpu>(m.get());
            else
                mjr_makeContext(m.get(), &context, mjFONTSCALE_150);
            ready = true;
            panel.init(window);
        } catch (...) {
            destroy();
            throw;
        }
    }
    void destroy() {
        renderer.reset();
        if (ready)
            panel.shutdown();
        if (window) {
            mjr_freeContext(&context);
            mjv_freeScene(&scene);
            glfwDestroyWindow(window);
        }
        glfwTerminate();
    }
    ~View() { destroy(); }
    void graphics(bool native) {
        auto str = [](GLenum key) {
            auto text = glGetString(key);
            require(text != nullptr, "cannot query OpenGL driver");
            return std::string(reinterpret_cast<const char *>(text));
        };
        gpu = {{"pipeline", native ? "native" : "instanced"},
               {"renderer", str(GL_RENDERER)},
               {"version", str(GL_VERSION)},
               {"vendor", str(GL_VENDOR)}};
        auto name = str(GL_RENDERER);
        std::transform(name.begin(), name.end(), name.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        for (auto software : {"llvmpipe", "softpipe", "swrast", "software rasterizer",
                              "basic render driver", "swiftshader", "lavapipe"})
            require(name.find(software) == std::string::npos,
                    "software OpenGL detected: " + str(GL_RENDERER) +
                        ". Check GPU driver or use --headless.");
        std::set<std::string> libs;
        dl_iterate_phdr(
            [](dl_phdr_info *entry, size_t, void *list) {
                fs::path file(entry->dlpi_name);
                if (file.filename().string().starts_with("libgallium"))
                    static_cast<std::set<std::string> *>(list)->insert(
                        fs::weakly_canonical(file).string());
                return 0;
            },
            &libs);
        gpu["gallium"] = libs;
        if (auto root = std::getenv("TB_MESA_ACTIVE"); root && *root) {
            const auto *selected = std::getenv("TB_GALLIUM");
            require(selected && *selected, "missing private Mesa selection");
            auto file = fs::path(selected);
            require(libs.size() == 1 && libs.contains(file.string()) &&
                        str(GL_RENDERER).find("D3D12") != std::string::npos,
                    "private Mesa was not selected");
            gpu["gallium_sha256"] = digest(file);
            auto receipt = fs::path(root).parent_path() / "build-result.json";
            if (fs::exists(receipt))
                require(readJson(receipt).at("libraries_sha256").at(file.filename().string()) ==
                            gpu["gallium_sha256"],
                        "Mesa receipt mismatch");
        }
        std::cout << gpu << "\n";
    }
    void finishCapture() {
        if (!capture.valid())
            return;
        try {
            capture.get();
        } catch (const std::exception &error) {
            if (!manualCapture)
                throw;
            std::cerr << "F12: " << error.what() << '\n';
        }
    }
    void savePng(const fs::path &f, bool background = false) {
        std::vector<unsigned char> pixels(size_t(width) * height * 3);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
        auto encode = [file = f, w = width, h = height, data = std::move(pixels), background] {
            png_image img{};
            img.version = PNG_IMAGE_VERSION;
            img.width = w;
            img.height = h;
            img.format = PNG_FORMAT_RGB;
            if (background)
                img.flags |= PNG_IMAGE_FLAG_FAST;
            bool ok = png_image_write_to_file(&img, file.c_str(), 0, data.data(), -w * 3, nullptr);
            const std::string message = img.message;
            png_image_free(&img);
            if (!ok)
                throw std::runtime_error("PNG write failed for " + file.string() + ": " + message);
        };
        if (background)
            capture = std::async(std::launch::async, std::move(encode));
        else
            encode();
    }
    bool render(VisualState &v, Session *live, const fs::path &dir, int sequence = -1) {
        glfwGetFramebufferSize(window, &width, &height);
        int logicalWidth, logicalHeight;
        glfwGetWindowSize(window, &logicalWidth, &logicalHeight);
        if (width <= 0 || height <= 0 || logicalWidth <= 0 || logicalHeight <= 0)
            return false;
        auto layout = [](int w, int h) {
            float k = std::min(w / 1440.f, h / 900.f);
            return Layout{w, h, w - int(412 * k), int(59 * k), int(96 * k), k};
        };
        auto l = layout(width, height);
        glViewport(0, 0, width, height);
        glClearColor(.055, .09, .14, 1);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        auto t0 = Clock::now();
        renderScene(v, m.get(), d.get(), scene, context, renderer.get(), l);
        auto t1 = Clock::now();
        panel.draw(v, layout(logicalWidth, logicalHeight), live);
        auto t2 = Clock::now();
        // Only the context owner reads pixels. Keep one encoder in flight.
        if (capture.valid() && capture.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
            finishCapture();
        if (v.snapshot != Screenshot::None && !capture.valid()) {
            manualCapture = v.snapshot == Screenshot::Manual;
            v.snapshot = Screenshot::None;
            // Simulation time can pause or repeat after a seek.
            auto name = "view-" + std::to_string(int(v.frame.t * 1000));
            if (captureNumber)
                name += "-" + std::to_string(captureNumber);
            ++captureNumber;
            try {
                savePng(dir / (name + ".png"), true);
            } catch (const std::exception &error) {
                if (!manualCapture)
                    throw;
                std::cerr << "F12: " << error.what() << '\n';
            }
        }
        if (sequence >= 0) {
            std::ostringstream name;
            name << std::setfill('0') << std::setw(6) << sequence << ".png";
            savePng(frameDir / name.str());
        }
        glfwSwapBuffers(window);
        sceneTime.add(micros(t0, t1));
        panelTime.add(micros(t1, t2));
        presentTime.add(micros(t2, Clock::now()));
        return true;
    }
};
std::string algorithmLabel(const std::string &controller, const std::string &mode) {
    if (mode != "closed_loop")
        return mode;
    if (controller == "sac-drive")
        return "RL2R3  /   SAC";
    if (controller == "ppo41-quiet")
        return "V4.1   /   PPO Quiet";
    if (controller == "ppo41")
        return "V4.1   /   PPO";
    if (controller == "dagger41-quiet")
        return "V4.1   /   DAgger Quiet";
    if (controller == "dagger41")
        return "V4.1   /   DAgger";
    if (controller == "dagger")
        return "V4   /   DAgger";
    return controller == "mpc22-fast" ? "V2.2   /   FAST"
           : controller == "mpc22-448" ? "V2.2   /   448"
           : controller == "mpc21" ? "V2.1   /   MPC"
           : controller == "mpc" ? "V2   /   MPC"
                                 : "V1   /   LQR";
}
struct Inputs {
    twist::Packet packet{};
    std::int64_t since = twist::now();
    void clearRemote(Session *live) {
        since = twist::now();
        live->send(Action::Input, {});
    }
    bool remote(bool paused) {
        // Drain pending heartbeats. Timestamps refer to the original Twist, not the heartbeat.
        for (;;) {
            twist::Packet next{};
            auto n = read(STDIN_FILENO, &next, sizeof(next));
            if (n < 0 && errno == EINTR)
                continue;
            if (n < 0 && errno == EAGAIN)
                break;
            if (n != sizeof(next)) {
                packet = {};
                break;
            }
            packet = next;
        }
        const auto now = twist::now();
        if (paused)
            since = now;
        return packet.active(now, since);
    }
    int laneStep{};
    bool armed{};
    bool restart = false, takeover = false, quit = false;
    Clock::time_point lastCamera = Clock::now();
    bool edge(GLFWwindow *w, int key) {
        auto &n = static_cast<Presses *>(glfwGetWindowUserPointer(w))->pending[key];
        if (!n)
            return false;
        --n;
        return true;
    }
    void update(GLFWwindow *w, VisualState &v, Session *live, Pad *pad) {
        glfwPollEvents();
        if (edge(w, GLFW_KEY_ESCAPE))
            glfwSetWindowShouldClose(w, 1);
        if (glfwWindowShouldClose(w)) {
            quit = true;
            if (live)
                live->stop = true;
            return;
        }
        // Keep the first transition until the physics thread has stopped.
        if (v.bench || restart || takeover)
            return;
        if (edge(w, GLFW_KEY_SPACE)) {
            if (v.ros2)
                clearRemote(live);
            if (live)
                live->send(Action::Pause);
            else
                v.paused = !v.paused;
        }
        if (edge(w, GLFW_KEY_PERIOD)) {
            if (v.ros2)
                clearRemote(live);
            if (live)
                live->send(Action::Step);
            else {
                v.paused = true;
                v.seek = v.frame.t + seconds(v.p.rate.dt);
            }
        }
        for (int i = 1; i <= 6; i++)
            if (edge(w, GLFW_KEY_0 + i))
                v.resetCamera(i);
        if (edge(w, GLFW_KEY_H))
            v.hidden = !v.hidden;
        if (edge(w, GLFW_KEY_B))
            v.beams = !v.beams;
        if (edge(w, GLFW_KEY_Z))
            v.magnify = !v.magnify;
        if (edge(w, GLFW_KEY_X))
            v.axes = !v.axes;
        if (edge(w, GLFW_KEY_F1))
            v.guide = !v.guide;
        if (v.snapshot == Screenshot::None && edge(w, GLFW_KEY_F12))
            v.snapshot = Screenshot::Manual;
        int direction = int(edge(w, GLFW_KEY_EQUAL) || edge(w, GLFW_KEY_KP_ADD)) -
                        int(edge(w, GLFW_KEY_MINUS) || edge(w, GLFW_KEY_KP_SUBTRACT));
        if (direction) {
            constexpr double rates[] = {.1, .25, 1, 5, 10, 0};
            int i = int(std::find(std::begin(rates), std::end(rates), v.factor) - std::begin(rates));
            double rate = rates[std::clamp(i + direction, 0, 5)];
            if (live)
                live->send(Action::Rate, {}, rate);
            else
                v.factor = rate;
        }
        int height = int(edge(w, GLFW_KEY_RIGHT_BRACKET)) - int(edge(w, GLFW_KEY_LEFT_BRACKET));
        if (!live || (height > 0 && v.p.H >= 1.030) || (height < 0 && v.p.H <= .630))
            height = 0;
        if (edge(w, GLFW_KEY_R) || height) {
            if (live) {
                v.changeMm = height * 50;
                live->send(Action::Reset);
                restart = true;
                return;
            } else
                v.seek = 0;
        }
        if (!live)
            return;
        Device input{};
        const bool arena = v.road && v.road->arena();
        if (arena && edge(w, GLFW_KEY_TAB))
            laneStep = pressed(w, GLFW_KEY_LEFT_SHIFT) || pressed(w, GLFW_KEY_RIGHT_SHIFT) ? -1 : 1;
        bool resetButton = false;
        if (v.ros2) {
            input.connected = remote(live->paused);
        } else if (v.gamepad) {
            auto sample = pad->sample();
            if (!glfwGetWindowAttrib(w, GLFW_FOCUSED))
                sample = {};
            const auto now = Clock::now();
            v.updateCamera(sample, std::chrono::duration<double>(now - lastCamera).count());
            lastCamera = now;
            input = sample.drive;
            if (armed) {
                resetButton = sample.reset;
                if (arena && sample.next != sample.previous)
                    laneStep = sample.next ? 1 : -1;
            }
            // A fresh episode must see a release before accepting a held button.
            armed = input.connected && !(sample.next || sample.previous || sample.reset);
        } else if (glfwGetWindowAttrib(w, GLFW_FOCUSED)) {
            input = {double(pressed(w, GLFW_KEY_W) || pressed(w, GLFW_KEY_UP)) -
                         double(pressed(w, GLFW_KEY_S) || pressed(w, GLFW_KEY_DOWN)),
                     double(pressed(w, GLFW_KEY_A) || pressed(w, GLFW_KEY_LEFT)) -
                         double(pressed(w, GLFW_KEY_D) || pressed(w, GLFW_KEY_RIGHT)),
                     true};
        }
        if (laneStep || resetButton) {
            live->send(Action::Reset);
            restart = true;
            return;
        }
        v.connected = input.connected;
        if (v.ros2) {
            MotionCommand cmd{};
            if (input.connected)
                cmd = {clip(packet.forward, v.p.vNom), clip(packet.yaw, v.p.yawNom)};
            live->send(Action::Input, cmd);
        } else if (v.driving)
            live->send(Action::Input, mapDevice(input, v.p));
        else if (!takeover && (input.forward || input.left)) {
            takeover = true;
            live->send(Action::Takeover);
        }
    }
};
struct Monitor {
    Clock::time_point start = Clock::now(), last = start, segment = start;
    std::chrono::system_clock::time_point real = std::chrono::system_clock::now();
    long rssMin = LONG_MAX, rssMax = 0;
    double maxSkew = 0, maxGap = 0;
    double lastSim = 0, lastWall = 0;
    int recorded = 0;
    std::ostringstream csv;
    int frames = 0, minFps = INT_MAX;
    std::deque<std::pair<Clock::time_point, double>> completions;
    std::vector<double> gaps;
    Monitor() { csv << "steady_s,realtime_s,simulation_s,rss_kib,frames\n"; }
    void mark(VisualState &v) {
        auto now = Clock::now();
        double elapsed = micros(start, now) * 1e-6;
        if (frames > 0) {
            gaps.push_back(micros(last, now) * 1e-3);
            maxGap = std::max(maxGap, gaps.back() * .001);
        }
        last = now;
        if (v.frame.t < lastSim)
            completions.clear();
        if (completions.empty())
            segment = now;
        lastSim = v.frame.t;
        completions.emplace_back(now, v.frame.t);
        if (now - segment >= std::chrono::seconds(1)) {
            while (!completions.empty() && now - completions.front().first >= std::chrono::seconds(1))
                completions.pop_front();
            // Window ending just before the newly completed swap.
            minFps = std::min(minFps, int(completions.size()) - 1);
        }
        double actual = std::chrono::duration<double>(std::chrono::system_clock::now() - real).count();
        maxSkew = std::max(maxSkew, std::abs(actual - elapsed));
        lastWall = actual;
        ++frames;
        if (frames == 1 || frames % 30 == 0)
            sample();
        auto [past, sim] = completions.front();
        double interval = micros(past, now) * 1e-6;
        if (interval > .25) {
            v.fps = (completions.size() - 1) / interval;
            v.rtf = (v.frame.t - sim) / interval;
        }
    }
    void sample() {
        double elapsed = micros(start, last) * 1e-6;
        std::ifstream f("/proc/self/statm");
        long total{}, rss{};
        if (!(f >> total >> rss))
            return;
        rss *= sysconf(_SC_PAGESIZE) / 1024;
        if (elapsed > 2)
            rssMin = std::min(rssMin, rss);
        rssMax = std::max(rssMax, rss);
        csv << std::setprecision(12) << elapsed << ',' << lastWall << ',' << lastSim << ',' << rss << ','
            << frames << '\n';
        recorded = frames;
    }
    Json finish(const fs::path &dir, const View &window, const VisualState &v) {
        if (recorded != frames)
            sample();
        save(dir / "display.csv", csv.str());
        auto gpu = window.gpu;
        if (v.gamepad) {
            const auto &usage = v.cameraUsage;
            gpu["gamepad_camera"] = {
                {"orbit_frames", usage.orbitFrames}, {"tilt_frames", usage.tiltFrames},
                {"lt_frames", usage.ltFrames},       {"rt_frames", usage.rtFrames},
                {"r3_presses", usage.homes},         {"y_presses", usage.cycles}};
        }
        gpu["fps"] = frames ? frames / std::max(1e-9, micros(start, last) * 1e-6) : 0.;
        gpu.update({{"scene_us", window.sceneTime.mean()},
                    {"panel_us", window.panelTime.mean()},
                    {"present_us", window.presentTime.mean()},
                    {"frames", frames},
                    {"max_frame_gap_s", maxGap},
                    {"max_clock_skew_s", maxSkew},
                    {"peak_rss_kib", rssMax},
                    {"warm_min_rss_kib", rssMin == LONG_MAX ? 0 : rssMin}});
        std::sort(gaps.begin(), gaps.end());
        gpu["p99_ms"] = gaps.empty() ? 0 : gaps[size_t(.99 * gaps.size())];
        gpu["min_rolling_fps"] = minFps == INT_MAX ? Json(nullptr) : Json(minFps);
        save(dir / "graphics.json", gpu.dump(2));
        return gpu;
    }
};
void cadence(Clock::time_point &due, int hz) {
    due += std::chrono::microseconds(1000000 / hz);
    if (Clock::now() > due)
        due = Clock::now();
    else
        std::this_thread::sleep_until(due);
}
void illustrate(VisualState &v, View &w, double t) {
    Snapshot sample;
    sample.t = t;
    auto m = w.m.get();
    std::copy_n(m->qpos0, m->nq, sample.qpos.begin());
    double a = 12 * deg * std::sin(std::numbers::pi * t),
           b = 10 * deg * std::sin(2 * std::numbers::pi * t);
    sample.angle = sample.absolute = {t < 4 || t >= 8 ? a : 0, t >= 4 ? b : 0};
    sample.qpos[m->jnt_qposadr[index(m, mjOBJ_JOINT, "pitch")]] = sample.angle[0];
    sample.qpos[m->jnt_qposadr[index(m, mjOBJ_JOINT, "roll")]] = sample.angle[1];
    sample.qpos[m->jnt_qposadr[index(m, mjOBJ_JOINT, "sphere")] + 2] = -10;
    sample.age = -1;
    v.badge = t < 4   ? "KINEMATICS   /   PITCH"
              : t < 8 ? "KINEMATICS   /   ROLL"
                      : "KINEMATICS   /   BOTH";
    v.append(sample);
}
} // namespace
Json desktop(const Design &original, const Options &opts, bool bench) {
    Design d = original;
    bool drive = opts.command == "drive";
    int episode = 0;
    std::unique_ptr<View> window;
    for (;;) {
        auto &p = d.p;
        auto sc = standard(d, opts);
        if (drive) {
            sc.stage = Stage::Drive;
            sc.speed = 0;
            sc.yaw = 0;
        }
        if (drive)
            sc.duration = std::llround((opts.duration > 0 ? opts.duration : 600.) * 1e6);
        fs::path dir = episode ? opts.out / ("reset-" + std::to_string(episode)) : opts.out;
        fs::create_directories(dir);
        if (!window)
            window = std::make_unique<View>(makeModel(d, Fixture::Free), opts);
        View &w = *window;
        w.sceneTime = w.panelTime = w.presentTime = {};
        w.presses = {};
        Pad pad(drive && opts.input == "gamepad");
        Session live(p);
        VisualState v(p);
        if (d.config.contains("road"))
            v.road = Road::load(d.config.at("road"));
        v.badge =
            drive ? (p.sportDrive ? "DRIVE   /   SPORT" : "DRIVE   /   MANUAL") : "LIVE   /   AUTO";
        v.duration = seconds(sc.duration);
        v.factor = opts.speed;
        v.driving = drive;
        v.bench = bench;
        v.gamepad = drive && opts.input == "gamepad";
        v.ros2 = drive && opts.input == "ros2";
        if (v.ros2) {
            struct stat st{};
            int flags = fcntl(STDIN_FILENO, F_GETFL);
            require(flags >= 0 && fstat(STDIN_FILENO, &st) == 0 && S_ISFIFO(st.st_mode) &&
                        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) == 0,
                    "use tools/ros2-drive.sh");
        }
        v.resetCamera(opts.camera);
        v.algorithm = algorithmLabel(opts.controller, modeName(sc.mode));
        std::copy_n(w.m->qpos0, w.m->nq, v.frame.qpos.begin());
        w.render(v, &live, dir);
        Inputs input;
        Monitor monitor;
        Json score;
        std::exception_ptr failure;
        live.factor = opts.speed;
        live.origin = Clock::now();
        std::jthread physics([&](std::stop_token) {
            try {
                score = runCase(d, sc, dir, opts, true, &live);
            } catch (...) {
                failure = std::current_exception();
            }
            live.finished = true;
        });
        bool captured = false;
        try {
            auto due = Clock::now();
            while (true) {
                bool last = live.completed.load() || live.finished.load();
                input.update(w.window, v, &live, &pad);
                v.paused = live.paused.load();
                v.factor = live.factor.load();
                Snapshot s;
                size_t read = 0;
                while (live.frames.pop(s)) {
                    ++read;
                    v.append(s);
                }
                if (read > 1)
                    live.skipped += read - 1;
                if (!captured && opts.capture && (v.frame.t >= std::min(7.5, v.duration * .5) || last)) {
                    v.snapshot = Screenshot::Required;
                    captured = true;
                }
                if (w.render(v, &live, dir))
                    monitor.mark(v);
                if (last)
                    break;
                cadence(due, d.config.at("rates_hz").at("display").get<int>());
            }
        } catch (...) {
            live.stop = true;
            throw;
        }
        physics.join();
        if (failure)
            std::rethrow_exception(failure);
        w.finishCapture();
        score["graphics"] = monitor.finish(dir, w, v);
        score["fps"] = score.at("graphics").at("fps");
        score["frame_drops"] = live.drops.load();
        score["coalesced_snapshots"] = live.skipped;
        save(dir / "metrics.json", score.dump(2));
        // In an open-ended experimental test drive keep the failed frame visible.
        // Metrics and the replay above already contain the original failure.
        if (drive && (isStudent(opts.controller) || isSacDrive(opts.controller) || isMpc22(opts.controller)) &&
            !bench && !opts.duration &&
            score.at("end") != "time" && score.at("end") != "numeric") {
            v.badge = "END   /   A or R";
            auto due = Clock::now();
            while (!input.quit && !input.restart && !input.takeover) {
                input.update(w.window, v, &live, &pad);
                w.render(v, &live, dir);
                cadence(due, d.config.at("rates_hz").at("display").get<int>());
            }
        }
        if (bench || input.quit || (!input.restart && !input.takeover))
            return score;
        if (input.takeover)
            drive = true;
        if (input.restart) {
            auto c = d.config;
            if (input.laneStep && v.road && v.road->arena()) {
                int count = int(lanes.size());
                int next = (v.road->spawn + count + input.laneStep) % count;
                c["road"]["spawn"] = lanes[next].name;
            }
            if (v.changeMm)
                c["tray_height_mm"] =
                    std::clamp(c.at("tray_height_mm").get<double>() + v.changeMm, 630., 1030.);
            if (input.laneStep || v.changeMm)
                window.reset();
            d = assemble(c, d.envelopes);
        }
        ++episode;
    }
}
Json viewReplay(const Design &d, const Options &opts, const Json &meta) {
    std::ifstream f(opts.run / "model.xml");
    View w(std::string(std::istreambuf_iterator<char>(f), {}), opts);
    VisualState v(d.p);
    if (d.config.contains("road"))
        v.road = Road::load(d.config.at("road"));
    Player player(opts.run);
    v.playback = true;
    v.illustration = opts.showAxes;
    v.badge = "REPLAY   /   " + meta.at("trial").at("stage").get<std::string>();
    v.exportFps = opts.frames.empty() ? 0 : opts.fps;
    if (!v.illustration) {
        v.algorithm = algorithmLabel(meta.at("trial").value("controller", std::string()),
                                     meta.at("trial").at("mode"));
        auto score = readJson(opts.run / "metrics.json");
        if (!score.at("pass").get<bool>())
            v.outcome = score.at("end").get<std::string>();
    }
    v.duration = v.illustration ? 12 : player.read(player.size() - 1).t;
    v.factor = opts.speed;
    v.resetCamera(v.illustration ? 5 : opts.camera);
    if (v.illustration) {
        require(w.m->nq == 18, "kinematics needs free model");
        v.hidden = true;
        v.axes = true;
    }
    bool frames = !opts.frames.empty(), captured = false;
    const double start = opts.from.value_or(0), end = opts.until.value_or(v.duration);
    require(v.duration > 0 && start < end && end <= v.duration + 1e-9, "frame range outside replay");
    std::ostringstream timeline;
    if (frames) {
        w.frameDir = freshDirectory(opts.frames);
        timeline << "frame,requested_s,recorded_s\n" << std::setprecision(13);
    }
    double t = start;
    int seq = 0;
    Inputs input;
    auto due = Clock::now(), last = due;
    Monitor monitor;
    size_t previous = 0;
    while (!glfwWindowShouldClose(w.window)) {
        if (!frames)
            input.update(w.window, v, nullptr, nullptr);
        if (v.seek >= 0) {
            t = std::min(v.seek, v.duration);
            v.seek = -1;
        }
        if (v.illustration)
            illustrate(v, w, t);
        else {
            size_t current =
                std::min(player.size(), std::max<size_t>(1, std::llround(t / seconds(d.p.rate.dt)))) - 1;
            const size_t stride = 10000 / d.p.rate.dt;
            if (current + 1 < previous || current > previous + 600 * stride) {
                v.history.clear();
                v.trail.clear();
                previous = current > 600 * stride ? current - 600 * stride : 0;
                for (; previous < current; previous += stride) {
                    auto sample = player.read(previous);
                    v.append(sample);
                    const auto &q = sample.qpos;
                    V3 ground{q[0], q[1], (v.road ? v.road->height(q[0], q[1]) : 0.) + .002};
                    if (v.trail.empty() || (v.trail.back() - ground).norm() > .025)
                        v.trail.push_back(ground);
                    if (v.trail.size() > 200)
                        v.trail.pop_front();
                }
                previous = current;
            }
            for (size_t i = previous; i <= current; i++)
                v.append(player.read(i));
            previous = current + 1;
        }
        if (!captured && opts.capture && t >= v.duration * .47) {
            v.snapshot = Screenshot::Required;
            captured = true;
        }
        if (w.render(v, nullptr, opts.out, frames ? seq : -1))
            monitor.mark(v);
        else
            require(!frames, "empty framebuffer during export");
        if (frames)
            timeline << seq << ',' << t << ',' << v.frame.t << '\n';
        ++seq;
        if (frames) {
            if (t >= end)
                break;
            t = start + double(seq) / opts.fps;
            if (t >= end - 1e-9)
                break;
            // Include the recorded terminal state in the last frame interval.
            if (end >= v.duration - 1e-9 && start + double(seq + 1) / opts.fps >= v.duration - 1e-9)
                t = v.duration;
        } else {
            if (t >= v.duration && !v.paused)
                break;
            cadence(due, 60);
            auto now = Clock::now();
            if (!v.paused)
                t += v.factor == 0 ? .1 : micros(last, now) * 1e-6 * v.factor;
            last = now;
        }
    }
    if (frames)
        save(opts.out / "frame_times.csv", timeline.str());
    w.finishCapture();
    return monitor.finish(opts.out, w, v);
}
} // namespace traybot
