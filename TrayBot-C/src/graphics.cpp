#include "tb/run.hpp"
#include <cstdlib>
#include <iostream>
#include <sys/utsname.h>
#include <unistd.h>
namespace traybot {
// WSL only. Load a matching private GLX/EGL stack before opening any GL context.
// System libraries and the caller's environment remain untouched.
static const char *setting(const char *name) {
    auto value = std::getenv(name);
    return value && *value ? value : nullptr;
}
void prepareGraphics(char **argv) {
    struct utsname machine{};
    uname(&machine);
    std::string release(machine.release);
    if (release.find("microsoft") == std::string::npos && release.find("Microsoft") == std::string::npos)
        return;
    if (setting("TB_MESA_ACTIVE"))
        return;
    const char *mode = setting("TRAYBOT_MESA");
    if (mode && std::string_view(mode) == "system")
        return;
    const char *home = setting("HOME"), *prefix = setting("TRAYBOT_MESA_PREFIX");
    if (!prefix && !home)
        return;
    auto root =
        fs::weakly_canonical(prefix ? fs::path(prefix) : fs::path(home) / "opt/agv-mesa-25.2.8/install");
    if (!fs::exists(root) && !prefix && !mode) {
        std::cerr << "Private WSL Mesa unavailable, using system GL. Check graphics.json.\n";
        return;
    }
    require(root.string().find_first_of(" :\t\n") == std::string::npos, "invalid Mesa prefix");
    auto lib = root / "lib", vendor = root / "share/glvnd/egl_vendor.d/50_mesa.json";
    std::string preload;
    fs::path gallium;
    for (const auto &entry : fs::directory_iterator(lib)) {
        auto name = entry.path().filename().string();
        if (name.starts_with("libgallium-") && name.ends_with(".so") && entry.is_regular_file()) {
            require(gallium.empty(), "ambiguous Mesa libgallium version");
            gallium = entry.path();
        }
    }
    require(!gallium.empty(), "missing Mesa libgallium");
    preload = gallium.string();
    for (auto name : {"libgbm.so.1", "libGLX_mesa.so.0", "libEGL_mesa.so.0"}) {
        auto path = lib / name;
        require(fs::exists(path), "missing Mesa component " + path.string());
        if (!preload.empty())
            preload += ":";
        preload += path.string();
    }
    require(fs::exists(vendor) && fs::exists(lib / "gbm") && fs::exists(lib / "dri/d3d12_dri.so"),
            "incomplete Mesa drivers");
    auto prepend = [](const char *name, std::string value) {
        if (auto current = std::getenv(name); current && *current)
            value += ":" + std::string(current);
        require(setenv(name, value.c_str(), 1) == 0, "cannot set GL environment");
    };
    prepend("LD_PRELOAD", preload);
    prepend("LD_LIBRARY_PATH", lib.string());
    auto assign = [](const char *key, const char *value, int replace) {
        require(setenv(key, value, replace) == 0, "cannot set GL environment");
    };
    assign("LIBGL_DRIVERS_PATH", (lib / "dri").c_str(), 1);
    assign("GBM_BACKENDS_PATH", (lib / "gbm").c_str(), 1);
    assign("__EGL_VENDOR_LIBRARY_FILENAMES", vendor.c_str(), 1);
    assign("__GLX_VENDOR_LIBRARY_NAME", "mesa", 1);
    assign("GALLIUM_DRIVER", "d3d12", 1);
    assign("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA", 0);
    assign("TB_MESA_ACTIVE", root.c_str(), 1);
    assign("TB_GALLIUM", gallium.c_str(), 1);
    execv("/proc/self/exe", argv);
    throw std::runtime_error("unable to load private GL stack");
}
} // namespace traybot
