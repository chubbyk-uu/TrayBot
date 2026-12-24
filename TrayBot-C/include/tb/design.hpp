#pragma once
#include "tb/core.hpp"
#include <filesystem>
#include <map>
#include <nlohmann/json.hpp>
#include <string>
namespace traybot {
namespace fs = std::filesystem;
using Json = nlohmann::json;
void require(bool ok, const std::string &why);
Json readJson(const fs::path &);
void save(const fs::path &, const std::string &);
struct Box {
    char group;
    double mass;
    V3 pos, size; // SI, center relative to O, full lengths
};
struct Group {
    double mass{};
    V3 center = V3::Zero(), I = V3::Zero();
};
struct Design {
    Json config, envelopes;
    std::map<std::string, Box> boxes;
    std::map<char, Group> groups;
    Params p;
    double width{}, muWheel{}, muBall{}, mast{}, cg{}, ballI{};
    std::string mode;
    Json summary() const;
    Json sweep() const;
    Params controllerParams() const;
    Group group(char c) const { return groups.at(c); }
};
void selectHardware(Json &config, const Json &catalog, const std::string &name);
Design assemble(Json config, const Json &boxes, bool computeLqr = true);
enum class Fixture { Free, Locked, Base, Slope, FixedBall };
} // namespace traybot
