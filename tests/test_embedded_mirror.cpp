#include "hakoniwa/robot_runtime/embedded/runtime_parts.hpp"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace {

namespace fs = std::filesystem;
namespace rr = hakoniwa::robot_runtime::runtime;
namespace embedded = hakoniwa::robot_runtime::embedded;
using Json = nlohmann::json;

void check(bool success, const char* message)
{
    if (!success) {
        throw std::runtime_error(std::string(message) + " " + hako_robot_runtime_last_error());
    }
}

void reject(const fs::path& manifest, const char* error)
{
    HakoRobotRuntime* raw = nullptr;
    const auto result = hako_robot_runtime_create(manifest.c_str(), &raw);
    check(result == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT && !raw
        && std::string_view(hako_robot_runtime_last_error()) == error, "mirror rejection");
}

#if defined(HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE) && HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE
class Mover final : public rr::IController {
public:
    std::string_view id() const noexcept override { return "mover"; }
    std::string_view source_id() const noexcept override { return {}; }
    bool accepts(const rr::IControllerInput&) const noexcept override { return false; }
    void reset(const rr::RobotState&) override {}
    rr::ControllerOutput update(std::shared_ptr<const rr::IControllerInput>,
        const rr::RobotState&, const rr::RuntimeStepContext& context) override
    {
        rr::ControllerOutput output{"mover", {"mover", rr::ComponentState::Ready, {}}, {}};
        auto& motion = output.operations.body_motions.emplace_back();
        motion.body = "target";
        motion.position = {1, 2, 3};
        motion.created_at_usec = context.simulation_time_usec;
        return output;
    }
};

void move(const fs::path& manifest)
{
    embedded::RuntimeParts parts;
    parts.controllers.push_back(std::make_shared<Mover>());
    HakoRobotRuntime* raw = nullptr;
    check(embedded::create(manifest.c_str(), std::move(parts), &raw) == 0, "mirror create");
    const std::unique_ptr<HakoRobotRuntime, decltype(&hako_robot_runtime_destroy)>
        handle(raw, hako_robot_runtime_destroy);
    const HakoRobotRuntimeIo* port = nullptr;
    check(hako_robot_runtime_find_io(raw, HAKO_ROBOT_RUNTIME_IO_BODY_STATE, "body/base", &port) == 0,
        "body port");
    check(hako_robot_runtime_step(raw, 1) == 0, "mirror step");
    HakoRobotRuntimeBodyStateV1 body{};
    check(hako_robot_runtime_read(raw, port, HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1,
        &body, sizeof(body)) == 0, "body read");
    check(body.position_m[0] == 1 && body.position_m[1] == 2 && body.position_m[2] == 3,
        "controller moved mirror");
}
#endif

} // namespace

int main(int argc, char** argv)
{
    if (argc != 3) {
        return 1;
    }
    try {
        const fs::path fixture = argv[1];
        const fs::path work = argv[2];
        fs::create_directories(work);
        for (const auto* name : {"passive.xml", "runtime.json", "body.json"}) {
            fs::copy_file(fixture / name, work / name, fs::copy_options::overwrite_existing);
        }
        auto manifest = Json::parse(std::ifstream(fixture / "manifest-passive.json"));
        manifest["components"].push_back({{"id", "mirror"}, {"kind", "controller"},
            {"type", "mirror_body"}, {"config", "mirror.json"}});
        const auto path = work / "manifest.json";
        std::ofstream(path) << manifest;
        auto mirror = Json::parse(R"({
            "spec": {"mirror_id": "target"},
            "mjcf_binding": {"freejoint": "base_free",
                "contact_bodies": [{"body_id": "base", "mjcf_freejoint": "base_free"}]}
        })");
        std::ofstream(work / "mirror.json") << mirror;
#if defined(HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE) && HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE
        move(path);
        mirror["input"] = {{"pose", {{"pdu_name", "pos"}, {"message_type", "geometry_msgs/Twist"}}}};
        std::ofstream(work / "mirror.json") << mirror;
        reject(path, "component mirror: embedded Runtime has no PDU input");
#else
        reject(path, "unsupported embedded Runtime component: mirror (controller/mirror_body)");
#endif
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
