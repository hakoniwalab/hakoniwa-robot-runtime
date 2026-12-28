#include "hakoniwa/robot_runtime/adapters/endpoint/state_publishers.hpp"

#include <nlohmann/json.hpp>

#include <cassert>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace rr = hakoniwa::robot_runtime;
using rr::adapters::hakoniwa::load_state_publishers;
using Json = nlohmann::ordered_json;

namespace {

void check_publishers(const std::string& path)
{
    const auto publishers = load_state_publishers(path);
    assert(publishers.size() == 3);
    assert(publishers[0]->id() == "arm/pose");
    assert(publishers[1]->id() == "arm/joints");
    assert(publishers[2]->id() == "arm/base");

    rr::runtime::RobotState state;
    rr::runtime::RuntimeStepContext context;
    for (const auto& publisher : publishers) {
        // A missing state only matters on a publishing step.
        for (const auto time : {0, 19999, 20000, 20001, 39999, 40000}) {
            state.sample_time_usec = time;
            context.simulation_time_usec = time;
            const auto status = publisher->publish(state, context);
            if (time == 20000 || time == 40000) {
                assert(status.state == rr::runtime::ComponentState::Error);
                assert(status.detail.find("missing") != std::string::npos);
                state.actuators = {{"motor_a"}, {"motor_b"}};
                state.bodies.resize(1);
                state.bodies[0].body_id = "tip";
                assert(publisher->publish(state, context).state == rr::runtime::ComponentState::Ready);
                state.actuators.clear();
                state.bodies.clear();
            } else {
                assert(status.state == rr::runtime::ComponentState::Ready);
            }
        }
    }
}

void expect_error(const std::string& path, const std::string& reason)
{
    try {
        static_cast<void>(load_state_publishers(path));
        assert(false);
    } catch (const std::invalid_argument& error) {
        const std::string message = error.what();
        assert(message.starts_with(path + ": "));
        assert(message.find(reason) != std::string::npos);
    }
}

void check_errors(const std::string& example, const std::string& path)
{
    expect_error(path + ".absent", "cannot open");
    const auto reject = [&](const std::string& input, const std::string& reason) {
        std::ofstream(path) << input;
        expect_error(path, reason);
    };
    reject("{", "parse error");
    reject(R"({"endpoint":"one","endpoint":"two"})", "duplicate key endpoint");
    reject(R"({"joint_states":[{"joints":{"base":"a","base":"b"}}]})", "duplicate key base");

    auto good = Json::parse(std::ifstream(example));
    good["endpoint"] = (std::filesystem::path(example).parent_path() / "sender.json").string();
    const auto invalid = [&](const std::string& pointer, const Json& value, const std::string& reason) {
        auto config = good;
        config[Json::json_pointer(pointer)] = value;
        reject(config.dump(), reason);
    };
    invalid("/extra", true, "unknown key extra");
    invalid("/body_poses/0/extra", true, "unknown key extra");
    invalid("/update_rate_hz", "50", "type");
    invalid("/endpoint", 1, "type");
    invalid("/joint_states", false, "must be an array");
    invalid("/joint_states/0/joints", Json::array(), "mapping");
    invalid("/joint_states/0/joints/base", 1, "type");
    invalid("/body_poses/0/frame_id", false, "type");
    invalid("/joint_states/1/pdu", "joints", "duplicate channel arm/joints");
    invalid("/joint_states/0/pdu", "pose", "duplicate channel arm/pose");
    invalid("/joint_states/0/joints/base", "motor_b", "unique");
    invalid("/body_poses/0/bodies/other", "tip", "unique");
    invalid("/endpoint", "missing.json", "cannot open state endpoint");
    invalid("/joint_states/0/pdu", "missing", "invalid sensor_msgs/JointState channel");
    invalid("/body_poses/0/pdu", "joints", "invalid sensor_msgs/MultiDOFJointState channel");
    invalid("/joint_states/0/pdu", false, "type");
    invalid("/body_poses/0/robot", 1, "type");
    invalid("/update_rate_hz", 0, "period");
    invalid("/joint_states/0/joints", Json::object(), "bindings");
    invalid("/body_poses/0/frame_id", "", "requires");
    invalid("/endpoint", "", "invalid endpoint path");
    auto config = good;
    config["body_poses"][0].erase("frame_id");
    reject(config.dump(), "frame_id");
    config.erase("body_poses");
    std::ofstream(path) << config;
    assert(load_state_publishers(path).size() == 2);
    config.erase("joint_states");
    reject(config.dump(), "at least one");
    config.erase("update_rate_hz");
    reject(config.dump(), "update_rate_hz");
}

} // namespace

int main(int argc, char** argv)
{
    assert(argc == 3);
    check_publishers(argv[1]);
    check_errors(argv[1], argv[2]);
}
