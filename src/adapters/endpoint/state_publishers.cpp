#include "hakoniwa/robot_runtime/adapters/endpoint/state_publishers.hpp"

#include "hakoniwa/pdu/endpoint.hpp"
#include "hakoniwa/robot_runtime/adapters/endpoint/joint_state_pdu_writer.hpp"
#include "hakoniwa/robot_runtime/adapters/endpoint/multi_dof_joint_state_pdu_writer.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <set>
#include <stdexcept>
#include <string_view>
#include <unordered_set>
#include <utility>

namespace hakoniwa::robot_runtime::adapters::hakoniwa {
namespace {

namespace pdu = ::hakoniwa::pdu;
namespace fs = std::filesystem;
using Json = nlohmann::ordered_json;

struct Sender {
    pdu::Endpoint endpoint{"states", HAKO_PDU_ENDPOINT_DIRECTION_OUT};
    std::string path;

    ~Sender()
    {
        endpoint.stop();
        endpoint.close();
    }
};

Json parse_config(std::istream& file)
{
    std::vector<std::unordered_set<std::string>> keys;
    return Json::parse(file, [&](int, Json::parse_event_t event, Json& value) {
        if (event == Json::parse_event_t::object_start) {
            keys.emplace_back();
        } else if (event == Json::parse_event_t::object_end) {
            keys.pop_back();
        } else if (event == Json::parse_event_t::key) {
            const auto& key = value.get_ref<const std::string&>();
            if (!keys.back().insert(key).second) {
                throw std::invalid_argument("duplicate key " + key);
            }
        }
        return true;
    });
}

void check_keys(const Json& object, std::initializer_list<std::string_view> keys)
{
    if (!object.is_object()) {
        throw std::invalid_argument("expected an object");
    }
    for (const auto& [key, value] : object.items()) {
        if (std::ranges::find(keys, key) == keys.end()) {
            throw std::invalid_argument("unknown key " + key);
        }
    }
}

template<class Binding>
std::vector<Binding> bindings(const Json& mapping)
{
    if (!mapping.is_object()) {
        throw std::invalid_argument("expected a name to state ID mapping");
    }
    std::vector<Binding> result;
    for (const auto& [name, id] : mapping.items()) {
        result.push_back({name, id.get<std::string>()});
    }
    return result;
}

template<class Writer>
std::shared_ptr<Writer> make_writer(const std::shared_ptr<Sender>& sender, const std::string& robot,
    const std::string& name, const char* type)
{
    const auto definition = sender->endpoint.get_pdu_definition();
    pdu::PduDef channel;
    if (!definition || !definition->resolve(robot, name, channel) || channel.type != type || !channel.pdu_size) {
        throw std::invalid_argument(sender->path + ": invalid " + type + " channel " + robot + "/" + name);
    }
    // Each writer borrows the endpoint until its destructor finishes.
    return {new Writer(sender->endpoint, robot, name), [sender](Writer* writer) {
        delete writer;
    }};
}

std::vector<std::shared_ptr<runtime::IStatePublisher>> configure(
    const fs::path& path, const Json& config)
{
    check_keys(config, {"endpoint", "update_rate_hz", "joint_states", "body_poses"});
    const auto rate = config.at("update_rate_hz").get<double>();
    auto sender = std::make_shared<Sender>();
    const auto endpoint = config.at("endpoint").get<std::string>();
    if (endpoint.empty() || endpoint.find('\0') != std::string::npos) {
        throw std::invalid_argument("invalid endpoint path");
    }
    sender->path = (path.parent_path() / endpoint).lexically_normal().string();
    if (sender->endpoint.open(sender->path) != HAKO_PDU_ERR_OK) {
        throw std::invalid_argument(sender->path + ": cannot open state endpoint");
    }
    std::vector<std::shared_ptr<runtime::IStatePublisher>> publishers;
    std::set<std::pair<std::string, std::string>> channels;
    for (const auto& [key, outputs] : config.items()) {
        if (key != "joint_states" && key != "body_poses") {
            continue;
        }
        if (!outputs.is_array()) {
            throw std::invalid_argument(key + " must be an array");
        }
        for (const auto& output : outputs) {
            const auto robot = output.at("robot").get<std::string>();
            const auto name = output.at("pdu").get<std::string>();
            const auto id = robot + "/" + name;
            if (!channels.emplace(robot, name).second) {
                throw std::invalid_argument("duplicate channel " + id);
            }
            if (key == "joint_states") {
                check_keys(output, {"robot", "pdu", "joints"});
                publishers.push_back(std::make_shared<runtime::JointStatePublisher>(
                    id, bindings<runtime::JointStateOutputBinding>(output.at("joints")), rate,
                    make_writer<JointStatePduWriter>(sender, robot, name, "sensor_msgs/JointState")));
            } else {
                check_keys(output, {"robot", "pdu", "frame_id", "bodies"});
                publishers.push_back(std::make_shared<runtime::MultiDofJointStatePublisher>(
                    id, output.at("frame_id").get<std::string>(),
                    bindings<runtime::MultiDofOutputBinding>(output.at("bodies")), rate,
                    make_writer<MultiDofJointStatePduWriter>(
                        sender, robot, name, "sensor_msgs/MultiDOFJointState")));
            }
        }
    }
    if (publishers.empty()) {
        throw std::invalid_argument("expected at least one state output");
    }
    if (sender->endpoint.start() != HAKO_PDU_ERR_OK) {
        throw std::invalid_argument(sender->path + ": cannot start state endpoint");
    }
    return publishers;
}

} // namespace

std::vector<std::shared_ptr<runtime::IStatePublisher>>
load_state_publishers(const std::string& config_path)
{
    try {
        std::ifstream file(config_path);
        if (!file) {
            throw std::invalid_argument("cannot open state publisher configuration");
        }
        return configure(config_path, parse_config(file));
    } catch (const std::exception& error) {
        throw std::invalid_argument(config_path + ": " + error.what());
    }
}

} // namespace hakoniwa::robot_runtime::adapters::hakoniwa
