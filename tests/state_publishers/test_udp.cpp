#include "hakoniwa/robot_runtime/adapters/endpoint/state_publishers.hpp"

#include "hakoniwa/pdu/type_endpoint.hpp"
#include "sensor_msgs/pdu_cpptype_conv_JointState.hpp"
#include "sensor_msgs/pdu_cpptype_conv_MultiDOFJointState.hpp"

#include <cassert>
#include <chrono>
#include <stdexcept>
#include <thread>

namespace rr = hakoniwa::robot_runtime;
namespace msgs = hako::pdu::msgs::sensor_msgs;

template<class Message, class Converter>
Message receive(hakoniwa::pdu::Endpoint& receiver, const std::string& name)
{
    hakoniwa::pdu::TypedEndpoint<Message, Converter> channel(receiver, {"arm", name});
    Message message {};
    for (int attempt = 0; attempt < 100; ++attempt) {
        if (channel.recv(message) == HAKO_PDU_ERR_OK) {
            return message;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    throw std::runtime_error("Timed out receiving " + name);
}

int main(int argc, char** argv)
{
    assert(argc == 2);
    const std::string dir = argv[1];
    hakoniwa::pdu::Endpoint receiver("receiver", HAKO_PDU_ENDPOINT_DIRECTION_IN);
    assert(receiver.open(dir + "/udp_receiver.json") == HAKO_PDU_ERR_OK);
    assert(receiver.start() == HAKO_PDU_ERR_OK);
    const auto publishers = rr::adapters::hakoniwa::load_state_publishers(dir + "/udp_states.json");

    rr::runtime::RobotState state;
    state.sample_time_usec = 20000;
    state.actuators = {{"motor_a", 1, 2, 3}, {"motor_b", 4, 5, 6}};
    state.bodies = {{"tip", {1, 2, 3}, {0, 0, 1, 0}, {4, 5, 6}, {7, 8, 9}}};
    rr::runtime::RuntimeStepContext context;
    context.simulation_time_usec = state.sample_time_usec;
    for (const auto& publisher : publishers) {
        assert(publisher->publish(state, context).state == rr::runtime::ComponentState::Ready);
    }
    const auto joints = receive<HakoCpp_JointState, msgs::JointState>(receiver, "joints");
    assert(joints.header.stamp.sec == 0);
    assert(joints.header.stamp.nanosec == 20000000);
    assert((joints.name == std::vector<std::string>{"wrist", "base"}));
    assert((joints.position == std::vector<double>{4, 1}));
    assert((joints.velocity == std::vector<double>{5, 2}));
    assert((joints.effort == std::vector<double>{6, 3}));
    const auto pose = receive<HakoCpp_MultiDOFJointState, msgs::MultiDOFJointState>(receiver, "pose");
    assert(pose.header.stamp.sec == 0);
    assert(pose.header.stamp.nanosec == 20000000);
    assert(pose.header.frame_id == "world");
    assert(pose.joint_names == std::vector<std::string>{"tool"});
    assert(pose.transforms.at(0).translation.z == 3);
    assert(pose.transforms.at(0).rotation.z == 1);
    assert(pose.twist.at(0).linear.x == 4);
    assert(pose.twist.at(0).angular.y == 8);
    assert(receiver.stop() == HAKO_PDU_ERR_OK);
    assert(receiver.close() == HAKO_PDU_ERR_OK);
}
