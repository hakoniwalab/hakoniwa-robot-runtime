#pragma once

#include "embedded/io.hpp"
#include "runtime/actuator_runtime.hpp"
#include "hakoniwa/robot_runtime/runtime/state/stateful_part.hpp"

#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

namespace hakoniwa::robot_runtime::adapters::mujoco {
class MujocoActuatorPlant;
}

namespace hakoniwa::robot_runtime::embedded {
struct RuntimeParts;
}

namespace hakoniwa::robot_runtime::embedded::detail {

/** Retains the scalar targets produced by the direct and external adapters. */
class DirectController final : public runtime::IController {
public:
    explicit DirectController(const runtime::RuntimeDefinition& definition);
    void set(size_t index, double value);
    void settings(const HakoRobotRuntimeSettings& out) const;
    void state(const HakoRobotRuntimeStateIo& io);

    std::string_view id() const noexcept override { return "embedded-actuators"; }
    std::string_view source_id() const noexcept override { return {}; }
    bool accepts(const runtime::IControllerInput&) const noexcept override { return false; }
    runtime::ControllerOutput update(
        std::shared_ptr<const runtime::IControllerInput>, const runtime::RobotState&,
        const runtime::RuntimeStepContext& context) override;
    void reset(const runtime::RobotState&) override;

private:
    struct Binding {
        std::string id;
        runtime::ActuatorCommandType type;
        std::optional<double> value;
    };
    std::vector<Binding> bindings_;
};

class SnapshotPublisher final : public runtime::IStatePublisher {
public:
    std::string_view id() const noexcept override { return "embedded-state"; }
    runtime::ComponentStatus publish(
        const runtime::RobotState& state, const runtime::RuntimeStepContext&) noexcept override;
    void reset() noexcept override { state_ = {}; }
    void initialize(runtime::RobotState state) { state_ = std::move(state); }
    const runtime::RobotState& state() const noexcept { return state_; }
    void state(const HakoRobotRuntimeStateIo& io);
    runtime::RobotState& restored_state() noexcept { return state_; }

private:
    runtime::RobotState state_;
};

extern thread_local char last_error[1024];
int32_t fail(int32_t code, std::string_view message) noexcept;

template<class Function>
int32_t call(Function&& function) noexcept
{
    last_error[0] = '\0';
    try {
        const auto status = function();
        if (status == HAKO_ROBOT_RUNTIME_OK) {
            last_error[0] = '\0';
        }
        return status;
    } catch (const std::invalid_argument& error) {
        return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, error.what());
    } catch (const std::exception& error) {
        return fail(HAKO_ROBOT_RUNTIME_ERROR, error.what());
    } catch (...) {
        return fail(HAKO_ROBOT_RUNTIME_ERROR, "unexpected Robot Runtime error");
    }
}

template<class T>
T& checked_pointer(T* pointer, const char* message)
{
    if (pointer == nullptr) {
        throw std::invalid_argument(message);
    }
    return *pointer;
}

inline std::string_view checked_name(const char* name)
{
    if (name == nullptr || name[0] == '\0') {
        throw std::invalid_argument("a non-empty name is required");
    }
    return name;
}

struct ScalarTarget {
    size_t index;
    double value;
};

} // namespace hakoniwa::robot_runtime::embedded::detail

struct HakoRobotRuntime {
    std::shared_ptr<hakoniwa::robot_runtime::embedded::detail::DirectController> controller;
    std::shared_ptr<hakoniwa::robot_runtime::embedded::detail::SnapshotPublisher> snapshot;
    std::unique_ptr<hakoniwa::robot_runtime::runtime::ActuatorRuntime> instance;
    std::vector<std::unique_ptr<HakoRobotRuntimeIo>> io_catalog;
    std::unordered_set<const HakoRobotRuntimeIo*> io_handles;
    std::unordered_set<const HakoRobotRuntimeTypedIo*> typed_handles;
    mutable std::vector<const HakoRobotRuntimeIo*> active_callbacks;
    std::vector<hakoniwa::robot_runtime::embedded::detail::ScalarTarget> staged_targets;
    uint64_t physics_step_usec {};
    bool faulted {false};
    enum class Restore { Idle, AwaitingLoaded, Failed };
    Restore restore {Restore::Idle};
    bool in_state {false};
    bool stepping {false};
    bool started {false};
    bool destroying {false};

    ~HakoRobotRuntime();
};

namespace hakoniwa::robot_runtime::embedded::detail {

template<class T>
T& checked_runtime(T* handle)
{
    auto& runtime = checked_pointer(handle, "runtime handle is required");
    if (runtime.destroying) {
        throw std::invalid_argument("Runtime is being destroyed");
    }
    if (runtime.faulted) {
        throw std::runtime_error("runtime execution failed; reset or destroy the handle");
    }
    return runtime;
}

void require_mutation_allowed(const HakoRobotRuntime& runtime);
std::unique_ptr<HakoRobotRuntime> compose(const runtime::RuntimeDefinition& definition,
    RuntimeParts parts, std::shared_ptr<adapters::mujoco::MujocoActuatorPlant> plant);
HakoRobotRuntime& checked_mutable_runtime(HakoRobotRuntime* runtime);
const HakoRobotRuntimeIo& checked_io(
    const HakoRobotRuntime& runtime, const HakoRobotRuntimeIo* io);
const HakoRobotRuntimeIo* add_io(
    HakoRobotRuntime& runtime, std::unique_ptr<HakoRobotRuntimeIo> io);
bool needs_adapter_steps(const HakoRobotRuntime& runtime);
void apply_input_adapters(HakoRobotRuntime& runtime);
void sample_output_adapters(HakoRobotRuntime& runtime);
int32_t reset_io_adapters(HakoRobotRuntime& runtime, uint64_t time_usec);
void release_io_adapters(HakoRobotRuntime& runtime) noexcept;

} // namespace hakoniwa::robot_runtime::embedded::detail
