#include "hakoniwa/robot_runtime/embedded/runtime.h"

#include "adapters/physics/mujoco/mujoco_sensor_stage.hpp"
#include "factory/manifest_factory_internal.hpp"
#include "hakoniwa/robot_runtime/adapters/physics/mujoco/mujoco_actuator_plant.hpp"
#include "runtime/actuator_runtime.hpp"
#include "runtime/arbiter/priority_command_arbiter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

namespace rr = hakoniwa::robot_runtime::runtime;
namespace mj = hakoniwa::robot_runtime::adapters::mujoco;
namespace factory = hakoniwa::robot_runtime::factory::detail;

namespace {

/** A caller's retained actuator setpoints form one logical control strategy. */
class DirectController final : public rr::IController {
public:
    explicit DirectController(const rr::RuntimeDefinition& definition)
    {
        for (const auto& actuator : definition.actuators) {
            bindings_.push_back({actuator.component_id, actuator.command_type, {}});
        }
    }

    bool set(std::string_view id, double value)
    {
        const auto binding = std::find_if(bindings_.begin(), bindings_.end(),
            [&](const Binding& item) { return item.id == id; });
        if (binding == bindings_.end()) {
            return false;
        }
        binding->value = value;
        return true;
    }

    std::string_view id() const noexcept override { return "embedded-actuators"; }
    std::string_view source_id() const noexcept override { return {}; }
    bool accepts(const rr::IControllerInput&) const noexcept override { return false; }

    rr::ControllerOutput update(
        std::shared_ptr<const rr::IControllerInput>,
        const rr::RobotState&, const rr::RuntimeStepContext& context) override
    {
        rr::ControllerOutput output {
            std::string(id()), {std::string(id()), rr::ComponentState::WaitingForInput, {}}, {}
        };
        for (const auto& binding : bindings_) {
            if (binding.value) {
                output.commands.push_back({
                    binding.id, binding.type, *binding.value, {},
                    context.simulation_time_usec, std::nullopt,
                });
            }
        }
        if (!output.commands.empty()) {
            output.status.state = rr::ComponentState::Ready;
        }
        return output;
    }

    void reset(const rr::RobotState&) override
    {
        for (auto& binding : bindings_) {
            binding.value.reset();
        }
    }

private:
    struct Binding {
        std::string id;
        rr::ActuatorCommandType type;
        std::optional<double> value;
    };
    std::vector<Binding> bindings_;
};

/** Owns a coherent post-step state, including the SensorStage measurements. */
class SnapshotPublisher final : public rr::IStatePublisher {
public:
    std::string_view id() const noexcept override { return "embedded-state"; }

    rr::ComponentStatus publish(
        const rr::RobotState& state, const rr::RuntimeStepContext&) noexcept override
    {
        try {
            state_ = state;
            return {std::string(id()), rr::ComponentState::Ready, {}};
        } catch (...) {
            return {std::string(id()), rr::ComponentState::Error, "could not capture state"};
        }
    }

    void reset() noexcept override { state_ = {}; }
    void initialize(rr::RobotState state) { state_ = std::move(state); }
    const rr::RobotState& state() const noexcept { return state_; }

private:
    rr::RobotState state_;
};

std::mutex sensor_registry_mutex;
thread_local char last_error[1024] {};

int32_t fail(int32_t code, std::string_view message) noexcept
{
    const auto size = std::min(message.size(), sizeof(last_error) - 1);
    std::memcpy(last_error, message.data(), size);
    last_error[size] = '\0';
    return code;
}

template<class Function>
int32_t call(Function&& function) noexcept
{
    last_error[0] = '\0';
    try {
        return function();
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

std::string_view checked_name(const char* name)
{
    if (name == nullptr || name[0] == '\0') {
        throw std::invalid_argument("a non-empty name is required");
    }
    return name;
}

constexpr auto max_time_usec =
    static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());

} // namespace

struct HakoRobotRuntime {
    std::shared_ptr<DirectController> controller;
    std::shared_ptr<SnapshotPublisher> snapshot;
    std::unique_ptr<rr::ActuatorRuntime> instance;
    std::unordered_set<std::string> range_names;
    std::uint64_t physics_step_usec {};
    bool faulted {false};
    bool started {false};

    ~HakoRobotRuntime()
    {
        if (started) {
            try {
                (void)instance->stop();
            } catch (...) {
                // C destruction cannot propagate exceptions.
            }
        }
    }
};

namespace {

template<class T>
T& checked_runtime(T* handle)
{
    auto& runtime = checked_pointer(handle, "runtime handle is required");
    if (runtime.faulted) {
        throw std::runtime_error("runtime execution failed; reset or destroy the handle");
    }
    return runtime;
}

std::unique_ptr<HakoRobotRuntime> create_runtime(const char* path)
{
    checked_name(path);
    // As in the asset build, sensor adapters are registered in the process.
    // Serialize configuration so concurrent creates cannot race registration.
    const std::lock_guard lock(sensor_registry_mutex);
    factory::ResolvedManifest manifest;
    std::string error;
    if (!factory::resolve_manifest(path, manifest, &error, rr::RuntimeInputMode::Embedded)) {
        throw std::invalid_argument(error);
    }
    rr::RuntimeDefinition definition;
    if (!rr::resolve_runtime_definition(manifest.runtime_input, definition, &error)) {
        throw std::invalid_argument(error);
    }

    auto handle = std::make_unique<HakoRobotRuntime>();
    for (const auto& sensor : definition.sensors) {
        if (sensor.type != "rangefinder") {
            throw std::invalid_argument("unsupported embedded sensor type: " + sensor.type);
        }
        handle->range_names.insert(sensor.name);
    }

    auto plant = std::make_shared<mj::MujocoActuatorPlant>(definition);
    handle->physics_step_usec = plant->delta_time_usec();
    handle->controller = std::make_shared<DirectController>(definition);
    handle->snapshot = std::make_shared<SnapshotPublisher>();
    auto arbiter = std::make_shared<rr::PriorityCommandArbiter>(
        std::vector<rr::ControllerPriority>{{std::string(handle->controller->id()), 0, {}}});
    handle->instance = std::make_unique<rr::ActuatorRuntime>(
        std::vector<std::shared_ptr<rr::ICommandSource>>{},
        std::vector<std::shared_ptr<rr::IController>>{handle->controller},
        std::move(arbiter), plant,
        std::vector<std::shared_ptr<rr::IStatePublisher>>{handle->snapshot});

    if (!definition.sensors.empty()) {
        auto stage = std::make_shared<mj::MujocoSensorStage>(
            plant->model(), plant->data(), definition.sensors, definition.sensor_seed,
            plant->delta_time_usec(), rr::sensor::sensor_implementation_registry(),
            [plant_ptr = plant.get()](const mj::MujocoSensorStage::RayCasterMount& mount) {
                return plant_ptr->create_ray_caster(
                    mount.body, mount.position_m, mount.orientation_wxyz, mount.exclude_root_body);
            },
            definition.sensor_world);
        handle->instance->attach_sensors(std::move(stage), {});
    }
    handle->snapshot->initialize(handle->instance->reset());
    (void)handle->instance->start();
    handle->started = true;
    return handle;
}

} // namespace

uint32_t hako_robot_runtime_abi_version(void)
{
    return HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION;
}

const char* hako_robot_runtime_last_error(void)
{
    return last_error;
}

int32_t hako_robot_runtime_register_sensor_implementation(const void* descriptor)
{
    return call([&]() -> int32_t {
        const std::lock_guard lock(sensor_registry_mutex);
        const auto* implementation =
            static_cast<const hakoniwa::sensor_adapter::SensorAdapterImplementation*>(descriptor);
        std::string error;
        if (!rr::sensor::sensor_implementation_registry().add(implementation, &error)) {
            return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, error);
        }
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_create(const char* manifest_path, HakoRobotRuntime** out)
{
    return call([&]() -> int32_t {
        auto& handle = checked_pointer(out, "output handle is required");
        handle = nullptr;
        handle = create_runtime(manifest_path).release();
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

void hako_robot_runtime_destroy(HakoRobotRuntime* runtime)
{
    delete runtime;
}

int32_t hako_robot_runtime_reset(HakoRobotRuntime* runtime, uint64_t time_usec)
{
    return call([&]() -> int32_t {
        auto& handle = checked_pointer(runtime, "runtime handle is required");
        if (time_usec > max_time_usec || time_usec % handle.physics_step_usec != 0) {
            return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT,
                "reset time must be representable and aligned to the physics step");
        }
        handle.faulted = true;
        handle.snapshot->initialize(handle.instance->reset(time_usec));
        if (handle.snapshot->state().sample_time_usec != time_usec) {
            throw std::runtime_error("physical model could not represent reset time");
        }
        handle.faulted = false;
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_step(HakoRobotRuntime* runtime, uint32_t count)
{
    return call([&]() -> int32_t {
        auto& handle = checked_runtime(runtime);
        const auto now = handle.snapshot->state().sample_time_usec;
        if (count == 0 || count > (max_time_usec - now) / handle.physics_step_usec) {
            return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "invalid physics step count");
        }
        const auto expected = now + count * handle.physics_step_usec;
        handle.faulted = true;
        // The existing substep loop publishes the coherent state once, after
        // the last fixed step. The direct controller participates in each step.
        const auto report = handle.instance->step_hakoniwa(count);
        for (const auto& status : report.publisher_statuses) {
            if (status.state == rr::ComponentState::Error) {
                throw std::runtime_error(status.detail);
            }
        }
        if (report.next_step.simulation_time_usec != expected
            || handle.snapshot->state().sample_time_usec != expected) {
            throw std::runtime_error("physical time did not advance by the requested number of steps");
        }
        handle.faulted = false;
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_get_time(
    const HakoRobotRuntime* runtime, uint64_t* simulation_time_usec, uint64_t* physics_step_usec)
{
    return call([&]() -> int32_t {
        const auto& handle = checked_runtime(runtime);
        auto& time = checked_pointer(simulation_time_usec, "time output is required");
        auto& delta = checked_pointer(physics_step_usec, "physics step output is required");
        time = handle.snapshot->state().sample_time_usec;
        delta = handle.physics_step_usec;
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_set_actuator(
    HakoRobotRuntime* runtime, const char* actuator_id, double value)
{
    return call([&]() -> int32_t {
        auto& handle = checked_runtime(runtime);
        const auto name = checked_name(actuator_id);
        if (!std::isfinite(value)) {
            return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "actuator target must be finite");
        }
        if (!handle.controller->set(name, value)) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_FOUND, "unknown actuator");
        }
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_get_actuator(
    const HakoRobotRuntime* runtime, const char* actuator_id, HakoRobotRuntimeActuatorState* out)
{
    return call([&]() -> int32_t {
        const auto& handle = checked_runtime(runtime);
        const auto name = checked_name(actuator_id);
        auto& result = checked_pointer(out, "actuator state output is required");
        const auto& states = handle.snapshot->state().actuators;
        const auto state = std::find_if(states.begin(), states.end(),
            [&](const rr::ActuatorState& item) { return item.actuator_id == name; });
        if (state == states.end()) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_FOUND, "unknown actuator");
        }
        result = {state->simulation_time_usec, state->position_rad,
            state->velocity_rad_per_sec, state->effort_newton_metre};
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_get_body(
    const HakoRobotRuntime* runtime, const char* body_id, HakoRobotRuntimeBodyState* out)
{
    return call([&]() -> int32_t {
        const auto& handle = checked_runtime(runtime);
        const auto name = checked_name(body_id);
        auto& result = checked_pointer(out, "body state output is required");
        const auto& states = handle.snapshot->state().bodies;
        const auto state = std::find_if(states.begin(), states.end(),
            [&](const rr::BodyState& item) { return item.body_id == name; });
        if (state == states.end()) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_FOUND, "unknown body state binding");
        }
        result = {
            state->simulation_time_usec,
            {state->position.x, state->position.y, state->position.z},
            {state->orientation.x, state->orientation.y, state->orientation.z, state->orientation.w},
            {state->linear_velocity.x, state->linear_velocity.y, state->linear_velocity.z},
            {state->angular_velocity.x, state->angular_velocity.y, state->angular_velocity.z},
        };
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_get_range(
    const HakoRobotRuntime* runtime, const char* sensor_name, HakoRobotRuntimeRange* out)
{
    return call([&]() -> int32_t {
        const auto& handle = checked_runtime(runtime);
        const auto name = checked_name(sensor_name);
        auto& result = checked_pointer(out, "range output is required");
        if (!handle.range_names.contains(std::string(name))) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_FOUND, "unknown range sensor");
        }
        const auto& readings = handle.snapshot->state().sensor_readings;
        const auto reading = std::find_if(readings.begin(), readings.end(),
            [&](const rr::SensorReading& item) { return item.sensor_name == name; });
        if (reading == readings.end() || !reading->has_sample || !reading->has_range) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_READY, "range sample is not ready");
        }
        const auto& range = reading->range;
        result = {reading->sample_time_usec, range.range, range.min_range,
            range.max_range, range.field_of_view, range.variance, range.radiation_type};
        return HAKO_ROBOT_RUNTIME_OK;
    });
}
