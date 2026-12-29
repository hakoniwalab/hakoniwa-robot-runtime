#include "hakoniwa/robot_runtime/embedded/runtime_parts.hpp"
#include "hakoniwa/robot_runtime/embedded/sensor_implementation.hpp"

#include "adapters/physics/mujoco/mujoco_sensor_stage.hpp"
#include "embedded/runtime_internal.hpp"
#include "factory/manifest_factory_internal.hpp"
#include "hakoniwa/robot_runtime/adapters/physics/mujoco/mujoco_actuator_plant.hpp"
#include "runtime/arbiter/priority_command_arbiter.hpp"

#include <algorithm>
#include <cstring>
#include <limits>
#include <mutex>
#include <utility>

namespace rr = hakoniwa::robot_runtime::runtime;
namespace mj = hakoniwa::robot_runtime::adapters::mujoco;
namespace factory = hakoniwa::robot_runtime::factory::detail;
namespace embedded = hakoniwa::robot_runtime::embedded;
namespace detail = hakoniwa::robot_runtime::embedded::detail;

HAKO_SENSOR_STATE_PROVIDER_DECLARE(reference);

namespace hakoniwa::robot_runtime::embedded::detail {

DirectController::DirectController(const rr::RuntimeDefinition& definition)
{
    for (const auto& actuator : definition.actuators) {
        bindings_.push_back({actuator.component_id, actuator.command_type, {}});
    }
}

void DirectController::set(size_t index, double value)
{
    bindings_.at(index).value = value;
}

rr::ControllerOutput DirectController::update(
    std::shared_ptr<const rr::IControllerInput>, const rr::RobotState&,
    const rr::RuntimeStepContext& context)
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

void DirectController::reset(const rr::RobotState&)
{
    for (auto& binding : bindings_) {
        binding.value.reset();
    }
}

rr::ComponentStatus SnapshotPublisher::publish(
    const rr::RobotState& state, const rr::RuntimeStepContext&) noexcept
{
    try {
        state_ = state;
        return {std::string(id()), rr::ComponentState::Ready, {}};
    } catch (...) {
        return {std::string(id()), rr::ComponentState::Error, "could not capture state"};
    }
}

thread_local char last_error[1024] {};

int32_t fail(int32_t code, std::string_view message) noexcept
{
    const auto size = std::min(message.size(), sizeof(last_error) - 1);
    std::memcpy(last_error, message.data(), size);
    last_error[size] = '\0';
    return code;
}

} // namespace hakoniwa::robot_runtime::embedded::detail

HakoRobotRuntime::~HakoRobotRuntime()
{
    destroying = true;
    if (started) {
        try {
            (void)instance->stop();
        } catch (...) {
            // C destruction cannot propagate exceptions.
        }
    }
    detail::release_io_adapters(*this);
}

namespace {

std::mutex sensor_registry_mutex;
constexpr auto max_time_usec =
    static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());

std::unique_ptr<HakoRobotRuntime> create_runtime(const char* path, embedded::RuntimeParts parts)
{
    detail::checked_name(path);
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
    return detail::compose(definition, std::move(parts), std::make_shared<mj::MujocoActuatorPlant>(definition));
}

} // namespace

std::unique_ptr<HakoRobotRuntime> detail::compose(const rr::RuntimeDefinition& definition,
    embedded::RuntimeParts parts, std::shared_ptr<mj::MujocoActuatorPlant> plant)
{
    auto handle = std::make_unique<HakoRobotRuntime>();
    auto ports = detail::make_io_catalog(definition);
    handle->io_catalog.reserve(ports.size());
    handle->io_handles.reserve(ports.size());
    handle->typed_handles.reserve(ports.size());
    handle->active_callbacks.reserve(ports.size());
    handle->staged_targets.reserve(definition.actuators.size());
    for (auto& port : ports) {
        detail::add_io(*handle, std::make_unique<HakoRobotRuntimeIo>(std::move(port)));
    }

    handle->physics_step_usec = plant->delta_time_usec();
    handle->controller = std::make_shared<detail::DirectController>(definition);
    handle->snapshot = std::make_shared<detail::SnapshotPublisher>();
    parts.controllers.insert(parts.controllers.begin(), handle->controller);
    parts.publishers.insert(parts.publishers.begin(), handle->snapshot);
    // One group lets controllers command distinct actuators in the same step.
    std::vector<rr::ControllerPriority> priorities;
    priorities.reserve(parts.controllers.size());
    const std::string group(handle->controller->id());
    for (const auto& controller : parts.controllers) {
        if (!controller) {
            throw std::invalid_argument("controller must not be null");
        }
        priorities.push_back({std::string(controller->id()), 0, group});
    }
    auto arbiter = std::make_shared<rr::PriorityCommandArbiter>(std::move(priorities));
    handle->instance = std::make_unique<rr::ActuatorRuntime>(
        std::move(parts.sources), std::move(parts.controllers), std::move(arbiter), plant,
        std::move(parts.publishers));

    if (!definition.sensors.empty()) {
        mj::MujocoSensorStage::ImageRendererFactory renderer_factory =
            [plant_ptr = plant.get()]() { return plant_ptr->create_image_renderer(); };
        if (parts.image_renderer) {
            renderer_factory = [plant_ptr = plant.get(), factory = std::move(parts.image_renderer),
                renderer = std::shared_ptr<hakoniwa::sensor_adapter::IImageRenderer>{},
                called = false]() mutable {
                if (!called) {
                    called = true;
                    renderer = factory(plant_ptr->model(), plant_ptr->data());
                }
                return renderer;
            };
        }
        auto& registry = rr::sensor::sensor_implementation_registry();
        if (!registry.find_state_provider("reference")) {
            (void)registry.add_state_provider(HAKO_SENSOR_STATE_PROVIDER_ENTRY(reference)());
        }
        auto stage = std::make_shared<mj::MujocoSensorStage>(
            plant->model(), plant->data(), definition.sensors, definition.sensor_seed,
            plant->delta_time_usec(), registry,
            [plant_ptr = plant.get()](const mj::MujocoSensorStage::RayCasterMount& mount) {
                return plant_ptr->create_ray_caster(
                    mount.body, mount.position_m, mount.orientation_wxyz, mount.exclude_root_body);
            },
            definition.sensor_world, renderer_factory);
        handle->instance->attach_sensors(std::move(stage), {});
    }
    handle->snapshot->initialize(handle->instance->reset());
    (void)handle->instance->start();
    handle->started = true;
    return handle;
}

namespace {

void verify_step(
    const HakoRobotRuntime& runtime, const rr::RuntimeStepReport& report,
    uint64_t expected_time)
{
    for (const auto& status : report.publisher_statuses) {
        if (status.state == rr::ComponentState::Error) {
            throw std::runtime_error(status.detail);
        }
    }
    if (report.next_step.simulation_time_usec != expected_time
        || runtime.snapshot->state().sample_time_usec != expected_time) {
        throw std::runtime_error("physical time did not advance by the requested number of steps");
    }
}

} // namespace

uint32_t hako_robot_runtime_abi_version(void)
{
    return HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION;
}

const char* hako_robot_runtime_last_error(void)
{
    return detail::last_error;
}

int32_t embedded::register_sensor_implementation(
    const hakoniwa::sensor_adapter::SensorAdapterImplementation* descriptor) noexcept
{
    return detail::call([&]() -> int32_t {
        const std::lock_guard lock(sensor_registry_mutex);
        std::string error;
        if (!rr::sensor::sensor_implementation_registry().add(descriptor, &error)) {
            return detail::fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, error);
        }
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t embedded::register_sensor_state_provider(
    const hakoniwa::sensor_adapter::SensorStateProvider* provider) noexcept
{
    return detail::call([&]() -> int32_t {
        const std::lock_guard lock(sensor_registry_mutex);
        if (!rr::sensor::sensor_implementation_registry().add_state_provider(provider)) {
            return detail::fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT,
                "invalid or duplicate sensor state provider");
        }
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t embedded::creation_error(int32_t code, const char* message) noexcept
{
    return detail::fail(code, message);
}

int32_t embedded::create(const char* manifest_path, RuntimeParts parts, HakoRobotRuntime** out) noexcept
{
    return detail::call([&]() -> int32_t {
        auto& handle = detail::checked_pointer(out, "output handle is required");
        handle = nullptr;
        handle = create_runtime(manifest_path, std::move(parts)).release();
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

void hako_robot_runtime_destroy(HakoRobotRuntime* runtime)
{
    if (runtime != nullptr && (runtime->destroying || runtime->in_state
        || !runtime->active_callbacks.empty())) {
        (void)detail::fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT,
            "cannot destroy a Runtime from its callback");
        return;
    }
    delete runtime;
}

int32_t hako_robot_runtime_reset(HakoRobotRuntime* runtime, uint64_t time_usec)
{
    return detail::call([&]() -> int32_t {
        auto& handle = detail::checked_pointer(runtime, "runtime handle is required");
        detail::require_mutation_allowed(handle);
        if (handle.restore != HakoRobotRuntime::Restore::Idle) {
            throw std::runtime_error("cannot reset during or after a failed restore");
        }
        if (time_usec > max_time_usec || time_usec % handle.physics_step_usec != 0) {
            return detail::fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT,
                "reset time must be representable and aligned to the physics step");
        }
        handle.faulted = true;
        handle.snapshot->initialize(handle.instance->reset(time_usec));
        if (handle.snapshot->state().sample_time_usec != time_usec) {
            throw std::runtime_error("physical model could not represent reset time");
        }
        const auto status = detail::reset_io_adapters(handle, time_usec);
        if (status == HAKO_ROBOT_RUNTIME_OK) {
            handle.faulted = false;
        }
        return status;
    });
}

int32_t hako_robot_runtime_step(HakoRobotRuntime* runtime, uint32_t count)
{
    return detail::call([&]() -> int32_t {
        auto& handle = detail::checked_mutable_runtime(runtime);
        const auto now = handle.snapshot->state().sample_time_usec;
        if (count == 0 || count > (max_time_usec - now) / handle.physics_step_usec) {
            return detail::fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "invalid physics step count");
        }
        handle.stepping = true;
        try {
            if (detail::needs_adapter_steps(handle)) {
                // External time-dependent adapters see the complete snapshot
                // at each boundary, including the latest sensor measurements.
                for (uint32_t index = 0; index < count; ++index) {
                    const auto expected =
                        handle.snapshot->state().sample_time_usec + handle.physics_step_usec;
                    detail::apply_input_adapters(handle);
                    verify_step(handle, handle.instance->step(), expected);
                    detail::sample_output_adapters(handle);
                }
            } else {
                const auto expected = now + count * handle.physics_step_usec;
                verify_step(handle, handle.instance->step_hakoniwa(count), expected);
            }
        } catch (...) {
            handle.stepping = false;
            handle.faulted = true;
            throw;
        }
        handle.stepping = false;
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_get_time(
    const HakoRobotRuntime* runtime, uint64_t* simulation_time_usec, uint64_t* physics_step_usec)
{
    return detail::call([&]() -> int32_t {
        const auto& handle = detail::checked_runtime(runtime);
        auto& time = detail::checked_pointer(simulation_time_usec, "time output is required");
        auto& delta = detail::checked_pointer(physics_step_usec, "physics step output is required");
        time = handle.snapshot->state().sample_time_usec;
        delta = handle.physics_step_usec;
        return HAKO_ROBOT_RUNTIME_OK;
    });
}
