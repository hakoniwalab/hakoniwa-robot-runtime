#include "embedded/runtime_internal.hpp"
#include "adapters/physics/mujoco/mujoco_sensor_stage.hpp"
#include "runtime/state/parts.hpp"

#include <algorithm>
#include <limits>
#include <unordered_set>

namespace rr = hakoniwa::robot_runtime::runtime;
namespace mj = hakoniwa::robot_runtime::adapters::mujoco;
namespace detail = hakoniwa::robot_runtime::embedded::detail;
namespace state = rr::state;

namespace hakoniwa::robot_runtime::embedded::detail {
namespace {

constexpr auto max_time = std::numeric_limits<std::int64_t>::max();

void vector_state(const HakoRobotRuntimeStateIo& io, rr::Vector3State& vector)
{
    state::value(io, "x", vector.x);
    state::value(io, "y", vector.y);
    state::value(io, "z", vector.z);
}

void port_state(const HakoRobotRuntimeStateIo& io, HakoRobotRuntimeIo& port)
{
    std::uint8_t present = port.has_input;
    const auto active = io.value(io.context, "has_input", HAKO_ROBOT_RUNTIME_STATE_BOOL,
        &present, port.adapter.update != nullptr);
    if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
        port.has_input = active != 0;
    }
    state::value(io, "input_time_usec", port.input_time_usec, active ? max_time : 0);
    const auto size = state::list(io, "retained_input", port.retained_input,
        active ? port.data_size : 0);
    if (active && port.data_layout == HAKO_ROBOT_RUNTIME_DATA_FIXED && size != port.data_size) {
        state::refuse(io, "the retained input has the wrong size for " + port.name);
    }
}

void adapter_state(const HakoRobotRuntimeStateParts& parts, HakoRobotRuntimeIo& port)
{
    const auto name = std::to_string(port.kind) + "/" + port.name;
    if (!port.settings && !port.state_type.empty()) {
        parts.refuse(parts.context, "port", name.c_str(), "it does not say its settings");
        return;
    }
    if (port.state_type.empty() || (port.state_version && !port.state)) {
        parts.refuse(parts.context, "port", name.c_str(), "it does not say what it keeps");
        return;
    }
    state::settings(parts, "port", name.c_str(), [&](const auto& out) {
        port.settings(port.adapter.context, &out);
    });
    state::part(parts, "port", name.c_str(), port.state_type.c_str(), port.state_version,
        [&](const auto& io) { port.state(port.adapter.context, &io); },
        [&] {
            if (port.state_loaded) {
                port.state_loaded(port.adapter.context);
            }
        });
}

// A refusal during a restore must leave the handle unusable.
struct Restore {
    const HakoRobotRuntimeStateParts& host;
    bool refused {};
    const HakoRobotRuntimeStateIo* current {};
    HakoRobotRuntimeStateIo io {};

    HakoRobotRuntimeStateParts parts()
    {
        return {host.abi, sizeof(HakoRobotRuntimeStateParts), host.mode, this,
            [](void* context, const char* kind, const char* name, const char* type,
                std::uint32_t version) -> const HakoRobotRuntimeStateIo* {
                auto& self = *static_cast<Restore*>(context);
                self.current = self.host.begin(self.host.context, kind, name, type, version);
                if (self.current == nullptr) {
                    self.refused |= self.host.mode != HAKO_ROBOT_RUNTIME_STATE_LOADED && version != 0
                        && std::string_view(kind) != "settings";
                    return nullptr;
                }
                if (self.current->abi != HAKO_ROBOT_RUNTIME_STATE_ABI
                    || self.current->struct_size < sizeof(self.io)) {
                    return self.current;
                }
                self.io = *self.current;
                if (self.io.mode != self.host.mode || !self.io.value || !self.io.bytes || !self.io.refuse) {
                    return self.current;
                }
                self.io.context = &self;
                self.io.value = [](void* ctx, const char* key, HakoRobotRuntimeStateType type,
                    void* field, std::uint64_t most) -> std::uint64_t {
                    auto& restore = *static_cast<Restore*>(ctx);
                    const auto& io = *restore.current;
                    const auto result = io.value(io.context, key, type, field, most);
                    if (type != HAKO_ROBOT_RUNTIME_STATE_S32 && type != HAKO_ROBOT_RUNTIME_STATE_S64
                        && result > most) {
                        state::refuse(restore.io, std::string(key) + " exceeds its limit");
                        return 0;
                    }
                    return result;
                };
                self.io.bytes = [](void* ctx, const char* key, void* data, std::uint64_t size) {
                    const auto& io = *static_cast<Restore*>(ctx)->current;
                    io.bytes(io.context, key, data, size);
                };
                self.io.refuse = [](void* ctx, const char* reason) {
                    auto& restore = *static_cast<Restore*>(ctx);
                    restore.refused = true;
                    restore.current->refuse(restore.current->context, reason);
                };
                return &self.io;
            },
            [](void* context) {
                const auto& self = *static_cast<Restore*>(context);
                self.host.end(self.host.context);
            },
            [](void* context, const char* kind, const char* name, const char* reason) {
                auto& self = *static_cast<Restore*>(context);
                self.refused = true;
                self.host.refuse(self.host.context, kind, name, reason);
            }};
    }
};

} // namespace

void DirectController::settings(const HakoRobotRuntimeSettings& out) const
{
    out.count(out.context, "targets", bindings_.size());
    for (std::size_t i = 0; i < bindings_.size(); ++i) {
        const auto prefix = "targets." + std::to_string(i);
        state::setting(out, (prefix + ".id").c_str(), bindings_[i].id);
        state::setting(out, (prefix + ".command_type").c_str(), bindings_[i].type);
    }
}

void DirectController::state(const HakoRobotRuntimeStateIo& io)
{
    if (!state::matches(io, "targets", bindings_.size())) {
        return;
    }
    for (auto& binding : bindings_) {
        state::optional(io, "target_set", binding.value,
            [&](double& target) { state::value(io, "target", target); });
    }
}

void SnapshotPublisher::state(const HakoRobotRuntimeStateIo& io)
{
    if (!state::matches(io, "actuators", state_.actuators.size())
        || !state::matches(io, "bodies", state_.bodies.size())) {
        return;
    }
    state::value(io, "sample_time_usec", state_.sample_time_usec, max_time);
    for (auto& actuator : state_.actuators) {
        state::value(io, "position_rad", actuator.position_rad);
        state::value(io, "velocity_rad_per_sec", actuator.velocity_rad_per_sec);
        state::value(io, "effort_newton_metre", actuator.effort_newton_metre);
        state::value(io, "simulation_time_usec", actuator.simulation_time_usec, max_time);
    }
    for (auto& body : state_.bodies) {
        vector_state(io, body.position);
        state::value(io, "qx", body.orientation.x);
        state::value(io, "qy", body.orientation.y);
        state::value(io, "qz", body.orientation.z);
        state::value(io, "qw", body.orientation.w);
        vector_state(io, body.linear_velocity);
        vector_state(io, body.angular_velocity);
        state::value(io, "simulation_time_usec", body.simulation_time_usec, max_time);
    }
    if (!state_.humanoids.empty()) {
        state::refuse(io, "person readings cannot be restored");
    }
}

} // namespace hakoniwa::robot_runtime::embedded::detail

namespace hakoniwa::robot_runtime::runtime {

class RuntimeStateAccess {
    static void settings(const HakoRobotRuntime& handle, const HakoRobotRuntimeSettings& out)
    {
        state::setting(out, "physics_step_usec", handle.physics_step_usec);
        handle.controller->settings(out);
        out.count(out.context, "ports", handle.io_catalog.size());
        for (std::size_t i = 0; i < handle.io_catalog.size(); ++i) {
            const auto& port = *handle.io_catalog[i];
            const auto prefix = "ports." + std::to_string(i);
            state::setting(out, (prefix + ".kind").c_str(), port.kind);
            state::setting(out, (prefix + ".name").c_str(), port.name);
            state::setting(out, (prefix + ".data_type").c_str(), port.data_type);
            state::setting(out, (prefix + ".data_layout").c_str(), port.data_layout);
            state::setting(out, (prefix + ".data_size").c_str(), port.data_size);
        }
    }

    static void feedback(ActuatorRuntime& runtime, const HakoRobotRuntimeStateIo& io)
    {
        // The embedded arbiter has one group, but a controller may submit
        // several commands for the same actuator.
        constexpr auto limit = 4096;
        state::optional(io, "selected", runtime.previous_selected_control_id_,
            [&](auto& id) { state::text(io, "control_id", id, limit); });
        auto& commands = runtime.previous_selected_commands_;
        std::uint64_t count = commands.size();
        count = state::value(io, "commands", count, 65536);
        std::size_t remaining = 1024 * 1024;
        if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
            commands.resize(count);
        }
        for (std::size_t i = 0; i < count; ++i) {
            ActuatorCommand empty;
            auto& command = io.mode == HAKO_ROBOT_RUNTIME_STATE_CHECK ? empty : commands[i];
            remaining -= state::text(io, "actuator_id", command.actuator_id,
                std::min<std::size_t>(limit, remaining)).size();
            auto type = static_cast<std::uint32_t>(command.type);
            const auto saved = state::value(io, "command_type", type,
                static_cast<std::uint32_t>(ActuatorCommandType::Effort));
            if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
                command.type = static_cast<ActuatorCommandType>(saved);
            }
            state::value(io, "value", command.value);
            remaining -= state::text(io, "source_id", command.source_id,
                std::min<std::size_t>(limit, remaining)).size();
            state::value(io, "created_at_usec", command.created_at_usec);
            state::optional(io, "expires", command.expires_at_usec,
                [&](auto& time) { state::value(io, "expires_at_usec", time); });
        }
    }

public:
    static void visit(HakoRobotRuntime& handle, const HakoRobotRuntimeStateParts& parts)
    {
        auto& runtime = *handle.instance;
        state::part(parts, "physics", "", dynamic_cast<IStatefulPart*>(runtime.plant_.get()));
        state::settings(parts, "runtime", "", [&](const auto& out) { settings(handle, out); });
        state::part(parts, "runtime", "", "embedded/runtime", 1,
            [&](const auto& io) {
                feedback(runtime, io);
                handle.controller->state(io);
                handle.snapshot->state(io);
                if (!state::matches(io, "ports", handle.io_catalog.size())) {
                    return;
                }
                for (const auto& port : handle.io_catalog) {
                    state::matches(io, "bound", handle.typed_handles.contains(&port->typed));
                    detail::port_state(io, *port);
                }
            },
            [&] {
                for (const auto& port : handle.io_catalog) {
                    port->clear_views();
                }
                if (auto* stage = dynamic_cast<mj::MujocoSensorStage*>(runtime.sensor_stage_.get())) {
                    stage->restore_readings(handle.snapshot->restored_state());
                }
            });

        std::unordered_set<const void*> seen;
        seen.insert(handle.controller.get());
        seen.insert(handle.snapshot.get());
        const auto visit_parts = [&](const char* kind, const auto& objects) {
            for (const auto& object : objects) {
                if (seen.insert(dynamic_cast<const void*>(object.get())).second) {
                    const std::string id(object->id());
                    state::part(parts, kind, id.c_str(), dynamic_cast<IStatefulPart*>(object.get()));
                }
            }
        };
        visit_parts("source", runtime.sources_);
        visit_parts("controller", runtime.controllers_);
        visit_parts("publisher", runtime.publishers_);
        for (const auto& port : handle.io_catalog) {
            if (port->external) {
                detail::adapter_state(parts, *port);
            }
        }
        if (runtime.sensor_stage_) {
            state::part(parts, "sensors", "", dynamic_cast<IStatefulPart*>(runtime.sensor_stage_.get()));
            if (auto* stage = dynamic_cast<mj::MujocoSensorStage*>(runtime.sensor_stage_.get())) {
                stage->sensor_parts(parts);
            }
        }
    }
};

} // namespace hakoniwa::robot_runtime::runtime

int32_t hako_robot_runtime_state(HakoRobotRuntime* runtime, const HakoRobotRuntimeStateParts* parts)
{
    return detail::call([&]() -> int32_t {
        auto& handle = detail::checked_pointer(runtime, "runtime handle is required");
        const auto& host = detail::checked_pointer(parts, "state callbacks are required");
        if (host.abi != HAKO_ROBOT_RUNTIME_STATE_ABI || host.struct_size < sizeof(host)
            || host.mode < HAKO_ROBOT_RUNTIME_STATE_ASK || host.mode > HAKO_ROBOT_RUNTIME_STATE_LOADED
            || !host.begin || !host.end || !host.refuse) {
            throw std::invalid_argument("invalid state callbacks");
        }
        detail::require_mutation_allowed(handle);
        if (handle.stepping) {
            throw std::invalid_argument("cannot save or restore during a step");
        }
        const bool loaded = host.mode == HAKO_ROBOT_RUNTIME_STATE_LOADED;
        using Phase = HakoRobotRuntime::Restore;
        if (loaded ? handle.restore != Phase::AwaitingLoaded : handle.faulted) {
            throw std::runtime_error("Runtime is faulted or in the wrong restore phase");
        }
        struct Scope {
            bool& active;
            ~Scope() { active = false; }
        } scope {handle.in_state};
        handle.in_state = true;
        const bool loading = host.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD;
        if (loading || loaded) {
            handle.restore = Phase::Failed;
            handle.faulted = true;
        }
        detail::Restore restore {host};
        rr::RuntimeStateAccess::visit(handle, restore.parts());
        if (!restore.refused) {
            handle.restore = loading ? Phase::AwaitingLoaded : Phase::Idle;
            if (loaded) {
                handle.faulted = false;
            }
        }
        return HAKO_ROBOT_RUNTIME_OK;
    });
}
