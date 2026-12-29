#include "embedded/runtime_internal.hpp"
#include "embedded/type_registry.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

namespace detail = hakoniwa::robot_runtime::embedded::detail;

struct HakoRobotRuntimeCommandSink {
    explicit HakoRobotRuntimeCommandSink(HakoRobotRuntime& owner)
        : runtime(owner), targets(owner.staged_targets)
    {
        targets.clear();
    }

    HakoRobotRuntime& runtime;
    std::vector<detail::ScalarTarget>& targets;
    int32_t status {HAKO_ROBOT_RUNTIME_OK};
};

namespace {

using detail::call;
using detail::checked_io;
using detail::checked_mutable_runtime;
using detail::checked_name;
using detail::checked_pointer;
using detail::checked_runtime;
using detail::fail;

class CallbackScope {
public:
    CallbackScope(const HakoRobotRuntime& runtime, const HakoRobotRuntimeIo& io)
        : runtime_(runtime)
    {
        auto& active = runtime_.active_callbacks;
        if (std::find(active.begin(), active.end(), &io) != active.end()) {
            throw std::invalid_argument("recursive callback for I/O: " + io.name);
        }
        active.push_back(&io);
    }

    ~CallbackScope() { runtime_.active_callbacks.pop_back(); }
    CallbackScope(const CallbackScope&) = delete;
    CallbackScope& operator=(const CallbackScope&) = delete;

private:
    const HakoRobotRuntime& runtime_;
};

int32_t callback_error(int32_t status, const char* diagnostic)
{
    if (status > HAKO_ROBOT_RUNTIME_OK || status < HAKO_ROBOT_RUNTIME_BUFFER_TOO_SMALL) {
        status = HAKO_ROBOT_RUNTIME_ERROR;
    }
    return fail(status, diagnostic);
}

const HakoRobotRuntimeIo* find_port(
    const HakoRobotRuntime& runtime, HakoRobotRuntimeIoKind kind, std::string_view name)
{
    const auto match = std::find_if(runtime.io_catalog.begin(), runtime.io_catalog.end(),
        [&](const auto& io) { return io->kind == kind && io->name == name; });
    return match == runtime.io_catalog.end() ? nullptr : match->get();
}

int32_t validate_access(
    const HakoRobotRuntimeIo& io, HakoRobotRuntimeIoDirection direction,
    HakoRobotRuntimeDataType expected_type)
{
    if (detail::io_direction(io.kind) != direction) {
        return fail(HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH, "I/O direction does not match");
    }
    if (io.data_type != expected_type) {
        return fail(HAKO_ROBOT_RUNTIME_TYPE_MISMATCH, "I/O data type does not match");
    }
    return HAKO_ROBOT_RUNTIME_OK;
}

const HakoRobotRuntimeTypedIo& checked_typed_io(
    const HakoRobotRuntime& runtime, const HakoRobotRuntimeTypedIo* io)
{
    if (io == nullptr || !runtime.typed_handles.contains(io)) {
        throw std::invalid_argument("typed I/O handle does not belong to this Runtime");
    }
    return *io;
}

bool valid_payload_size(const HakoRobotRuntimeIo& io, size_t size) noexcept
{
    return io.data_layout == HAKO_ROBOT_RUNTIME_DATA_FIXED
        ? size == io.data_size : size <= io.data_size;
}

int32_t validate_scalar_target(
    const HakoRobotRuntimeIo& port,
    HakoRobotRuntimeCommandType command_type, double value)
{
    if (port.external || port.kind != HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND) {
        return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "a scalar physical actuator handle is required");
    }
    if (command_type != port.command_type) {
        return fail(HAKO_ROBOT_RUNTIME_TYPE_MISMATCH, "actuator command type does not match");
    }
    if (!std::isfinite(value)) {
        return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "actuator target must be finite");
    }
    return HAKO_ROBOT_RUNTIME_OK;
}

int32_t stage_scalar_target(
    HakoRobotRuntimeCommandSink& sink, const HakoRobotRuntimeIo& port,
    HakoRobotRuntimeCommandType command_type, double value)
{
    const auto status = validate_scalar_target(port, command_type, value);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    const auto duplicate = std::find_if(sink.targets.begin(), sink.targets.end(),
        [&](const auto& target) { return target.index == port.state_index; });
    if (duplicate != sink.targets.end()) {
        return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "duplicate physical actuator target");
    }
    sink.targets.push_back({port.state_index, value});
    return HAKO_ROBOT_RUNTIME_OK;
}

void commit_targets(const HakoRobotRuntimeCommandSink& sink)
{
    for (const auto& target : sink.targets) {
        sink.runtime.controller->set(target.index, target.value);
    }
}

int32_t read_external(
    const HakoRobotRuntime& runtime, const HakoRobotRuntimeIo& port,
    void* out, size_t capacity, size_t& actual)
{
    const void* data = nullptr;
    size_t size = 0;
    const CallbackScope scope(runtime, port);
    const auto status = port.adapter.read(port.adapter.context, &runtime, &data, &size);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return callback_error(status, "I/O read adapter failed");
    }
    if (!valid_payload_size(port, size)) {
        return fail(HAKO_ROBOT_RUNTIME_SIZE_MISMATCH, "I/O adapter returned an invalid payload size");
    }
    if (size != 0 && data == nullptr) {
        return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "I/O adapter returned a null payload");
    }
    actual = size;
    if (out == nullptr) {
        return HAKO_ROBOT_RUNTIME_OK;
    }
    if (capacity < size) {
        return fail(HAKO_ROBOT_RUNTIME_BUFFER_TOO_SMALL, "I/O read buffer is too small");
    }
    if (size != 0) {
        std::memmove(out, data, size);
    }
    return HAKO_ROBOT_RUNTIME_OK;
}

int32_t read_standard(
    const HakoRobotRuntime& runtime, const HakoRobotRuntimeIo& port,
    void* out, size_t capacity, size_t& actual)
{
    // A size query or undersized buffer still checks whether a sample is ready.
    std::vector<std::byte> scratch;
    const bool fits = out != nullptr && capacity >= port.data_size;
    if (!fits) {
        scratch.resize(port.data_size);
    }
    if (!detail::read_io(port, runtime.snapshot->state(), fits ? out : scratch.data())) {
        return fail(HAKO_ROBOT_RUNTIME_NOT_READY, "sensor sample is not ready");
    }
    actual = port.data_size;
    if (out != nullptr && !fits) {
        return fail(HAKO_ROBOT_RUNTIME_BUFFER_TOO_SMALL, "I/O read buffer is too small");
    }
    return HAKO_ROBOT_RUNTIME_OK;
}

int32_t read_payload(
    const HakoRobotRuntime& runtime, const HakoRobotRuntimeIo& port,
    void* out, size_t capacity, size_t& actual, bool fixed_only)
{
    if (fixed_only && (port.data_layout != HAKO_ROBOT_RUNTIME_DATA_FIXED
            || capacity != port.data_size)) {
        return fail(HAKO_ROBOT_RUNTIME_SIZE_MISMATCH, "fixed I/O record size does not match");
    }
    if (out == nullptr && (fixed_only || capacity != 0)) {
        return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "I/O data buffer is required");
    }
    return port.external
        ? read_external(runtime, port, out, capacity, actual)
        : read_standard(runtime, port, out, capacity, actual);
}

int32_t transfer_read(
    const HakoRobotRuntime& runtime, const HakoRobotRuntimeIo& port,
    HakoRobotRuntimeDataType expected_type, void* out, size_t capacity,
    size_t& actual, bool fixed_only)
{
    const auto status = validate_access(port, HAKO_ROBOT_RUNTIME_IO_READ, expected_type);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    return read_payload(runtime, port, out, capacity, actual, fixed_only);
}

int32_t transfer_typed_read(
    const HakoRobotRuntime& runtime, const HakoRobotRuntimeTypedIo* io,
    void* out, size_t capacity, size_t& actual, bool fixed_only)
{
    const auto& typed = checked_typed_io(runtime, io);
    if (typed.direction != HAKO_ROBOT_RUNTIME_IO_READ) {
        return fail(HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH, "I/O direction does not match");
    }
    return read_payload(runtime, *typed.port, out, capacity, actual, fixed_only);
}

int32_t invoke_write(
    HakoRobotRuntime& runtime, const HakoRobotRuntimeIo& port,
    HakoRobotRuntimeIoWriteFnV1 callback, const void* data, size_t size,
    uint64_t accepted_time, HakoRobotRuntimeCommandSink& sink)
{
    const CallbackScope scope(runtime, port);
    const auto status = callback(port.adapter.context, &runtime, data, size, accepted_time, &sink);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return callback_error(status, "I/O write/update adapter failed");
    }
    if (sink.status != HAKO_ROBOT_RUNTIME_OK) {
        return fail(sink.status, "I/O adapter submitted an invalid command transaction");
    }
    return HAKO_ROBOT_RUNTIME_OK;
}

int32_t write_standard(
    HakoRobotRuntime& runtime, const HakoRobotRuntimeIo& port, const void* data)
{
    HakoRobotRuntimeActuatorCommandV1 command {};
    std::memcpy(&command, data, sizeof(command));
    const auto status = validate_scalar_target(port, command.command_type, command.value);
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        runtime.controller->set(port.state_index, command.value);
    }
    return status;
}

int32_t write_external(
    HakoRobotRuntime& runtime, HakoRobotRuntimeIo& port, const void* data, size_t size)
{
    // Prepare a candidate copy before calling the adapter. A rejected input
    // cannot replace the previously accepted payload or physical targets.
    const bool retain = port.adapter.update != nullptr;
    if (retain) {
        port.staged_input.resize(size);
        if (size != 0) {
            std::memcpy(port.staged_input.data(), data, size);
        }
    }
    const auto now = runtime.snapshot->state().sample_time_usec;
    HakoRobotRuntimeCommandSink sink(runtime);
    const auto status = invoke_write(runtime, port, port.adapter.write,
        retain ? port.staged_input.data() : data, size, now, sink);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    commit_targets(sink);
    if (retain) {
        port.retained_input.swap(port.staged_input);
        port.staged_input.clear();
        port.input_time_usec = now;
        port.has_input = true;
    }
    return HAKO_ROBOT_RUNTIME_OK;
}

int32_t write_payload(
    HakoRobotRuntime& runtime, HakoRobotRuntimeIo& port,
    const void* data, size_t size, bool fixed_only)
{
    if ((fixed_only && port.data_layout != HAKO_ROBOT_RUNTIME_DATA_FIXED)
        || !valid_payload_size(port, size)) {
        return fail(HAKO_ROBOT_RUNTIME_SIZE_MISMATCH, "I/O data size does not match");
    }
    if (size != 0 && data == nullptr) {
        return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "I/O data buffer is required");
    }
    return port.external
        ? write_external(runtime, port, data, size)
        : write_standard(runtime, port, data);
}

int32_t transfer_write(
    HakoRobotRuntime& runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeDataType expected_type, const void* data, size_t size, bool fixed_only)
{
    // All catalog entries are owned by and mutable within this Runtime.
    auto& port = const_cast<HakoRobotRuntimeIo&>(checked_io(runtime, io));
    const auto status = validate_access(port, HAKO_ROBOT_RUNTIME_IO_WRITE, expected_type);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    return write_payload(runtime, port, data, size, fixed_only);
}

int32_t transfer_typed_write(
    HakoRobotRuntime& runtime, const HakoRobotRuntimeTypedIo* io,
    const void* data, size_t size, bool fixed_only)
{
    const auto& typed = checked_typed_io(runtime, io);
    if (typed.direction != HAKO_ROBOT_RUNTIME_IO_WRITE) {
        return fail(HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH, "I/O direction does not match");
    }
    return write_payload(runtime, *typed.port, data, size, fixed_only);
}

} // namespace

namespace hakoniwa::robot_runtime::embedded::detail {

void require_mutation_allowed(const HakoRobotRuntime& runtime)
{
    if (runtime.destroying || runtime.in_state || !runtime.active_callbacks.empty()) {
        throw std::invalid_argument("mutating a Runtime from its callback is not allowed");
    }
}

HakoRobotRuntime& checked_mutable_runtime(HakoRobotRuntime* runtime)
{
    auto& handle = checked_runtime(runtime);
    require_mutation_allowed(handle);
    return handle;
}

const HakoRobotRuntimeIo& checked_io(
    const HakoRobotRuntime& runtime, const HakoRobotRuntimeIo* io)
{
    if (io == nullptr || !runtime.io_handles.contains(io)) {
        throw std::invalid_argument("I/O handle does not belong to this Runtime");
    }
    return *io;
}

const HakoRobotRuntimeIo* add_io(
    HakoRobotRuntime& runtime, std::unique_ptr<HakoRobotRuntimeIo> io)
{
    if (io->external) {
        // One active scope per port, including nested provider reads.
        runtime.active_callbacks.reserve(runtime.io_catalog.size() + 1);
    }
    io->typed.port = io.get();
    const auto* address = io.get();
    const auto [it, inserted] = runtime.io_handles.insert(address);
    if (!inserted) {
        throw std::logic_error("I/O entry is already owned by this Runtime");
    }
    try {
        runtime.io_catalog.push_back(std::move(io));
    } catch (...) {
        runtime.io_handles.erase(it);
        throw;
    }
    return address;
}

bool needs_adapter_steps(const HakoRobotRuntime& runtime)
{
    return std::any_of(runtime.io_catalog.begin(), runtime.io_catalog.end(),
        [](const auto& io) {
            return io->adapter.sample != nullptr || (io->adapter.update != nullptr && io->has_input);
        });
}

void apply_input_adapters(HakoRobotRuntime& runtime)
{
    HakoRobotRuntimeCommandSink sink(runtime);
    for (const auto& io : runtime.io_catalog) {
        if (io->adapter.update == nullptr || !io->has_input) {
            continue;
        }
        const auto status = invoke_write(runtime, *io, io->adapter.update,
            io->retained_input.data(), io->retained_input.size(), io->input_time_usec, sink);
        if (status != HAKO_ROBOT_RUNTIME_OK) {
            throw std::runtime_error("I/O update failed for " + io->name + ": " + last_error);
        }
    }
    commit_targets(sink);
}

void sample_output_adapters(HakoRobotRuntime& runtime)
{
    for (const auto& io : runtime.io_catalog) {
        if (io->adapter.sample == nullptr) {
            continue;
        }
        const CallbackScope scope(runtime, *io);
        const auto status = io->adapter.sample(io->adapter.context, &runtime);
        if (status != HAKO_ROBOT_RUNTIME_OK) {
            throw std::runtime_error("I/O sampling failed for " + io->name);
        }
    }
}

int32_t reset_io_adapters(HakoRobotRuntime& runtime, uint64_t time_usec)
{
    // Clear all accepted inputs even if one provider subsequently fails reset.
    for (const auto& io : runtime.io_catalog) {
        io->clear_views();
        io->retained_input.clear();
        io->staged_input.clear();
        io->input_time_usec = 0;
        io->has_input = false;
    }
    int32_t result = HAKO_ROBOT_RUNTIME_OK;
    for (const auto& io : runtime.io_catalog) {
        if (io->adapter.reset == nullptr) {
            continue;
        }
        int32_t status;
        try {
            const CallbackScope scope(runtime, *io);
            status = io->adapter.reset(io->adapter.context, time_usec);
        } catch (...) {
            status = HAKO_ROBOT_RUNTIME_ERROR;
        }
        if (result == HAKO_ROBOT_RUNTIME_OK && status != HAKO_ROBOT_RUNTIME_OK) {
            result = status;
        }
    }
    if (result != HAKO_ROBOT_RUNTIME_OK) {
        return callback_error(result, "I/O adapter reset failed");
    }
    return HAKO_ROBOT_RUNTIME_OK;
}

void release_io_adapters(HakoRobotRuntime& runtime) noexcept
{
    for (auto it = runtime.io_catalog.rbegin(); it != runtime.io_catalog.rend(); ++it) {
        auto& adapter = (*it)->adapter;
        if (adapter.release != nullptr) {
            try {
                adapter.release(adapter.context);
            } catch (...) {
                // C destruction cannot propagate provider exceptions.
            }
        }
    }
}

} // namespace hakoniwa::robot_runtime::embedded::detail

int32_t hako_robot_runtime_register_data_type(
    const HakoRobotRuntimeDataTypeInfoV1* info, size_t info_size, HakoRobotRuntimeDataType* out)
{
    return call([&]() -> int32_t {
        auto& result = checked_pointer(out, "type ID output is required");
        result = 0;
        if (info_size != sizeof(HakoRobotRuntimeDataTypeInfoV1)) {
            return fail(HAKO_ROBOT_RUNTIME_SIZE_MISMATCH, "type descriptor size does not match");
        }
        const auto status = detail::data_type_registry().add(
            checked_pointer(info, "type descriptor is required"), result);
        if (status != HAKO_ROBOT_RUNTIME_OK) {
            return fail(status, "invalid or conflicting data type registration");
        }
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_find_data_type(
    const char* name, uint32_t version, HakoRobotRuntimeDataType* out)
{
    return call([&]() -> int32_t {
        auto& result = checked_pointer(out, "type ID output is required");
        result = 0;
        const auto* type = detail::data_type_registry().find(checked_name(name), version);
        if (type == nullptr) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_FOUND, "data type is not registered");
        }
        result = type->id;
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_get_data_type_info(
    HakoRobotRuntimeDataType type, HakoRobotRuntimeDataTypeInfoV1* out, size_t out_size)
{
    return call([&]() -> int32_t {
        if (out_size != sizeof(HakoRobotRuntimeDataTypeInfoV1)) {
            return fail(HAKO_ROBOT_RUNTIME_SIZE_MISMATCH, "type descriptor size does not match");
        }
        auto& result = checked_pointer(out, "type descriptor output is required");
        const auto* definition = detail::data_type_registry().find(type);
        if (definition == nullptr) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_FOUND, "data type is not registered");
        }
        result = definition->describe();
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_register_io(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIoAdapterV1* adapter,
    size_t adapter_size, const HakoRobotRuntimeIo** out)
{
    return call([&]() -> int32_t {
        auto& result = checked_pointer(out, "I/O handle output is required");
        result = nullptr;
        auto& handle = checked_mutable_runtime(runtime);
        if (adapter_size != sizeof(HakoRobotRuntimeIoAdapterV1)
            && adapter_size != sizeof(HakoRobotRuntimeIoAdapterV2)) {
            return fail(HAKO_ROBOT_RUNTIME_SIZE_MISMATCH, "I/O adapter descriptor size does not match");
        }
        const auto& descriptor = checked_pointer(adapter, "I/O adapter is required");
        const auto name = checked_name(descriptor.name);
        const auto direction = detail::io_direction(descriptor.kind);
        if (direction == 0
            || (direction == HAKO_ROBOT_RUNTIME_IO_READ
                && (descriptor.read == nullptr || descriptor.write != nullptr || descriptor.update != nullptr))
            || (direction == HAKO_ROBOT_RUNTIME_IO_WRITE
                && (descriptor.write == nullptr || descriptor.read != nullptr || descriptor.sample != nullptr))) {
            return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "I/O adapter callbacks do not match its kind");
        }
        const auto* type = detail::data_type_registry().find(descriptor.data_type);
        if (type == nullptr) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_FOUND, "I/O adapter data type is not registered");
        }
        if (find_port(handle, descriptor.kind, name) != nullptr) {
            return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "I/O name is already registered for this kind");
        }
        auto io = std::make_unique<HakoRobotRuntimeIo>();
        io->name = name;
        io->kind = descriptor.kind;
        io->data_type = type->id;
        io->data_layout = type->layout;
        io->data_size = type->byte_size;
        io->external = true;
        io->adapter = descriptor;
        if (adapter_size == sizeof(HakoRobotRuntimeIoAdapterV2)) {
            const auto& v2 = *reinterpret_cast<const HakoRobotRuntimeIoAdapterV2*>(adapter);
            if (v2.state_type != nullptr) {
                io->state_type = v2.state_type;
            }
            io->state_version = v2.state_version;
            io->state = v2.state;
            io->state_loaded = v2.state_loaded;
            io->settings = v2.settings;
        }
        io->adapter.name = io->name.c_str();
        if (descriptor.update != nullptr && type->layout == HAKO_ROBOT_RUNTIME_DATA_FIXED) {
            // Reserve both buffers while configuring a fixed-size retained input.
            io->retained_input.reserve(type->byte_size);
            io->staged_input.reserve(type->byte_size);
        }
        result = detail::add_io(handle, std::move(io));
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_command_sink_set(
    HakoRobotRuntimeCommandSink* sink, const HakoRobotRuntimeIo* actuator,
    HakoRobotRuntimeCommandType command_type, double value)
{
    if (sink == nullptr) {
        return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "command sink is required");
    }
    if (sink->status != HAKO_ROBOT_RUNTIME_OK) {
        return fail(sink->status, "command transaction has already failed");
    }
    sink->status = call([&]() -> int32_t {
        return stage_scalar_target(*sink, checked_io(sink->runtime, actuator), command_type, value);
    });
    return sink->status;
}

int32_t hako_robot_runtime_get_io_count(const HakoRobotRuntime* runtime, size_t* count)
{
    return call([&]() -> int32_t {
        const auto& handle = checked_runtime(runtime);
        checked_pointer(count, "I/O count output is required") = handle.io_catalog.size();
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_get_io_at(
    const HakoRobotRuntime* runtime, size_t index, const HakoRobotRuntimeIo** out)
{
    return call([&]() -> int32_t {
        auto& result = checked_pointer(out, "I/O handle output is required");
        result = nullptr;
        const auto& handle = checked_runtime(runtime);
        if (index >= handle.io_catalog.size()) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_FOUND, "I/O index out of range");
        }
        result = handle.io_catalog[index].get();
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_find_io(
    const HakoRobotRuntime* runtime, HakoRobotRuntimeIoKind kind, const char* name,
    const HakoRobotRuntimeIo** out)
{
    return call([&]() -> int32_t {
        auto& result = checked_pointer(out, "I/O handle output is required");
        result = nullptr;
        const auto& handle = checked_runtime(runtime);
        result = find_port(handle, kind, checked_name(name));
        if (result == nullptr) {
            return fail(HAKO_ROBOT_RUNTIME_NOT_FOUND, "unknown I/O name or kind");
        }
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_get_io_info(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeIoInfoV1* out, size_t out_size)
{
    return call([&]() -> int32_t {
        const auto& handle = checked_runtime(runtime);
        const auto& port = checked_io(handle, io);
        if (out_size != sizeof(HakoRobotRuntimeIoInfoV1)) {
            return fail(HAKO_ROBOT_RUNTIME_SIZE_MISMATCH, "I/O info size does not match");
        }
        if (out == nullptr) {
            return fail(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, "I/O info output is required");
        }
        const auto info = detail::describe_io(port);
        std::memcpy(out, &info, sizeof(info));
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_bind_io(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeIoDirection direction, HakoRobotRuntimeDataType expected_type,
    HakoRobotRuntimeDataLayout layout, size_t data_size, const HakoRobotRuntimeTypedIo** out)
{
    return call([&]() -> int32_t {
        auto& result = checked_pointer(out, "typed I/O handle output is required");
        result = nullptr;
        auto& handle = checked_mutable_runtime(runtime);
        auto& port = const_cast<HakoRobotRuntimeIo&>(checked_io(handle, io));
        const auto status = validate_access(port, direction, expected_type);
        if (status != HAKO_ROBOT_RUNTIME_OK) {
            return status;
        }
        if (port.data_layout != layout) {
            return fail(HAKO_ROBOT_RUNTIME_TYPE_MISMATCH, "I/O data layout does not match");
        }
        if (port.data_size != data_size) {
            return fail(HAKO_ROBOT_RUNTIME_SIZE_MISMATCH, "I/O data size does not match");
        }
        port.typed.direction = direction;
        handle.typed_handles.insert(&port.typed);
        result = &port.typed;
        return HAKO_ROBOT_RUNTIME_OK;
    });
}

int32_t hako_robot_runtime_read(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeDataType expected_type, void* out, size_t out_size)
{
    return call([&]() -> int32_t {
        const auto& handle = checked_runtime(runtime);
        size_t actual = 0;
        return transfer_read(handle, checked_io(handle, io), expected_type, out, out_size, actual, true);
    });
}

int32_t hako_robot_runtime_read_raw(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeDataType expected_type, void* out, size_t capacity, size_t* actual_size)
{
    return call([&]() -> int32_t {
        auto& actual = checked_pointer(actual_size, "actual payload size output is required");
        actual = 0;
        const auto& handle = checked_runtime(runtime);
        return transfer_read(handle, checked_io(handle, io), expected_type, out, capacity, actual, false);
    });
}

int32_t hako_robot_runtime_write(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeDataType expected_type, const void* data, size_t data_size)
{
    return call([&]() -> int32_t {
        return transfer_write(checked_mutable_runtime(runtime), io, expected_type, data, data_size, true);
    });
}

int32_t hako_robot_runtime_write_raw(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeDataType expected_type, const void* data, size_t data_size)
{
    return call([&]() -> int32_t {
        return transfer_write(checked_mutable_runtime(runtime), io, expected_type, data, data_size, false);
    });
}

int32_t hako_robot_runtime_read_typed(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeTypedIo* io,
    void* out, size_t out_size)
{
    return call([&]() -> int32_t {
        size_t actual = 0;
        return transfer_typed_read(checked_runtime(runtime), io, out, out_size, actual, true);
    });
}

int32_t hako_robot_runtime_write_typed(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeTypedIo* io,
    const void* data, size_t data_size)
{
    return call([&]() -> int32_t {
        return transfer_typed_write(checked_mutable_runtime(runtime), io, data, data_size, true);
    });
}

int32_t hako_robot_runtime_read_raw_typed(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeTypedIo* io,
    void* out, size_t capacity, size_t* actual_size)
{
    return call([&]() -> int32_t {
        auto& actual = checked_pointer(actual_size, "actual payload size output is required");
        actual = 0;
        return transfer_typed_read(checked_runtime(runtime), io, out, capacity, actual, false);
    });
}

int32_t hako_robot_runtime_write_raw_typed(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeTypedIo* io,
    const void* data, size_t data_size)
{
    return call([&]() -> int32_t {
        return transfer_typed_write(checked_mutable_runtime(runtime), io, data, data_size, false);
    });
}
