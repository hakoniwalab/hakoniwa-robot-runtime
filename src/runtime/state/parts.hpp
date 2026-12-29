#pragma once

#include "hakoniwa/robot_runtime/runtime/state/stateful_part.hpp"

#include <optional>
#include <stdexcept>
#include <utility>

namespace hakoniwa::robot_runtime::runtime::state {

template<class Visit, class Loaded>
void part(const HakoRobotRuntimeStateParts& parts, const char* kind, const char* name,
    const char* type, std::uint32_t version, Visit visit, Loaded loaded)
{
    const auto* io = parts.begin(parts.context, kind, name, type, version);
    if (io != nullptr && (io->abi != HAKO_ROBOT_RUNTIME_STATE_ABI
            || io->struct_size < sizeof(*io) || io->mode != parts.mode
            || !io->value || !io->bytes || !io->refuse)) {
        parts.end(parts.context);
        throw std::invalid_argument("invalid state value callbacks");
    }
    try {
        if (parts.mode == HAKO_ROBOT_RUNTIME_STATE_LOADED) {
            loaded();
        } else if (io != nullptr && version != 0) {
            visit(*io);
        }
    } catch (...) {
        parts.end(parts.context);
        throw;
    }
    parts.end(parts.context);
}

inline void part(const HakoRobotRuntimeStateParts& parts, const char* kind, const char* name,
    IStatefulPart* object)
{
    if (!object) {
        parts.refuse(parts.context, kind, name, "it does not say what it keeps");
        return;
    }
    part(parts, kind, name, object->state_type(), object->state_version(),
        [&](const auto& io) { object->state(io); }, [&] { object->state_loaded(); });
}

template<class T>
bool matches(const HakoRobotRuntimeStateIo& io, const char* name, T expected)
{
    auto field = expected;
    if (value(io, name, field, expected) != static_cast<std::uint64_t>(expected)) {
        refuse(io, std::string(name) + " does not match this Runtime");
        return false;
    }
    return true;
}

template<class T, class Visit>
void optional(const HakoRobotRuntimeStateIo& io, const char* name, std::optional<T>& field, Visit visit)
{
    bool present = field.has_value();
    if (!value(io, name, present)) {
        if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
            field.reset();
        }
        return;
    }
    T item = reads(io) ? T{} : *field;
    visit(item);
    if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
        field = std::move(item);
    }
}

} // namespace hakoniwa::robot_runtime::runtime::state
