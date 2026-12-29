#pragma once

#include "hakoniwa/robot_runtime/runtime/state/stateful_part.hpp"

#include <bit>
#include <charconv>
#include <optional>
#include <stdexcept>
#include <unordered_set>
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

struct Setting {
    enum Kind : std::uint8_t { integer, real, text, count };
    std::string name;
    Kind kind;
    std::uint64_t bits;

    std::string format(std::uint64_t value) const
    {
        if (kind == real) {
            char buffer[64];
            const auto result = std::to_chars(buffer, buffer + sizeof(buffer), std::bit_cast<double>(value));
            return {buffer, result.ptr};
        }
        if (kind == count) {
            return std::to_string(value);
        }
        return std::to_string(std::bit_cast<std::int64_t>(value));
    }
};

inline std::uint64_t hash_bytes(std::string_view bytes, std::uint64_t hash = 14695981039346656037ULL)
{
    for (unsigned char byte : bytes) {
        hash = (hash ^ byte) * 1099511628211ULL;
    }
    return hash;
}

template<class Say>
void settings(const HakoRobotRuntimeStateParts& parts, const char* kind, const char* name, Say say)
{
    if (parts.mode == HAKO_ROBOT_RUNTIME_STATE_LOADED) {
        return;
    }
    const auto id = std::string(kind) + "/" + name;
    part(parts, "settings", id.c_str(), "runtime/settings", 1, [&](const auto& io) {
        std::vector<Setting> fields;
        const HakoRobotRuntimeSettings out {HAKO_ROBOT_RUNTIME_STATE_ABI, sizeof(out), &fields,
            [](void* ctx, const char* key, std::int64_t n) {
                static_cast<std::vector<Setting>*>(ctx)->push_back(
                    {key, Setting::integer, static_cast<std::uint64_t>(n)});
            },
            [](void* ctx, const char* key, double n) {
                static_cast<std::vector<Setting>*>(ctx)->push_back(
                    {key, Setting::real, n == 0 ? 0 : std::bit_cast<std::uint64_t>(n)});
            },
            [](void* ctx, const char* key, const char* data, std::size_t size) {
                static_cast<std::vector<Setting>*>(ctx)->push_back(
                    {key, Setting::text, hash_bytes({data, size})});
            },
            [](void* ctx, const char* key, std::size_t size) {
                static_cast<std::vector<Setting>*>(ctx)->push_back({key, Setting::count, size});
            }};
        say(out);
        std::unordered_set<std::string_view> unique;
        auto names = hash_bytes({});
        for (const auto& field : fields) {
            if (io.mode == HAKO_ROBOT_RUNTIME_STATE_ASK && !unique.insert(field.name).second) {
                refuse(io, "duplicate setting " + field.name);
                return;
            }
            names = hash_bytes({field.name.c_str(), field.name.size() + 1}, names);
            const char tag = field.kind;
            names = hash_bytes({&tag, 1}, names);
        }
        auto scratch = names;
        const auto saved_names = value(io, "names", scratch);
        std::string message;
        std::size_t differences = 0;
        bool changed_count = false;
        for (const auto& field : fields) {
            scratch = field.bits;
            const auto saved = value(io, field.name.c_str(), scratch);
            if (saved == field.bits) {
                continue;
            }
            if (++differences <= 8) {
                if (!message.empty()) {
                    message += "; ";
                }
                message += field.name;
                if (field.kind == Setting::text) {
                    message += " differs";
                } else {
                    message += " was " + field.format(saved) + ", now " + field.format(field.bits);
                }
            }
            if (field.kind == Setting::count) {
                changed_count = true;
                break;
            }
        }
        if (names != saved_names && !changed_count) {
            refuse(io, "the settings have other names");
        } else if (differences) {
            if (differences > 8) {
                message += "; and " + std::to_string(differences - 8) + " more";
            }
            refuse(io, message);
        }
    }, [] {});
}

inline void part(const HakoRobotRuntimeStateParts& parts, const char* kind, const char* name,
    IStatefulPart* object)
{
    if (!object) {
        parts.refuse(parts.context, kind, name, "it does not say what it keeps");
        return;
    }
    settings(parts, kind, name, [&](const auto& out) { object->settings(out); });
    part(parts, kind, name, object->state_type(), object->state_version(),
        [&](const auto& io) { object->state(io); }, [&] { object->state_loaded(); });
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
