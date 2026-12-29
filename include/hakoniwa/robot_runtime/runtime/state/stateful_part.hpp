#pragma once

#include "hakoniwa/robot_runtime/embedded/state.h"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace hakoniwa::robot_runtime::runtime {

/**
 * A command source, controller, publisher, plant or sensor stage that can be
 * saved and restored implements this interface as well (docs/state.md).
 *
 * A part without it is refused by name when the Runtime is to be saved: that
 * a part has no state must be said, with StatelessPart.
 */
class IStatefulPart {
public:
    virtual ~IStatefulPart() = default;

    /** Current inputs a later step can depend on, in a fixed order. */
    virtual void settings(const HakoRobotRuntimeSettings& out) const = 0;
    /** Names the class and its values. */
    [[nodiscard]] virtual const char* state_type() const noexcept = 0;
    /** Goes up with every change of what state() does. 0: the part has no state. */
    [[nodiscard]] virtual std::uint32_t state_version() const noexcept = 0;
    /**
     * Every value that a later call can depend on, in a fixed order. The same
     * function asks, saves, checks and loads. CHECK changes nothing, LOAD only
     * assigns members. Use the returned values, not the members, to decide
     * what comes next.
     */
    virtual void state(const HakoRobotRuntimeStateIo& io) = 0;
    /** All parts have their values: make what follows from this part's own. */
    virtual void state_loaded() {}
};

/** For a part that keeps nothing from one step to the next. */
class StatelessPart : public IStatefulPart {
public:
    [[nodiscard]] const char* state_type() const noexcept final { return "none"; }
    [[nodiscard]] std::uint32_t state_version() const noexcept final { return 0; }
    void state(const HakoRobotRuntimeStateIo&) final {}
};

namespace state {

template<class T>
void setting(const HakoRobotRuntimeSettings& out, const char* name, const T& value)
{
    if constexpr (std::is_integral_v<T> || std::is_enum_v<T>) {
        out.integer(out.context, name, static_cast<std::int64_t>(value));
    } else if constexpr (std::is_floating_point_v<T>) {
        out.real(out.context, name, value);
    } else {
        const std::string_view text(value);
        out.text(out.context, name, text.data(), text.size());
    }
}

/** An optional gives name.present first, then name with the value or T{}. */
template<class T>
void setting(const HakoRobotRuntimeSettings& out, const char* name, const std::optional<T>& value)
{
    setting(out, (std::string(name) + ".present").c_str(), value.has_value());
    setting(out, name, value.value_or(T{}));
}

inline bool reads(const HakoRobotRuntimeStateIo& io) noexcept
{
    return io.mode == HAKO_ROBOT_RUNTIME_STATE_CHECK || io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD;
}

inline void refuse(const HakoRobotRuntimeStateIo& io, const std::string& reason)
{
    io.refuse(io.context, reason.c_str());
}

template<class T>
constexpr HakoRobotRuntimeStateType type_of()
{
    if constexpr (std::is_enum_v<T>) {
        return type_of<std::underlying_type_t<T>>();
    } else if constexpr (std::is_same_v<T, float>) {
        return HAKO_ROBOT_RUNTIME_STATE_F32;
    } else if constexpr (std::is_same_v<T, double>) {
        return HAKO_ROBOT_RUNTIME_STATE_F64;
    } else if constexpr (std::is_unsigned_v<T> && sizeof(T) == 1) {
        return HAKO_ROBOT_RUNTIME_STATE_U8;
    } else if constexpr (std::is_unsigned_v<T> && sizeof(T) == 2) {
        return HAKO_ROBOT_RUNTIME_STATE_U16;
    } else if constexpr (std::is_unsigned_v<T> && sizeof(T) == 4) {
        return HAKO_ROBOT_RUNTIME_STATE_U32;
    } else if constexpr (std::is_unsigned_v<T> && sizeof(T) == 8) {
        return HAKO_ROBOT_RUNTIME_STATE_U64;
    } else if constexpr (std::is_signed_v<T> && sizeof(T) == 4) {
        return HAKO_ROBOT_RUNTIME_STATE_S32;
    } else {
        static_assert(std::is_signed_v<T> && sizeof(T) == 8, "a state value is a number, a bool or an enum");
        return HAKO_ROBOT_RUNTIME_STATE_S64;
    }
}

/** One value: a number, a bool or an enum. Returns what io.value returns. */
template<class T>
std::uint64_t value(
    const HakoRobotRuntimeStateIo& io, const char* name, T& field, std::uint64_t most = UINT64_MAX)
{
    if constexpr (std::is_same_v<T, bool>) {
        auto byte = static_cast<std::uint8_t>(field);
        const auto result = io.value(io.context, name, HAKO_ROBOT_RUNTIME_STATE_BOOL, &byte, 1);
        if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
            field = byte != 0;
        }
        return result;
    } else {
        return io.value(io.context, name, type_of<T>(), &field, most);
    }
}

/** A list of at most `most` numbers. Returns its length. */
template<class T>
std::size_t list(
    const HakoRobotRuntimeStateIo& io, const char* name, std::vector<T>& field, std::uint64_t most)
{
    static_assert((std::is_arithmetic_v<T> && !std::is_same_v<T, bool>) || std::is_same_v<T, std::byte>);
    std::uint64_t size = field.size();
    size = io.value(io.context, name, HAKO_ROBOT_RUNTIME_STATE_U64, &size, most);
    if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
        field.resize(size);
    }
    io.bytes(io.context, name,
        io.mode == HAKO_ROBOT_RUNTIME_STATE_CHECK ? nullptr : static_cast<void*>(field.data()),
        size * sizeof(T));
    return size;
}

/** Text of at most `most` bytes. Returns the saved text on CHECK and LOAD. */
inline std::string text(
    const HakoRobotRuntimeStateIo& io, const char* name, std::string& field, std::uint64_t most)
{
    std::uint64_t size = field.size();
    size = io.value(io.context, name, HAKO_ROBOT_RUNTIME_STATE_U64, &size, most);
    std::string content = reads(io) ? std::string(size, '\0') : field;
    for (char& c : content) {
        auto byte = static_cast<std::uint8_t>(c);
        c = static_cast<char>(io.value(io.context, name, HAKO_ROBOT_RUNTIME_STATE_U8, &byte, UINT8_MAX));
    }
    if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
        field = content;
    }
    return content;
}

/** Saves a number that must be the same when restoring. False: it was refused. */
template<class T>
bool matches(const HakoRobotRuntimeStateIo& io, const char* name, T expected)
{
    auto field = expected;
    if (value(io, name, field, expected) != static_cast<std::uint64_t>(expected)) {
        refuse(io, std::string(name) + " does not match");
        return false;
    }
    return true;
}

} // namespace state
} // namespace hakoniwa::robot_runtime::runtime
