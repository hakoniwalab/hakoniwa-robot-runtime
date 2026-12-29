#pragma once

#include "hakoniwa/robot_runtime/runtime/state/stateful_part.hpp"
#include "hakoniwa/sensor_adapter/sensor_state.hpp"

namespace hakoniwa::robot_runtime::runtime {

class SensorSettings final : public sensor_adapter::ISettings {
public:
    explicit SensorSettings(const HakoRobotRuntimeSettings& out) : out_(out) {}

    void integer(const char* name, std::int64_t value) override
    {
        out_.integer(out_.context, name, value);
    }

    void real(const char* name, double value) override
    {
        out_.real(out_.context, name, value);
    }

    void text(const char* name, const std::string& value) override
    {
        out_.text(out_.context, name, value.data(), value.size());
    }

    void count(const char* name, std::size_t value) override
    {
        out_.count(out_.context, name, value);
    }

private:
    const HakoRobotRuntimeSettings& out_;
};

/** Lets the values of a sensor go where those of the other parts go. */
class SensorStateIo final : public sensor_adapter::IStateIo {
public:
    explicit SensorStateIo(const HakoRobotRuntimeStateIo& io) : io_(io) {}

    sensor_adapter::StateMode mode() const noexcept override
    {
        return static_cast<sensor_adapter::StateMode>(io_.mode);
    }

    std::uint64_t value(const char* name, sensor_adapter::StateType type, void* field, std::uint64_t most) override
    {
        if (type == sensor_adapter::StateType::boolean && field) {
            return state::value(io_, name, *static_cast<bool*>(field));
        }
        return io_.value(io_.context, name, static_cast<HakoRobotRuntimeStateType>(type), field, most);
    }

    void bytes(const char* name, void* data, std::size_t size) override
    {
        io_.bytes(io_.context, name, data, size);
    }

    void refuse(const std::string& reason) override { state::refuse(io_, reason); }

private:
    const HakoRobotRuntimeStateIo& io_;
};

} // namespace hakoniwa::robot_runtime::runtime
