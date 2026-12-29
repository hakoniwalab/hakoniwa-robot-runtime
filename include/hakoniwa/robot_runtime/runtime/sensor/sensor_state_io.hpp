#pragma once

#include "hakoniwa/robot_runtime/runtime/state/stateful_part.hpp"
#include "hakoniwa/sensor_adapter/sensor_state.hpp"

namespace hakoniwa::robot_runtime::runtime {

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
