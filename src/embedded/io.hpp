#pragma once

#include "hakoniwa/robot_runtime/embedded/io_extension.h"
#include "runtime/runtime_definition.hpp"

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

struct HakoRobotRuntimeTypedIo {
    HakoRobotRuntimeIo* port {nullptr};
    HakoRobotRuntimeIoDirection direction {};
};

/** Private, stable entry in a Runtime's I/O catalog. */
struct HakoRobotRuntimeIo {
    using SensorReader = bool (*)(
        const HakoRobotRuntimeIo&,
        const hakoniwa::robot_runtime::runtime::SensorReading&,
        void*);

    std::string name;
    HakoRobotRuntimeIoKind kind {};
    HakoRobotRuntimeDataType data_type {};
    HakoRobotRuntimeDataLayout data_layout {HAKO_ROBOT_RUNTIME_DATA_FIXED};
    size_t data_size {};
    HakoRobotRuntimeTypedIo typed;
    size_t state_index {};
    HakoRobotRuntimeCommandType command_type {HAKO_ROBOT_RUNTIME_COMMAND_NONE};
    double command_min {};
    double command_max {};
    SensorReader sensor_reader {nullptr};

    bool external {false};
    HakoRobotRuntimeIoAdapterV1 adapter {};
    std::string state_type;
    uint32_t state_version {};
    void (*state)(void*, const HakoRobotRuntimeStateIo*) {};
    void (*state_loaded)(void*) {};
    void (*settings)(void*, const HakoRobotRuntimeSettings*) {};
    std::vector<std::byte> retained_input;
    std::vector<std::byte> staged_input;
    uint64_t input_time_usec {};
    bool has_input {false};

    // Convert compound array elements once per immutable sensor sample.
    // Primitive arrays are borrowed directly from the RobotState snapshot.
    mutable std::weak_ptr<const hakoniwa::robot_runtime::runtime::LidarScanReading> lidar_sample;
    mutable std::vector<HakoRobotRuntimeLidarPointV1> lidar_points;
    mutable std::weak_ptr<const hakoniwa::robot_runtime::runtime::RgbImagesReading> rgb_sample;
    mutable std::vector<HakoRobotRuntimeRgbCameraImageV1> rgb_cameras;

    void clear_views() const noexcept;
};

namespace hakoniwa::robot_runtime::embedded::detail {

[[nodiscard]] std::vector<HakoRobotRuntimeIo> make_io_catalog(
    const runtime::RuntimeDefinition& definition);

[[nodiscard]] HakoRobotRuntimeIoDirection io_direction(HakoRobotRuntimeIoKind kind) noexcept;
[[nodiscard]] HakoRobotRuntimeIoInfoV1 describe_io(const HakoRobotRuntimeIo& io) noexcept;

/** Writes a validated public record, or returns false if the sensor has no sample. */
[[nodiscard]] bool read_io(
    const HakoRobotRuntimeIo& io, const runtime::RobotState& state, void* output);

} // namespace hakoniwa::robot_runtime::embedded::detail
