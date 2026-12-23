#pragma once

#include "hakoniwa/robot_runtime/embedded/runtime.h"

namespace hakoniwa::sensor_adapter {
struct SensorAdapterImplementation;
}

namespace hakoniwa::robot_runtime::embedded {

/**
 * Register a sensor implementation while composing the host library.
 *
 * This is the existing Sensor Adapter C++ interface. The descriptor and its
 * implementation must outlive the runtimes that use them. The C ABI caller
 * only needs the composed library and the I/O types.
 */
HAKO_ROBOT_RUNTIME_API int32_t register_sensor_implementation(
    const sensor_adapter::SensorAdapterImplementation* descriptor) noexcept;

} // namespace hakoniwa::robot_runtime::embedded
