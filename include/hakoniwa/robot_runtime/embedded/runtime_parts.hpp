#pragma once

#include "runtime.h"
#include "../runtime/controller/controller.hpp"
#include "../runtime/publisher/state_publisher.hpp"

#include <functional>
#include <memory>
#include <vector>

namespace hakoniwa::sensor_adapter {
class IImageRenderer;
}

struct mjModel_;
struct mjData_;
using mjModel = mjModel_;
using mjData = mjData_;

namespace hakoniwa::robot_runtime::embedded {

// Called on the creating thread at most once, when a sensor needs a renderer.
// The renderer borrows the model and data. Release it before the Runtime ends.
using ImageRendererFactory = std::function<std::shared_ptr<sensor_adapter::IImageRenderer>(
    const mjModel* model, mjData* data)>;

struct RuntimeParts {
    std::vector<std::shared_ptr<runtime::ICommandSource>> sources;
    std::vector<std::shared_ptr<runtime::IController>> controllers;
    std::vector<std::shared_ptr<runtime::IStatePublisher>> publishers;
    ImageRendererFactory image_renderer;
};

// Compose from sources with the same feature definitions as the Runtime.
// Empty parts give the same behavior as hako_robot_runtime_create.
// The Runtime shares ownership of the parts and releases them on destruction.
// Added controllers and the C API actuator commands share one command group. One
// step takes at most one command per actuator. If an actuator gets two, neither
// is used: a velocity or effort actuator gets zero, a position actuator keeps
// its present position. A command written through the C API stays in effect in
// every later step, so do not command the same actuator from a controller.
// Calls are synchronous on the calling thread. Serialize access to each handle.
int32_t create(const char* manifest_path, RuntimeParts parts, HakoRobotRuntime** out) noexcept;

// Report a failure while preparing parts through hako_robot_runtime_last_error.
int32_t creation_error(int32_t code, const char* message) noexcept;

} // namespace hakoniwa::robot_runtime::embedded
