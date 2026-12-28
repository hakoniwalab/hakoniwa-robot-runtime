#pragma once

#include "hakoniwa/robot_runtime/runtime/publisher/state_publisher.hpp"

#include <memory>
#include <string>
#include <vector>

namespace hakoniwa::robot_runtime::adapters::hakoniwa {

// Starts one shared Endpoint and returns publishers in configuration order.
// Throws std::invalid_argument with the configuration path and reason on failure.
[[nodiscard]] std::vector<std::shared_ptr<runtime::IStatePublisher>>
load_state_publishers(const std::string& config_path);

} // namespace hakoniwa::robot_runtime::adapters::hakoniwa
