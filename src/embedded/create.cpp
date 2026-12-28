#include "hakoniwa/robot_runtime/embedded/runtime_parts.hpp"

int32_t hako_robot_runtime_create(const char* manifest_path, HakoRobotRuntime** out)
{
    return hakoniwa::robot_runtime::embedded::create(manifest_path, {}, out);
}
