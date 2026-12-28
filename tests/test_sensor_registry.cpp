#include "runtime/sensor/sensor_registry.hpp"

#include <iostream>
#include <string>

int main()
{
    for (const unsigned version : {0U, 1U, 2U, 3U}) {
        hakoniwa::sensor_adapter::SensorAdapterImplementation descriptor;
        descriptor.name = "test";
        descriptor.version = version;
        hakoniwa::robot_runtime::runtime::sensor::SensorImplementationRegistry registry;
        std::string error;
        const bool supported = version == 1 || version == 2;
        if (registry.add(&descriptor, &error) != supported
            || registry.find("test") != (supported ? &descriptor : nullptr)
            || (!supported && (error.find("version " + std::to_string(version)) == std::string::npos
                || error.find("1 to 2") == std::string::npos))) {
            std::cerr << "Unexpected result for version " << version << ": " << error << '\n';
            return 1;
        }
    }
    return 0;
}
