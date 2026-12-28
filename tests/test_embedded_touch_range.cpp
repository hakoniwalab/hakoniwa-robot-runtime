#include "hakoniwa/robot_runtime/embedded/io_extension.h"
#include "hakoniwa/robot_runtime/embedded/sensor_implementation.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(reference);

namespace {
namespace fs = std::filesystem;
using json = nlohmann::json;
using Runtime = std::unique_ptr<HakoRobotRuntime, decltype(&hako_robot_runtime_destroy)>;
using Records = std::vector<unsigned char>;

void check(bool ok, const char* condition, int line)
{
    if (!ok) {
        throw std::runtime_error(std::to_string(line) + ": " + condition + " " + hako_robot_runtime_last_error());
    }
}
#define CHECK(condition) check((condition), #condition, __LINE__)

Runtime create(const fs::path& manifest)
{
    HakoRobotRuntime* runtime = nullptr;
    CHECK(hako_robot_runtime_create(manifest.string().c_str(), &runtime) == HAKO_ROBOT_RUNTIME_OK);
    return {runtime, hako_robot_runtime_destroy};
}

void expect_error(const fs::path& manifest, const std::string& detail)
{
    HakoRobotRuntime* runtime = nullptr;
    const auto status = hako_robot_runtime_create(manifest.string().c_str(), &runtime);
    Runtime cleanup(runtime, hako_robot_runtime_destroy);
    const std::string error = hako_robot_runtime_last_error();
    CHECK(status == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT && runtime == nullptr);
    CHECK(error.find("sensor switch") != std::string::npos);
    CHECK(error.find(detail) != std::string::npos);
}

template<class Record>
struct Port {
    HakoRobotRuntime* runtime;
    HakoRobotRuntimeDataType type;
    const HakoRobotRuntimeIo* io {};
    Record value {};

    Port(HakoRobotRuntime* runtime, const char* name, HakoRobotRuntimeDataType type)
        : runtime(runtime), type(type)
    {
        CHECK(hako_robot_runtime_find_io(runtime, HAKO_ROBOT_RUNTIME_IO_SENSOR, name, &io)
            == HAKO_ROBOT_RUNTIME_OK);
    }

    void check_not_ready()
    {
        CHECK(hako_robot_runtime_read(runtime, io, type, &value, sizeof(value))
            == HAKO_ROBOT_RUNTIME_NOT_READY);
    }

    void read(uint64_t time, Records& records)
    {
        CHECK(hako_robot_runtime_read(runtime, io, type, &value, sizeof(value)) == HAKO_ROBOT_RUNTIME_OK);
        CHECK(value.sample_time_usec == time);
        const auto* bytes = reinterpret_cast<const unsigned char*>(&value);
        records.insert(records.end(), bytes, bytes + sizeof(value));
    }
};

void check_mounts(const fs::path& fixture)
{
    // Use a private copy in the CTest build directory.
    const fs::path dir = "touch_range_mounts";
    fs::remove_all(dir);
    CHECK(fs::create_directory(dir));
    for (const auto& file : fs::directory_iterator(fixture)) {
        fs::copy_file(file.path(), dir / file.path().filename());
    }
    auto config = json::parse(std::ifstream(fixture / "sensors.json"));
    auto& sensor = config.at("sensors").at(0);
    const auto reject = [&](const json& mount, const std::string& detail) {
        sensor["mount"] = mount;
        std::ofstream(dir / "sensors.json") << config;
        expect_error(dir / "manifest.json", detail);
    };
    reject({{"mjcf_joint", "missing"}}, "MJCF joint not found: missing");
    reject({{"mjcf_joint", "pivot"}}, "slide joint");
    reject({{"mjcf_touch_sensor", "position"}}, "not a touch sensor");
    reject({{"mjcf_touch_sensor", "missing"}}, "MJCF sensor not found: missing");
    reject(json::object(), "requires mjcf_joint or mjcf_touch_sensor");
    reject({{"mjcf_joint", "travel"}, {"extra", true}}, "unknown key: extra");
    reject({{"mjcf_touch_sensor", "plate_force"}}, "does not provide travel");
    sensor["definition"] = "force.json";
    reject({{"mjcf_joint", "travel"}}, "does not provide force");

    // With only the plate enabled, the touch mount must request mj_forward.
    const auto plate_config = config.at("sensors").at(2);
    config["sensors"] = json::array({plate_config});
    std::ofstream(dir / "sensors.json") << config;
    auto runtime = create(dir / "manifest.json");
    Port<HakoRobotRuntimeTouchV1> plate(runtime.get(), "plate", HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1);
    // Semi-implicit Euler free fall. Contact must be visible on the step
    // that closes the gap, with no one-step lag.
    constexpr double gap = 0.07 - 0.05 - 0.01;
    const auto contact_step = static_cast<uint32_t>(std::ceil(
        (std::sqrt(1 + 8 * gap / (9.81 * 0.001 * 0.001)) - 1) / 2));
    Records records;
    CHECK(hako_robot_runtime_step(runtime.get(), contact_step - 1) == HAKO_ROBOT_RUNTIME_OK);
    plate.read((contact_step - 1) * 1000, records);
    CHECK(plate.value.force_n == 0);
    CHECK(hako_robot_runtime_step(runtime.get(), 1) == HAKO_ROBOT_RUNTIME_OK);
    plate.read(contact_step * 1000, records);
    CHECK(plate.value.force_n > 0);
    runtime.reset();
    fs::remove_all(dir);
}

Records run(HakoRobotRuntime* runtime)
{
    Port<HakoRobotRuntimeTouchV1> button_switch(runtime, "switch", HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1);
    Port<HakoRobotRuntimeJointSensorV1> position(runtime, "position", HAKO_ROBOT_RUNTIME_TYPE_JOINT_SENSOR_V1);
    Port<HakoRobotRuntimeTouchV1> plate(runtime, "plate", HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1);
    Port<HakoRobotRuntimeTouchV1> button(runtime, "button", HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1);
    Port<HakoRobotRuntimeRangeV1> wall(runtime, "wall", HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1);
    Port<HakoRobotRuntimeRangeV1> open(runtime, "open", HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1);
    button_switch.check_not_ready();
    position.check_not_ready();
    plate.check_not_ready();
    button.check_not_ready();
    wall.check_not_ready();
    open.check_not_ready();

    constexpr double press = 0.003;
    constexpr double release = 0.001;
    constexpr double weight = 2.0 * 9.81;
    constexpr double distance = 1.5 - 0.05 - 0.1;
    bool pressed = false;
    bool saw_press = false;
    bool saw_hysteresis = false;
    bool saw_release = false;
    Records records;
    for (uint64_t step = 1; step <= 1000; ++step) {
        CHECK(hako_robot_runtime_step(runtime, 1) == HAKO_ROBOT_RUNTIME_OK);
        const uint64_t time = step * 1000;
        button_switch.read(time, records);
        position.read(time, records);
        plate.read(time, records);
        button.read(time, records);
        wall.read(time, records);
        open.read(time, records);

        const double travel = position.value.position;
        if (step == 1) {
            CHECK(travel == 0 && !button_switch.value.pressed && !plate.value.pressed);
        }
        if (!pressed && travel >= press) {
            pressed = true;
            saw_press = true;
        } else if (pressed && travel < release) {
            pressed = false;
            saw_release = true;
        }
        if (pressed && travel < press && position.value.velocity < 0) {
            saw_hysteresis = true;
        }
        CHECK(button_switch.value.pressed == pressed);
        CHECK(!button_switch.value.has_force && button_switch.value.force_n == 0);
        CHECK(button.value.has_force == 1 && button.value.pressed == (button.value.force_n >= 1));
        CHECK(plate.value.has_force == 1 && plate.value.pressed == (plate.value.force_n >= 1));
        CHECK(wall.value.radiation_type == 0 && wall.value.field_of_view_rad == 0.2);
        CHECK(std::abs(wall.value.range_m - distance) < 1e-9);
        CHECK(open.value.range_m == std::numeric_limits<double>::infinity());
    }
    CHECK(saw_press && saw_hysteresis && saw_release);
    CHECK(plate.value.pressed && std::abs(plate.value.force_n - weight) < 0.01 * weight);
    return records;
}
} // namespace

int main(int argc, char** argv)
{
    try {
        CHECK(argc == 2 || argc == 3);
        const fs::path fixture = argv[1];
        const auto manifest = fixture / "manifest.json";
        const auto* reference = HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(reference)();
        if (argc == 3) {
            // A version 1 descriptor has no touch factory, even if the
            // storage following its last field happens to contain one.
            static auto legacy = *reference;
            legacy.version = 1;
            CHECK(hakoniwa::robot_runtime::embedded::register_sensor_implementation(&legacy)
                == HAKO_ROBOT_RUNTIME_OK);
            expect_error(manifest, "does not provide sensor type \"touch\"");
            return 0;
        }
        CHECK(hakoniwa::robot_runtime::embedded::register_sensor_implementation(reference)
            == HAKO_ROBOT_RUNTIME_OK);
        HakoRobotRuntimeDataType type {};
        CHECK(hako_robot_runtime_find_data_type("hakoniwa.robot_runtime.Touch", 1, &type)
            == HAKO_ROBOT_RUNTIME_OK && type == HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1);
        auto runtime = create(manifest);
        const auto first = run(runtime.get());
        CHECK(hako_robot_runtime_reset(runtime.get(), 0) == HAKO_ROBOT_RUNTIME_OK);
        CHECK(run(runtime.get()) == first);
        runtime = create(manifest);
        CHECK(run(runtime.get()) == first);
        check_mounts(fixture);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
