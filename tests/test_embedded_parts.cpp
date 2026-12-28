#include "hakoniwa/robot_runtime/embedded/runtime_parts.hpp"
#include "hakoniwa/robot_runtime/embedded/sensor_implementation.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

#include <mujoco/mujoco.h>

#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

namespace fs = std::filesystem;
namespace rr = hakoniwa::robot_runtime::runtime;
namespace embedded = hakoniwa::robot_runtime::embedded;
namespace sa = hakoniwa::sensor_adapter;
using Handle = std::unique_ptr<HakoRobotRuntime, decltype(&hako_robot_runtime_destroy)>;

void check(bool success, const char* message)
{
    if (!success) {
        throw std::runtime_error(std::string(message) + " " + hako_robot_runtime_last_error());
    }
}

const HakoRobotRuntimeIo* port(HakoRobotRuntime* handle, uint32_t kind, const char* name)
{
    const HakoRobotRuntimeIo* io = nullptr;
    check(hako_robot_runtime_find_io(handle, kind, name, &io) == 0, name);
    return io;
}

void command(HakoRobotRuntime* handle, const char* name, double velocity = 3.0)
{
    const HakoRobotRuntimeActuatorCommandV1 value{HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, velocity};
    const auto io = port(handle, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND, name);
    check(hako_robot_runtime_write(handle, io, 1, &value, sizeof(value)) == 0, name);
}

template<class T>
T read(HakoRobotRuntime* handle, uint32_t kind, const char* name, uint32_t type)
{
    T value{};
    check(hako_robot_runtime_read(handle, port(handle, kind, name), type, &value, sizeof(value)) == 0, name);
    return value;
}

HakoRobotRuntimeActuatorStateV1 wheel(HakoRobotRuntime* handle, const char* name)
{
    return read<HakoRobotRuntimeActuatorStateV1>(handle, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE,
        name, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1);
}

void compare_empty(const fs::path& manifest)
{
    HakoRobotRuntime* raw = nullptr;
    check(hako_robot_runtime_create(manifest.c_str(), &raw) == 0, "C create");
    Handle standard(raw, hako_robot_runtime_destroy);
    check(embedded::create(manifest.c_str(), {}, &raw) == 0, "empty parts");
    Handle empty(raw, hako_robot_runtime_destroy);
    for (auto* handle : {standard.get(), empty.get()}) {
        command(handle, "left");
        check(hako_robot_runtime_step(handle, 10) == 0, "step");
    }
    for (const auto* name : {"left", "right"}) {
        const auto a = wheel(standard.get(), name);
        const auto b = wheel(empty.get(), name);
        check(std::memcmp(&a, &b, sizeof(a)) == 0, name);
    }
    const auto body = [](HakoRobotRuntime* handle) {
        return read<HakoRobotRuntimeBodyStateV1>(handle, HAKO_ROBOT_RUNTIME_IO_BODY_STATE,
            "body/base", HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1);
    };
    const auto a = body(standard.get());
    const auto b = body(empty.get());
    check(std::memcmp(&a, &b, sizeof(a)) == 0, "body state");
}

struct Trace {
    std::string calls;
    std::string destroyed;
    double published_velocity{};
};

struct Input final : rr::IControllerInput {
    rr::ControllerInputMetadata sample{"source", 1, 0, {}};
    const rr::ControllerInputMetadata& metadata() const noexcept override { return sample; }
    std::string_view type_name() const noexcept override { return "test"; }
};

struct Source final : rr::ICommandSource {
    explicit Source(Trace& trace) : trace(trace) {}
    ~Source() override { trace.destroyed += 's'; }
    std::string_view id() const noexcept override { return "source"; }
    void reset() noexcept override {}
    rr::CommandSourcePollResult poll(const rr::RuntimeStepContext& context) override
    {
        if (trace.calls.empty()) {
            check(context.simulation_time_usec == 0, "source time");
        }
        trace.calls += 's';
        auto input = std::make_shared<Input>();
        input->sample.created_at_usec = context.simulation_time_usec;
        return {input, {"source", rr::ComponentState::Ready, {}}};
    }
    Trace& trace;
};

struct Controller final : rr::IController {
    explicit Controller(Trace& trace) : trace(trace) {}
    ~Controller() override { trace.destroyed += 'c'; }
    std::string_view id() const noexcept override { return "controller"; }
    std::string_view source_id() const noexcept override { return "source"; }
    bool accepts(const rr::IControllerInput& input) const noexcept override
    {
        return input.type_name() == "test";
    }
    void reset(const rr::RobotState&) override {}
    rr::ControllerOutput update(std::shared_ptr<const rr::IControllerInput> input,
        const rr::RobotState& state, const rr::RuntimeStepContext& context) override
    {
        check(input && input->metadata().created_at_usec == context.simulation_time_usec
            && state.sample_time_usec == context.simulation_time_usec, "controller input");
        trace.calls += 'c';
        return {"controller", {"controller", rr::ComponentState::Ready, {}},
            {{"left", rr::ActuatorCommandType::Velocity, 3.0, "source", context.simulation_time_usec, {}}}};
    }
    Trace& trace;
};

struct Publisher final : rr::IStatePublisher {
    explicit Publisher(Trace& trace) : trace(trace) {}
    ~Publisher() override { trace.destroyed += 'p'; }
    std::string_view id() const noexcept override { return "publisher"; }
    void reset() noexcept override {}
    rr::ComponentStatus publish(const rr::RobotState& state, const rr::RuntimeStepContext& context) noexcept override
    {
        if (state.sample_time_usec == 1000 && context.simulation_time_usec == 1000) {
            trace.calls += 'p';
            trace.published_velocity = state.actuators.front().velocity_rad_per_sec;
        }
        return {"publisher", rr::ComponentState::Ready, {}};
    }
    Trace& trace;
};

embedded::RuntimeParts parts(Trace& trace)
{
    return {{std::make_shared<Source>(trace)}, {std::make_shared<Controller>(trace)},
        {std::make_shared<Publisher>(trace)}, {}};
}

void test_step(const fs::path& manifest)
{
    Trace trace;
    HakoRobotRuntime* raw = nullptr;
    auto composition = parts(trace);
    composition.image_renderer = [](const mjModel*, mjData*) -> std::shared_ptr<sa::IImageRenderer> {
        throw std::runtime_error("renderer requested without sensors");
    };
    check(embedded::create(manifest.c_str(), std::move(composition), &raw) == 0, "parts create");
    Handle handle(raw, hako_robot_runtime_destroy);
    check(trace.destroyed.empty(), "premature part release");
    command(raw, "right");
    check(hako_robot_runtime_step(raw, 1) == 0, "parts step");
    check(trace.calls == "scp", "source, controller, publisher order");
    const auto left = wheel(raw, "left");
    const auto right = wheel(raw, "right");
    check(left.velocity_rad_per_sec > 0 && left.velocity_rad_per_sec == trace.published_velocity
        && right.velocity_rad_per_sec == left.velocity_rad_per_sec, "shared step commands");
    handle.reset();
    check(trace.destroyed == "pcs", "part destruction order");
}

void test_same_actuator(const fs::path& manifest)
{
    Trace trace;
    HakoRobotRuntime* raw = nullptr;
    check(embedded::create(manifest.c_str(), parts(trace), &raw) == 0, "parts create");
    Handle handle(raw, hako_robot_runtime_destroy);
    check(hako_robot_runtime_create(manifest.c_str(), &raw) == 0, "reference create");
    Handle reference(raw, hako_robot_runtime_destroy);

    command(reference.get(), "left");
    for (auto* runtime : {handle.get(), reference.get()}) {
        check(hako_robot_runtime_step(runtime, 1) == 0, "first step");
    }
    check(wheel(handle.get(), "left").velocity_rad_per_sec > 0, "controller velocity");

    command(handle.get(), "left");
    command(reference.get(), "left", 0.0);
    for (int i = 0; i < 2; ++i) {
        for (auto* runtime : {handle.get(), reference.get()}) {
            check(hako_robot_runtime_step(runtime, 1) == 0, "same actuator step");
        }
        const auto actual = wheel(handle.get(), "left");
        const auto expected = wheel(reference.get(), "left");
        check(std::memcmp(&actual, &expected, sizeof(actual)) == 0, "same actuator zero velocity command");
    }
}

void test_nulls(const fs::path& manifest)
{
    const auto reject = [&](embedded::RuntimeParts composition, const char* name) {
        HakoRobotRuntime* raw = nullptr;
        check(embedded::create(manifest.c_str(), std::move(composition), &raw)
            == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT && !raw, name);
        check(std::strstr(hako_robot_runtime_last_error(), name) != nullptr, name);
    };
    embedded::RuntimeParts composition;
    composition.sources.push_back(nullptr);
    reject(std::move(composition), "command source");
    composition = {};
    composition.controllers.push_back(nullptr);
    reject(std::move(composition), "controller");
    composition = {};
    composition.publishers.push_back(nullptr);
    reject(std::move(composition), "state publisher");
}

// Observe MuJoCo's frees without dereferencing a possibly destroyed plant.
const mjModel* model = nullptr;
mjData* data = nullptr;
std::string lifetime;
int factory_calls = 0;
int cameras = 0;
sa::IImageRenderer* shared_renderer = nullptr;

void* allocate(size_t size)
{
    void* memory = nullptr;
    if (posix_memalign(&memory, 64, size) != 0) {
        return nullptr;
    }
    return memory;
}

void release(void* memory)
{
    if (memory == data) {
        lifetime += 'd';
        data = nullptr;
    }
    if (memory == model) {
        lifetime += 'm';
        model = nullptr;
    }
    std::free(memory);
}

struct Renderer final : sa::IImageRenderer {
    ~Renderer() override { lifetime += 'r'; }
    bool render(const sa::RenderRequest*, size_t, sa::RenderStatus*) override { return true; }
    sa::ImageRendererCapabilities capabilities() const override { return {}; }
};

struct Camera final : sa::IRgbCameraSensorAdapter {
    bool reset(std::string&) override { return true; }
    const std::vector<sa::LogColumn>& log_columns() const override
    {
        static const std::vector<sa::LogColumn> columns;
        return columns;
    }
    void log_values(std::vector<double>&) const override {}
    bool step(const sa::SensorPoseTruth&, sa::RgbImages&, std::string&) override { return true; }
    sa::RgbCameraAdapterCapabilities capabilities() const override { return {}; }
};

std::unique_ptr<sa::IRgbCameraSensorAdapter> camera(const sa::RgbCameraAdapterSetup& setup, std::string& error)
{
    check(setup.renderer == shared_renderer, "shared renderer");
    ++cameras;
    if (setup.sensor_name == "broken") {
        error = "camera construction failed";
        return nullptr;
    }
    return std::make_unique<Camera>();
}

fs::path camera_fixture(const fs::path& fixture, const fs::path& work, const char* second)
{
    fs::create_directories(work);
    for (const auto* file : {"model.xml", "runtime.json", "left.json", "right.json"}) {
        fs::copy_file(fixture / file, work / file, fs::copy_options::overwrite_existing);
    }
    std::ofstream(work / "manifest.json") << R"({
        "schema_version":1, "name":"cameras", "model":"model.xml", "runtime_config":"runtime.json",
        "components":[
            {"id":"left","kind":"actuator","type":"joint_velocity_actuator","config":"left.json"},
            {"id":"right","kind":"actuator","type":"joint_velocity_actuator","config":"right.json"},
            {"id":"sensors","kind":"sensor","type":"sensor_instances","config":"sensors.json"}
        ]
    })";
    std::ofstream(work / "camera.json") << R"({"type":"rgb_camera","update_rate":50})";
    std::ofstream(work / "sensors.json") << R"({"schema_version":1,"sensors":[
        {"name":"front","type":"rgb_camera","implementation":"hakoniwa",
         "mount":{"mjcf_body":"base"},"definition":"camera.json"},
        {"name":")" << second << R"(","type":"rgb_camera","implementation":"hakoniwa",
         "mount":{"mjcf_body":"base"},"definition":"camera.json"}]})";
    return work / "manifest.json";
}

void test_cameras(const fs::path& fixture, const fs::path& work)
{
    static sa::SensorAdapterImplementation implementation;
    implementation.name = "hakoniwa";
    implementation.create_rgb_camera = camera;
    check(embedded::register_sensor_implementation(&implementation) == 0, "register camera");
    mju_user_malloc = allocate;
    mju_user_free = release;
    for (const bool fail : {false, true}) {
        const auto manifest = camera_fixture(fixture, work, fail ? "broken" : "rear");
        Trace trace;
        auto composition = parts(trace);
        composition.image_renderer = [](const mjModel* m, mjData* d) {
            ++factory_calls;
            model = m;
            data = d;
            check(model && data && model->nu == 2, "plant model and data");
            auto renderer = std::make_shared<Renderer>();
            shared_renderer = renderer.get();
            return renderer;
        };
        lifetime.clear();
        factory_calls = 0;
        cameras = 0;
        HakoRobotRuntime* raw = nullptr;
        const auto result = embedded::create(manifest.c_str(), std::move(composition), &raw);
        check(factory_calls == 1 && cameras == 2, "one renderer for two cameras");
        if (fail) {
            check(result == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT && !raw
                && std::strstr(hako_robot_runtime_last_error(), "camera construction failed"), "partial create");
        } else {
            check(result == 0 && raw && lifetime.empty(), "camera create");
            check(hako_robot_runtime_step(raw, 1) == 0 && data->time == 0.001, "live plant data");
            hako_robot_runtime_destroy(raw);
        }
        check(lifetime == "rdm", "renderer before data and model");
        check(trace.destroyed == "pcs", "parts released");
    }
    mju_user_free = nullptr;
    mju_user_malloc = nullptr;
    embedded::RuntimeParts composition;
    composition.image_renderer = [](const mjModel*, mjData*) { return nullptr; };
    HakoRobotRuntime* raw = nullptr;
    check(embedded::create((work / "manifest.json").c_str(), std::move(composition), &raw)
        == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT && !raw
        && std::strstr(hako_robot_runtime_last_error(), "the world provides no image renderer"), "null renderer");
}

} // namespace

int main(int argc, char** argv)
{
    if (argc != 3) {
        return 1;
    }
    try {
        const auto manifest = fs::path(argv[1]) / "manifest.json";
        compare_empty(manifest);
        test_step(manifest);
        test_same_actuator(manifest);
        test_nulls(manifest);
        test_cameras(argv[1], argv[2]);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
