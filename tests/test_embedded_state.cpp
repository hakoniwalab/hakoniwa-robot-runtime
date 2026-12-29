#include "embedded/runtime_internal.hpp"
#include "runtime/state/parts.hpp"
#include "hakoniwa/robot_runtime/embedded/runtime_parts.hpp"
#include "hakoniwa/robot_runtime/embedded/sensor_implementation.hpp"
#include "hakoniwa/robot_runtime/adapters/physics/mujoco/mujoco_actuator_plant.hpp"
#include "hakoniwa/robot_runtime/adapters/physics/mujoco/mujoco_state.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

#include <mujoco/mujoco.h>
#include <mujoco/mjxmacro.h>

#include <array>
#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>
#include <unistd.h>

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(reference);

namespace {

namespace fs = std::filesystem;
namespace rr = hakoniwa::robot_runtime::runtime;
namespace embedded = hakoniwa::robot_runtime::embedded;
namespace mj = hakoniwa::robot_runtime::adapters::mujoco;

void check(bool ok, const char* message, int line)
{
    if (!ok) {
        throw std::runtime_error(std::to_string(line) + " " + message + " " + hako_robot_runtime_last_error());
    }
}
#define CHECK(condition) check((condition), #condition, __LINE__)

using Bytes = std::vector<unsigned char>;
using Order = std::vector<std::string>;

void append(Bytes& bytes, const void* data, std::size_t size)
{
    if (size) {
        const auto* begin = static_cast<const unsigned char*>(data);
        bytes.insert(bytes.end(), begin, begin + size);
    }
}

template<class T>
void append_array(Bytes& bytes, const T* data, std::size_t count)
{
    append(bytes, data, count * sizeof(T));
    if constexpr (std::is_same_v<T, mjContact>) {
        // The end of a contact is padding, which nothing sets.
        constexpr auto end = offsetof(mjContact, efc_address) + sizeof(int);
        for (std::size_t i = 0; i < count; ++i) {
            std::fill_n(bytes.end() - (count - i) * sizeof(T) + end, sizeof(T) - end, 0);
        }
    }
}

struct File {
    Bytes bytes;
    Order order;
    std::vector<std::string> errors;
    std::size_t cursor {};
    std::size_t contact_offset {};
    std::size_t input_offset {};
    bool active {};
    HakoRobotRuntimeStateIo io {};
    bool invalid_io {};
    bool skip_settings {};
    std::map<std::string, std::size_t> settings_sizes;
    std::size_t settings_start {};

    bool reading() const
    {
        return io.mode == HAKO_ROBOT_RUNTIME_STATE_CHECK || io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD;
    }

    bool transfer(const char* name, void* data, std::size_t size)
    {
        if (io.mode == HAKO_ROBOT_RUNTIME_STATE_SAVE) {
            append(bytes, data, size);
        }
        if (reading()) {
            if (size > bytes.size() - cursor) {
                errors.emplace_back(std::string(name) + " is truncated");
                return false;
            }
            if (data) {
                std::memcpy(data, bytes.data() + cursor, size);
            }
            cursor += size;
        }
        return true;
    }

    std::uint64_t value(const char* name, HakoRobotRuntimeStateType type, void* field, std::uint64_t most)
    {
        constexpr std::size_t sizes[] {1, 2, 4, 8, 4, 8, 4, 8, 1};
        const auto size = sizes[type];
        std::uint64_t bits {};
        if (reading()) {
            if (!transfer(name, &bits, size)) {
                return 0;
            }
        } else {
            std::memcpy(&bits, field, size);
            transfer(name, field, size);
            if (std::strcmp(name, "contact") == 0) {
                contact_offset = bytes.size() - size;
            }
            if (std::strcmp(name, "retained_input") == 0) {
                input_offset = bytes.size() - size;
            }
        }
        if (type == HAKO_ROBOT_RUNTIME_STATE_F32 || type == HAKO_ROBOT_RUNTIME_STATE_F64) {
            bits = 0;
        }
        if (type != HAKO_ROBOT_RUNTIME_STATE_S32 && type != HAKO_ROBOT_RUNTIME_STATE_S64 && bits > most) {
            errors.emplace_back(std::string(name) + " is too large");
            return 0;
        }
        if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD && field) {
            std::memcpy(field, bytes.data() + cursor - size, size);
        }
        return bits;
    }

    int32_t visit(HakoRobotRuntime* runtime, HakoRobotRuntimeStateMode mode)
    {
        cursor = 0;
        errors.clear();
        order.clear();
        if (mode == HAKO_ROBOT_RUNTIME_STATE_SAVE) {
            bytes.clear();
        }
        io = {HAKO_ROBOT_RUNTIME_STATE_ABI, sizeof(io), mode, this,
            [](void* ctx, const char* name, HakoRobotRuntimeStateType type, void* field, uint64_t most) {
                return static_cast<File*>(ctx)->value(name, type, field, most);
            },
            [](void* ctx, const char* name, void* data, uint64_t size) {
                auto& self = *static_cast<File*>(ctx);
                self.transfer(name, self.reading() && self.io.mode == HAKO_ROBOT_RUNTIME_STATE_CHECK
                    ? nullptr : data, size);
            },
            [](void* ctx, const char* reason) {
                auto& self = *static_cast<File*>(ctx);
                self.errors.emplace_back(self.order.back() + " " + reason);
            }};
        HakoRobotRuntimeStateParts parts {HAKO_ROBOT_RUNTIME_STATE_ABI, sizeof(parts), mode, this,
            [](void* ctx, const char* kind, const char* name, const char* type, uint32_t version)
                -> const HakoRobotRuntimeStateIo* {
                auto& self = *static_cast<File*>(ctx);
                CHECK(!self.active);
                self.active = true;
                self.order.emplace_back(std::string(kind) + ":" + name);
                const std::string id = self.order.back() + ":" + type + ":" + std::to_string(version);
                if (self.reading()) {
                    std::string saved(id.size(), '\0');
                    if (!self.transfer("part", saved.data(), saved.size()) || saved != id) {
                        self.errors.emplace_back("different part " + id);
                        return nullptr;
                    }
                } else {
                    self.transfer("part", const_cast<char*>(id.data()), id.size());
                }
                if (std::strcmp(kind, "settings") == 0) {
                    self.settings_start = self.reading() ? self.cursor : self.bytes.size();
                    if (self.skip_settings && self.reading()) {
                        self.cursor += self.settings_sizes.at(name);
                        return nullptr;
                    }
                }
                return self.io.mode == HAKO_ROBOT_RUNTIME_STATE_LOADED ? nullptr : &self.io;
            },
            [](void* ctx) {
                auto& self = *static_cast<File*>(ctx);
                CHECK(self.active);
                if (self.order.back().starts_with("settings:")) {
                    const auto name = self.order.back().substr(9);
                    if (self.io.mode == HAKO_ROBOT_RUNTIME_STATE_SAVE) {
                        self.settings_sizes[name] = self.bytes.size() - self.settings_start;
                    } else if (self.reading() && self.settings_sizes.contains(name)) {
                        self.cursor = self.settings_start + self.settings_sizes.at(name);
                    }
                }
                self.active = false;
            },
            [](void* ctx, const char* kind, const char* name, const char* reason) {
                static_cast<File*>(ctx)->errors.emplace_back(std::string(kind) + ":" + name + " " + reason);
            }};
        if (invalid_io) {
            io.struct_size = sizeof(io) - 1;
        }
        const auto status = hako_robot_runtime_state(runtime, &parts);
        CHECK(!active);
        if (reading() && cursor != bytes.size()) {
            errors.emplace_back("unused bytes");
        }
        return status;
    }

    void require(HakoRobotRuntime* runtime, HakoRobotRuntimeStateMode mode)
    {
        CHECK(visit(runtime, mode) == 0);
        if (!errors.empty()) {
            throw std::runtime_error(errors.front());
        }
        const Order state_order {"physics:", "runtime:", "source:shared", "controller:drive",
            "publisher:output", "port:5/input", "sensors:", "sensor:touch", "sensor:distance",
            "noise:distance", "sensor:scan"};
        Order expected;
        for (const auto& id : state_order) {
            if (mode != HAKO_ROBOT_RUNTIME_STATE_LOADED && !id.starts_with("noise:")) {
                auto key = "settings:" + id;
                key[key.find(':', 9)] = '/';
                expected.push_back(key);
            }
            expected.push_back(id);
        }
        CHECK(order == expected);
    }
};

struct Shared final : rr::ICommandSource, rr::IStatePublisher, rr::StatelessPart {
    void settings(const HakoRobotRuntimeSettings&) const override {}
    std::string_view id() const noexcept override { return "shared"; }
    void reset() noexcept override {}
    rr::CommandSourcePollResult poll(const rr::RuntimeStepContext&) override
    {
        return {{}, {"shared", rr::ComponentState::WaitingForInput, {}}};
    }
    rr::ComponentStatus publish(const rr::RobotState&, const rr::RuntimeStepContext&) noexcept override
    {
        return {"shared", rr::ComponentState::Ready, {}};
    }
};

struct Output : rr::IStatePublisher {
    std::string_view id() const noexcept override { return "output"; }
    void reset() noexcept override {}
    rr::ComponentStatus publish(const rr::RobotState&, const rr::RuntimeStepContext&) noexcept override
    {
        return {"output", rr::ComponentState::Ready, {}};
    }
};
struct StatelessOutput final : Output, rr::StatelessPart {
    int interval {2};
    void settings(const HakoRobotRuntimeSettings& out) const override
    {
        rr::state::setting(out, "interval", interval);
    }
};

struct Drive final : rr::IController, rr::IStatefulPart {
    std::uint64_t ticks {};
    double gain {0.1};
    int terms {};
    int offset {};
    bool duplicate {};
    void settings(const HakoRobotRuntimeSettings& out) const override
    {
        rr::state::setting(out, "gain", gain);
        if (duplicate) {
            rr::state::setting(out, "gain", gain);
        }
        out.count(out.context, "terms", terms);
        for (int i = 0; i < terms; ++i) {
            rr::state::setting(out, ("terms." + std::to_string(i)).c_str(), i + offset);
        }
    }
    std::string_view id() const noexcept override { return "drive"; }
    std::string_view source_id() const noexcept override { return {}; }
    bool accepts(const rr::IControllerInput&) const noexcept override { return false; }
    void reset(const rr::RobotState&) override { ticks = 0; }
    const char* state_type() const noexcept override { return "test/drive"; }
    std::uint32_t state_version() const noexcept override { return 1; }
    void state(const HakoRobotRuntimeStateIo& io) override { rr::state::value(io, "ticks", ticks); }
    rr::ControllerOutput update(std::shared_ptr<const rr::IControllerInput>,
        const rr::RobotState& state, const rr::RuntimeStepContext& context) override
    {
        rr::ControllerOutput out {"drive", {"drive", rr::ComponentState::Ready, {}}, {}};
        // Made from the restored physics.
        ticks += state.mirror_contacts.size();
        if (++ticks % 29 == 1) {
            out.operations.surface_frictions.push_back(
                {{"floor"}, 0.1 + (ticks % 7) * gain, context.simulation_time_usec});
        }
        return out;
    }
};

struct Input {
    const HakoRobotRuntimeIo* actuator {};
    std::uint64_t updates {};
    bool fail_loaded {};
    bool loaded {};
    double scale {1};
    static void settings(void* context, const HakoRobotRuntimeSettings* out)
    {
        rr::state::setting(*out, "scale", static_cast<Input*>(context)->scale);
    }
    static int32_t write(void* context, const HakoRobotRuntime* runtime, const void* data,
        size_t size, uint64_t time, HakoRobotRuntimeCommandSink* sink)
    {
        auto& self = *static_cast<Input*>(context);
        CHECK(size == sizeof(double));
        double target;
        std::memcpy(&target, data, size);
        std::uint64_t now, step;
        CHECK(hako_robot_runtime_get_time(runtime, &now, &step) == 0);
        target *= self.scale;
        target += static_cast<double>((now - time) / step % 11 + self.updates++ % 3) * 0.0001;
        return hako_robot_runtime_command_sink_set(sink, self.actuator, HAKO_ROBOT_RUNTIME_COMMAND_EFFORT, target);
    }

    static void state(void* context, const HakoRobotRuntimeStateIo* io)
    {
        rr::state::value(*io, "updates", static_cast<Input*>(context)->updates);
    }

    static void state_loaded(void* context)
    {
        auto& input = *static_cast<Input*>(context);
        if (input.fail_loaded) {
            throw std::runtime_error("input restore failed");
        }
        input.loaded = true;
    }
};

void fixtures(const fs::path& root)
{
    fs::create_directories(root);
    std::ofstream(root / "model.xml") << R"(<mujoco>
  <option timestep="0.001" integrator="implicitfast"><flag sleep="enable"/></option>
  <worldbody>
    <geom name="floor" type="plane" size="5 5 .1"/>
    <geom type="box" pos="1.5 0 .2" size=".05 .4 .4"/>
    <body name="wheel" pos="0 0 .095">
      <joint name="hinge" axis="0 1 0" damping=".1"/>
      <geom type="sphere" size=".1" mass="1"/>
      <site name="pad" type="sphere" size=".11"/>
    </body>
    <body name="sleeper" pos="0 1 .1" sleep="init">
      <freejoint name="free"/><geom type="box" size=".1 .1 .1" mass="1"/>
    </body>
    <body name="carrier" pos="0 3 .1">
      <freejoint name="carrier_free"/><geom type="box" size=".2 .2 .1" mass="1"/>
    </body>
    <body name="cargo" pos="0 3 .26">
      <freejoint name="cargo_free"/><geom type="box" size=".05 .05 .05" mass=".1"/>
    </body>
  </worldbody>
  <actuator><motor name="motor" joint="hinge"/></actuator>
  <sensor><touch name="force" site="pad"/></sensor>
</mujoco>)";
    std::ofstream(root / "motor.json") << R"({"spec":{"joint_name":"hinge","type":"torque",
        "limit":{"effort":1}},"mjcf_binding":{"actuator_name":"motor"}})";
    std::ofstream(root / "touch.json") << R"({"type":"touch","update_rate":250,
        "measure":"force","threshold":{"press":1,"release":0.5}})";
    std::ofstream(root / "range.json") << R"({"type":"rangefinder","update_rate":200,
        "range":{"min":0.01,"max":5},"accuracy":[{"range":{"min":0,"max":5},"stddev":0.01}]})";
    std::ofstream(root / "scan.json") << R"({"type":"lidar","update_rate":125,"scan_mode":"instant",
        "scan":{"horizontal":{"samples":5,"min_angle":-0.1,"max_angle":0.1}},
        "range":{"min":0.01,"max":5}})";
}

struct Simulation {
    Input input;
    std::shared_ptr<mj::MujocoActuatorPlant> plant;
    std::unique_ptr<HakoRobotRuntime> handle;
    const HakoRobotRuntimeIo* port {};

    std::shared_ptr<Drive> drive = std::make_shared<Drive>();
    std::shared_ptr<StatelessOutput> output = std::make_shared<StatelessOutput>();

    explicit Simulation(const fs::path& root, bool unsupported = false, const std::string& change = {})
    {
        rr::RuntimeDefinition def;
        def.model_path = (root / "model.xml").string();
        rr::RuntimeActuatorConfig motor;
        motor.component_id = "motor";
        motor.config_path = (root / "motor.json").string();
        motor.joint_name = "hinge";
        motor.mujoco_actuator_name = "motor";
        motor.command_type = rr::ActuatorCommandType::Effort;
        motor.limits = {-1, 1};
        def.actuators.push_back(motor);
        def.geom_frictions.push_back({.geoms = {"floor"}});
        rr::RuntimeMultiDofStateOutputConfig body;
        body.component_id = "body";
        body.bodies.push_back({.state_id = "body/sleeper", .mjcf_freejoint = "free"});
        def.multi_dof_state_outputs.push_back(body);
        rr::RuntimeMirrorBodyConfig cargo;
        cargo.mirror_id = "cargo";
        cargo.mjcf_freejoint = "cargo_free";
        cargo.contact_bodies.push_back({"carrier", "carrier_free"});
        def.mirror_bodies.push_back(cargo);
        def.sensors.push_back({.name = "touch", .type = "touch",
            .implementation = unsupported ? "unregistered" : "reference",
            .definition_path = (root / "touch.json").string(), .mjcf_touch_sensor = "force"});
        def.sensors.push_back({.name = "distance", .type = "rangefinder", .implementation = "reference",
            .definition_path = (root / "range.json").string(), .mjcf_body = "wheel",
            .position_m = {0.12, 0, 0}});
        def.sensors.push_back({.name = "scan", .type = "lidar", .implementation = "reference",
            .definition_path = (root / "scan.json").string(), .mjcf_body = "wheel",
            .position_m = {0.12, 0, 0}});
        if (change == "mount") def.sensors[1].orientation_deg[2] = 12;
        if (change == "world") def.sensor_world.sea_level_temperature_c = 21;
        if (change == "limit") def.actuators[0].limits.maximum = 2;
        if (change == "seed") {
            def.sensor_seed = 456;
            def.sensors[1].pdu_robot = "other";
        }
        plant = std::make_shared<mj::MujocoActuatorPlant>(def);
        auto shared = std::make_shared<Shared>();
        embedded::RuntimeParts parts;
        parts.sources.push_back(shared);
        parts.controllers.push_back(drive);
        parts.publishers.push_back(shared);
        if (unsupported) {
            parts.publishers.push_back(std::make_shared<Output>());
        } else {
            parts.publishers.push_back(output);
        }
        handle = embedded::detail::compose(def, std::move(parts), plant);
        CHECK(hako_robot_runtime_find_io(handle.get(), HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND,
            "motor", &input.actuator) == 0);
        HakoRobotRuntimeIoAdapterV2 adapter {};
        adapter.v1.name = "input";
        adapter.v1.kind = HAKO_ROBOT_RUNTIME_IO_INPUT;
        adapter.v1.data_type = type;
        adapter.v1.context = &input;
        adapter.v1.write = Input::write;
        adapter.v1.update = Input::write;
        adapter.state_type = "test/input";
        adapter.state_version = 1;
        adapter.state = Input::state;
        adapter.state_loaded = Input::state_loaded;
        if (change != "missing") adapter.settings = Input::settings;
        CHECK(hako_robot_runtime_register_io(handle.get(), &adapter.v1,
            unsupported ? sizeof(adapter.v1) : sizeof(adapter), &port) == 0);
        const HakoRobotRuntimeTypedIo* typed {};
        CHECK(hako_robot_runtime_bind_io(handle.get(), port, HAKO_ROBOT_RUNTIME_IO_WRITE, type,
            HAKO_ROBOT_RUNTIME_DATA_FIXED, sizeof(double), &typed) == 0);
    }

    void start()
    {
        CHECK(hako_robot_runtime_reset(handle.get(), 10000) == 0);
        const double value = 0.03;
        CHECK(hako_robot_runtime_write(handle.get(), port, type, &value, sizeof(value)) == 0);
    }

    void step() { CHECK(hako_robot_runtime_step(handle.get(), 1) == 0); }

    Bytes observe()
    {
        Bytes result;
        std::uint64_t time, step;
        CHECK(hako_robot_runtime_get_time(handle.get(), &time, &step) == 0);
        append(result, &time, sizeof(time));
        append(result, &step, sizeof(step));
        for (const auto& io : handle->io_catalog) {
            if (embedded::detail::io_direction(io->kind) == HAKO_ROBOT_RUNTIME_IO_READ) {
                Bytes record(io->data_size);
                const auto status = hako_robot_runtime_read(handle.get(), io.get(), io->data_type,
                    record.data(), record.size());
                CHECK(status == 0 || status == HAKO_ROBOT_RUNTIME_NOT_READY);
                append(result, &status, sizeof(status));
                if (status == 0 && io->data_type == HAKO_ROBOT_RUNTIME_TYPE_LIDAR_V1) {
                    HakoRobotRuntimeLidarV1 scan;
                    std::memcpy(&scan, record.data(), sizeof(scan));
                    append(result, scan.ranges_m, scan.range_count * sizeof(float));
                    append(result, scan.intensities, scan.intensity_count * sizeof(float));
                    for (std::size_t i = 0; i < scan.point_count; ++i) {
                        const auto& point = scan.points[i];
                        append(result, &point.x_m, sizeof(float));
                        append(result, &point.y_m, sizeof(float));
                        append(result, &point.z_m, sizeof(float));
                        append(result, &point.intensity, sizeof(float));
                        append(result, &point.ring, sizeof(point.ring));
                        append(result, &point.time_offset_sec, sizeof(float));
                    }
                    scan.ranges_m = nullptr;
                    scan.intensities = nullptr;
                    scan.points = nullptr;
                    std::memcpy(record.data(), &scan, sizeof(scan));
                }
                append(result, record.data(), record.size());
            }
        }
        const auto* m = plant->model();
        const auto* d = plant->data();
#define X(type, name, rows, cols) append(result, d->name, sizeof(type) * m->rows * (cols));
        MJDATA_POINTERS
#undef X
#undef MJ_M
#undef MJ_D
#define MJ_M(name) m->name
#define MJ_D(name) d->name
        namespace state = hakoniwa::robot_runtime::adapters::mujoco::mujoco_state;
        state::DataSizes sizes;
#define X(type, name) sizes.name = d->name;
        MJDATA_SCALAR
#undef X
#define X(type, name, rows, cols) \
    if (d->name) append_array(result, d->name, state::written(*m, sizes, #name, (rows) * (cols)));
        MJDATA_ARENA_POINTERS
#undef X
#undef MJ_M
#undef MJ_D
        return result;
    }

    static inline HakoRobotRuntimeDataType type {};
};

void setup()
{
    const auto* reference = HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(reference)();
    CHECK(embedded::register_sensor_implementation(reference) == 0);
    static auto alias = *reference;
    alias.name = "unregistered";
    CHECK(embedded::register_sensor_implementation(&alias) == 0);
    HakoRobotRuntimeDataTypeInfoV1 info {"test.input", 1, HAKO_ROBOT_RUNTIME_DATA_FIXED, sizeof(double)};
    CHECK(hako_robot_runtime_register_data_type(&info, sizeof(info), &Simulation::type) == 0);
}

void fixed_settings()
{
    File file;
    file.io = {HAKO_ROBOT_RUNTIME_STATE_ABI, sizeof(file.io), HAKO_ROBOT_RUNTIME_STATE_SAVE, &file,
        [](void* ctx, const char* name, HakoRobotRuntimeStateType type, void* field, uint64_t most) {
            CHECK(type == HAKO_ROBOT_RUNTIME_STATE_U64 && most == UINT64_MAX);
            return static_cast<File*>(ctx)->value(name, type, field, most);
        },
        [](void*, const char*, void*, uint64_t) { CHECK(false); },
        [](void*, const char*) { CHECK(false); }};
    HakoRobotRuntimeStateParts parts {HAKO_ROBOT_RUNTIME_STATE_ABI, sizeof(parts), file.io.mode, &file,
        [](void* ctx, const char* kind, const char* name, const char* type, uint32_t version)
            -> const HakoRobotRuntimeStateIo* {
            CHECK(std::string(kind) == "settings" && std::string(name) == "test/example");
            CHECK(std::string(type) == "runtime/settings" && version == 1);
            return &static_cast<File*>(ctx)->io;
        },
        [](void*) {}, [](void*, const char*, const char*, const char*) { CHECK(false); }};
    rr::state::settings(parts, "test", "example", [](const auto& out) {
        rr::state::setting(out, "gain", 0.1);
        rr::state::setting(out, "offset", -2);
        rr::state::setting(out, "label", std::string("a\0b", 3));
        out.count(out.context, "items", 0);
        rr::state::setting(out, "zero", -0.0);
    });
    const Bytes expected {
        0x9a, 0x77, 0x05, 0xc0, 0xc2, 0x2d, 0xe1, 0x00,
        0x9a, 0x99, 0x99, 0x99, 0x99, 0x99, 0xb9, 0x3f,
        0xfe, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xb2, 0x66, 0x26, 0x04, 0x19, 0x99, 0xd2, 0xe5,
        0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0
    };
    CHECK(file.bytes == expected);
}

void refusals(const fs::path& root)
{
    Simulation unknown(root, true);
    File file;
    file.visit(unknown.handle.get(), HAKO_ROBOT_RUNTIME_STATE_ASK);
    CHECK(file.errors.size() == 3);
    CHECK(file.errors[0].find("publisher:output") != std::string::npos);
    CHECK(file.errors[1].find("port:5/input") != std::string::npos);
    CHECK(file.errors[2].find("unregistered") != std::string::npos);

    Simulation missing(root, false, "missing");
    file.visit(missing.handle.get(), HAKO_ROBOT_RUNTIME_STATE_ASK);
    CHECK(file.errors.size() == 1 && file.errors.front().find("port:5/input") != std::string::npos);
    Simulation a(root), b(root);
    a.drive->duplicate = true;
    file.visit(a.handle.get(), HAKO_ROBOT_RUNTIME_STATE_ASK);
    CHECK(file.errors.size() == 1 && file.errors.front() == "settings:controller/drive duplicate setting gain");
    a.drive->duplicate = false;
    HakoRobotRuntimeStateParts invalid {};
    CHECK(hako_robot_runtime_state(a.handle.get(), &invalid) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(hako_robot_runtime_state(a.handle.get(), nullptr) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    file.invalid_io = true;
    CHECK(file.visit(a.handle.get(), HAKO_ROBOT_RUNTIME_STATE_ASK) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    file.invalid_io = false;
    a.handle->active_callbacks.push_back(a.port);
    CHECK(file.visit(a.handle.get(), HAKO_ROBOT_RUNTIME_STATE_ASK) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    a.handle->active_callbacks.pop_back();
    a.start();
    b.start();
    a.step();
    b.step();
    file.require(a.handle.get(), HAKO_ROBOT_RUNTIME_STATE_SAVE);
    const auto before = b.observe();
    b.plant->model()->opt.gravity[2] -= 1;
    file.visit(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_CHECK);
    CHECK(!file.errors.empty());
    b.plant->model()->opt.gravity[2] += 1;
    b.plant->model()->geom_friction[0] = 0.9;
    file.require(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_CHECK);
    b.plant->model()->geom_friction[0] = a.plant->model()->geom_friction[0];
    auto truncated = file;
    truncated.bytes.pop_back();
    truncated.visit(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_CHECK);
    CHECK(!truncated.errors.empty());
    auto changed = file;
    changed.bytes.at(file.contact_offset) = 1;
    changed.visit(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_CHECK);
    CHECK(!changed.errors.empty());
    changed = file;
    changed.bytes.at(file.input_offset) = 255;
    changed.visit(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_CHECK);
    CHECK(!changed.errors.empty());
    mjcb_control = [](const mjModel*, mjData*) {};
    file.visit(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_ASK);
    mjcb_control = nullptr;
    CHECK(file.errors.size() == 1 && file.errors.front().find("mjcb_control") != std::string::npos);
    CHECK(before == b.observe());
    a.step();
    b.step();
    CHECK(a.observe() == b.observe());
    file.require(a.handle.get(), HAKO_ROBOT_RUNTIME_STATE_SAVE);
    file.require(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_CHECK);
    file.require(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_LOAD);
    b.input.fail_loaded = true;
    CHECK(file.visit(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_LOADED) == HAKO_ROBOT_RUNTIME_ERROR);
    CHECK(hako_robot_runtime_step(b.handle.get(), 1) != 0);
    CHECK(hako_robot_runtime_reset(b.handle.get(), 0) != 0);
    CHECK(file.visit(b.handle.get(), HAKO_ROBOT_RUNTIME_STATE_ASK) != 0);
}

void restore(Simulation& simulation, File& file)
{
    auto* runtime = simulation.handle.get();
    file.require(runtime, HAKO_ROBOT_RUNTIME_STATE_CHECK);
    file.require(runtime, HAKO_ROBOT_RUNTIME_STATE_LOAD);
    CHECK(hako_robot_runtime_step(runtime, 1) != 0);
    file.require(runtime, HAKO_ROBOT_RUNTIME_STATE_LOADED);
    CHECK(simulation.input.loaded);
    File again;
    again.require(runtime, HAKO_ROBOT_RUNTIME_STATE_SAVE);
    CHECK(file.bytes == again.bytes);
}

void compare_settings(const fs::path& root)
{
    Simulation original(root);
    original.start();
    original.step();
    File file;
    file.require(original.handle.get(), HAKO_ROBOT_RUNTIME_STATE_SAVE);
    const auto refusal = [&](Simulation& changed, const std::string& reason) {
        const auto before = changed.observe();
        CHECK(file.visit(changed.handle.get(), HAKO_ROBOT_RUNTIME_STATE_CHECK) == 0);
        if (file.errors.size() != 1) {
            throw std::runtime_error(reason + " got " + std::to_string(file.errors.size()) + " refusals");
        }
        if (file.errors.front() != "settings:" + reason) {
            throw std::runtime_error(file.errors.front());
        }
        CHECK(before == changed.observe());
    };
    Simulation mount(root, false, "mount"), world(root, false, "world"), limit(root, false, "limit");
    refusal(mount, "sensors/ sensors.1.orientation_deg.2 was 0, now 12");
    refusal(world, "sensors/ world.sea_level_temperature_c was 15, now 21");
    refusal(limit, "physics/ actuators.0.maximum was 1, now 2");
    Simulation changed(root);
    changed.handle->io_catalog.front()->name = "other";
    refusal(changed, "runtime/ ports.0.name differs");
    changed.handle->io_catalog.front()->name = "motor";
    changed.drive->gain = 0.2;
    refusal(changed, "controller/drive gain was 0.1, now 0.2");
    changed.drive->gain = 0.1;
    changed.output->interval = 3;
    refusal(changed, "publisher/output interval was 2, now 3");
    changed.output->interval = 2;
    changed.input.scale = 2;
    refusal(changed, "port/5/input scale was 1, now 2");
    CHECK(file.visit(changed.handle.get(), HAKO_ROBOT_RUNTIME_STATE_LOAD) == 0);
    CHECK(file.errors.size() == 1 && file.errors.front() == "settings:port/5/input scale was 1, now 2");
    CHECK(file.visit(changed.handle.get(), HAKO_ROBOT_RUNTIME_STATE_LOADED) != 0);
    CHECK(hako_robot_runtime_step(changed.handle.get(), 1) != 0);

    const auto other = root / "other";
    fixtures(other);
    std::ofstream(other / "range.json") << R"({"type":"rangefinder","update_rate":200,
        "range":{"min":0.01,"max":5},"accuracy":[{"range":{"min":0,"max":5},"stddev":0.1}]})";
    Simulation noise(other);
    refusal(noise, "sensor/distance accuracy.0.value was 0.01, now 0.1");
    file.skip_settings = true;
    file.require(noise.handle.get(), HAKO_ROBOT_RUNTIME_STATE_CHECK);
    file.require(noise.handle.get(), HAKO_ROBOT_RUNTIME_STATE_LOAD);
    file.require(noise.handle.get(), HAKO_ROBOT_RUNTIME_STATE_LOADED);
    for (int i = 0; i < 10; ++i) {
        original.step();
        noise.step();
    }
    CHECK(original.observe() != noise.observe());
    file.skip_settings = false;
    std::ofstream(other / "range.json") << R"({"type":"rangefinder","update_rate":100,
        "range":{"min":0.02,"max":5},"accuracy":[{"range":{"min":0,"max":5},"stddev":0.01}]})";
    Simulation two(other);
    refusal(two, "sensor/distance period_ns was 5000000, now 10000000; range.min was 0.01, now 0.02");
    std::ofstream(other / "range.json") << R"({"type":"rangefinder","update_rate":200,
        "range":{"min":0.01,"max":5},"accuracy":[{"range":{"min":0,"max":2},"stddev":0.01},
        {"range":{"min":2,"max":5},"stddev":0.01}]})";
    Simulation more(other);
    refusal(more, "sensor/distance accuracy was 1, now 2");

    original.drive->terms = 10;
    file.require(original.handle.get(), HAKO_ROBOT_RUNTIME_STATE_SAVE);
    Simulation many(root);
    many.drive->terms = 10;
    many.drive->gain = 1;
    many.drive->offset = 1;
    refusal(many, "controller/drive gain was 0.1, now 1; terms.0 was 0, now 1; terms.1 was 1, now 2; "
        "terms.2 was 2, now 3; terms.3 was 3, now 4; terms.4 was 4, now 5; terms.5 was 5, now 6; "
        "terms.6 was 6, now 7; and 3 more");
    // A different name has priority over any differences in its values.
    auto bad = file;
    const std::string marker = "settings:controller/drive:runtime/settings:1";
    const auto it = std::search(bad.bytes.begin(), bad.bytes.end(), marker.begin(), marker.end());
    CHECK(it != bad.bytes.end());
    *(it + marker.size()) ^= 1;
    CHECK(bad.visit(many.handle.get(), HAKO_ROBOT_RUNTIME_STATE_CHECK) == 0);
    CHECK(bad.errors.size() == 1 && bad.errors.front() == "settings:controller/drive the settings have other names");
    many.drive->terms = 9;
    refusal(many, "controller/drive gain was 0.1, now 1; terms was 10, now 9");
}

void write_record(FILE* stream, const Bytes& bytes)
{
    CHECK(std::fwrite(bytes.data(), 1, bytes.size(), stream) == bytes.size());
}

void compare_record(FILE* child, const Bytes& expected)
{
    Bytes actual(expected.size());
    CHECK(std::fread(actual.data(), 1, actual.size(), child) == actual.size());
    const auto diff = std::mismatch(actual.begin(), actual.end(), expected.begin());
    if (diff.first != actual.end()) {
        throw std::runtime_error("different byte " + std::to_string(diff.first - actual.begin())
            + " of " + std::to_string(expected.size()));
    }
}

void replay(const fs::path& root, int start, int stop)
{
    auto* stream = fdopen(dup(STDOUT_FILENO), "wb");
    CHECK(stream && dup2(STDERR_FILENO, STDOUT_FILENO) >= 0);
    Simulation sim(root / "other", false, "seed");
    std::ifstream in(root / "save", std::ios::binary);
    File file;
    file.bytes.assign(std::istreambuf_iterator<char>(in), {});
    restore(sim, file);
    for (int i = start; i <= stop; ++i) {
        write_record(stream, sim.observe());
        file.require(sim.handle.get(), HAKO_ROBOT_RUNTIME_STATE_SAVE);
        write_record(stream, file.bytes);
        if (i < stop) {
            sim.step();
        }
    }
    CHECK(std::fclose(stream) == 0);
}

std::string quote(const std::string& value)
{
    std::string result = "'";
    for (char c : value) {
        result += c == '\'' ? "'\\''" : std::string(1, c);
    }
    return result + "'";
}

void run(const std::string& executable, const fs::path& root)
{
    fixtures(root);
    fixed_settings();
    refusals(root);
    compare_settings(root);
    fixtures(root / "other");
    std::ofstream(root / "other" / "touch.json") << R"({"threshold":{"release":0.5,"press":1.0},
        "measure":"force","update_rate":250.0,"type":"touch"})";
    Simulation saved(root), uninterrupted(root);
    saved.start();
    uninterrupted.start();
    File file;
    int start = 0;
    for (int stop : {1, 57, 613, 1721, 3000}) {
        file.require(saved.handle.get(), HAKO_ROBOT_RUNTIME_STATE_ASK);
        file.require(saved.handle.get(), HAKO_ROBOT_RUNTIME_STATE_SAVE);
        std::ofstream(root / "save", std::ios::binary).write(
            reinterpret_cast<const char*>(file.bytes.data()), file.bytes.size());
        const auto command = quote(executable) + " " + quote(root.string()) + " "
            + std::to_string(start) + " " + std::to_string(stop);
        FILE* child = popen(command.c_str(), "r");
        CHECK(child);
        for (int i = start; i < stop; ++i) {
            const auto output = saved.observe();
            CHECK(output == uninterrupted.observe());
            compare_record(child, output);
            file.require(saved.handle.get(), HAKO_ROBOT_RUNTIME_STATE_SAVE);
            compare_record(child, file.bytes);
            saved.step();
            uninterrupted.step();
        }
        compare_record(child, saved.observe());
        file.require(saved.handle.get(), HAKO_ROBOT_RUNTIME_STATE_SAVE);
        compare_record(child, file.bytes);
        CHECK(std::fgetc(child) == EOF);
        CHECK(pclose(child) == 0);
        // Until the bodies sleep, a restore starts with contacts of the mirror.
        CHECK(stop != 57 || !saved.handle->snapshot->restored_state().mirror_contacts.empty());
        start = stop;
    }
    CHECK(saved.observe() == uninterrupted.observe());
    CHECK(saved.plant->data()->ncon > 0);
    CHECK(saved.plant->data()->ntree_awake < saved.plant->model()->ntree);
}

} // namespace

int main(int argc, char** argv)
{
    try {
        setup();
        if (argc == 4) {
            replay(argv[1], std::stoi(argv[2]), std::stoi(argv[3]));
        } else {
            CHECK(argc == 2);
            run(argv[0], argv[1]);
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
