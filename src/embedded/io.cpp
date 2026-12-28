#include "embedded/io.hpp"
#include "embedded/type_registry.hpp"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <utility>

namespace rr = hakoniwa::robot_runtime::runtime;

void HakoRobotRuntimeIo::clear_views() const noexcept
{
    lidar_sample.reset();
    lidar_points.clear();
    rgb_sample.reset();
    rgb_cameras.clear();
}

namespace hakoniwa::robot_runtime::embedded::detail {
namespace {

template<class Record>
bool copy_record(const Record& record, void* output) noexcept
{
    static_assert(std::is_trivially_copyable_v<Record>);
    std::memcpy(output, &record, sizeof(record));
    return true;
}

HakoRobotRuntimeCommandType command_type(rr::ActuatorCommandType type)
{
    switch (type) {
    case rr::ActuatorCommandType::Position:
        return HAKO_ROBOT_RUNTIME_COMMAND_POSITION;
    case rr::ActuatorCommandType::Velocity:
        return HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY;
    case rr::ActuatorCommandType::Effort:
        return HAKO_ROBOT_RUNTIME_COMMAND_EFFORT;
    }
    throw std::invalid_argument("unknown actuator command type");
}

bool read_joint(const HakoRobotRuntimeIo&, const rr::SensorReading& reading, void* output)
{
    // Zero the trailing padding too, so repeated reads have identical bytes.
    HakoRobotRuntimeJointSensorV1 value;
    std::memset(&value, 0, sizeof(value));
    value.sample_time_usec = reading.sample_time_usec;
    value.position = reading.position;
    value.velocity = reading.velocity;
    value.effort = reading.effort;
    value.has_effort = reading.has_effort;
    return copy_record(value, output);
}

bool read_touch(const HakoRobotRuntimeIo&, const rr::SensorReading& reading, void* output)
{
    if (!reading.has_touch) {
        return false;
    }
    HakoRobotRuntimeTouchV1 value;
    std::memset(&value, 0, sizeof(value));
    value.sample_time_usec = reading.sample_time_usec;
    value.force_n = reading.contact_force;
    value.pressed = reading.pressed;
    value.has_force = reading.has_force;
    return copy_record(value, output);
}

bool read_range(const HakoRobotRuntimeIo&, const rr::SensorReading& reading, void* output)
{
    if (!reading.has_range) {
        return false;
    }
    const auto& range = reading.range;
    HakoRobotRuntimeRangeV1 value;
    std::memset(&value, 0, sizeof(value));
    value.sample_time_usec = reading.sample_time_usec;
    value.range_m = range.range;
    value.min_range_m = range.min_range;
    value.max_range_m = range.max_range;
    value.field_of_view_rad = range.field_of_view;
    value.variance_m2 = range.variance;
    value.radiation_type = range.radiation_type;
    return copy_record(value, output);
}

bool read_imu(const HakoRobotRuntimeIo&, const rr::SensorReading& reading, void* output)
{
    if (!reading.has_imu) {
        return false;
    }
    HakoRobotRuntimeImuV1 value {};
    value.sample_time_usec = reading.sample_time_usec;
    std::copy(reading.angular_velocity.begin(), reading.angular_velocity.end(),
        value.angular_velocity_rad_per_sec);
    std::copy(reading.linear_acceleration.begin(), reading.linear_acceleration.end(),
        value.linear_acceleration_mps2);
    return copy_record(value, output);
}

bool read_force_torque(const HakoRobotRuntimeIo&, const rr::SensorReading& reading, void* output)
{
    if (!reading.has_wrench) {
        return false;
    }
    HakoRobotRuntimeForceTorqueV1 value {};
    value.sample_time_usec = reading.sample_time_usec;
    std::copy(reading.force.begin(), reading.force.end(), value.force_n);
    std::copy(reading.torque.begin(), reading.torque.end(), value.torque_nm);
    return copy_record(value, output);
}

bool read_magnetic_field(const HakoRobotRuntimeIo&, const rr::SensorReading& reading, void* output)
{
    if (!reading.has_magnetic_field) {
        return false;
    }
    HakoRobotRuntimeMagneticFieldV1 value {};
    value.sample_time_usec = reading.sample_time_usec;
    std::copy(reading.magnetic_field_nT.begin(), reading.magnetic_field_nT.end(),
        value.magnetic_field_nt);
    return copy_record(value, output);
}

bool read_pressure(const HakoRobotRuntimeIo&, const rr::SensorReading& reading, void* output)
{
    if (!reading.has_pressure) {
        return false;
    }
    return copy_record(HakoRobotRuntimePressureV1 {
        reading.sample_time_usec, reading.pressure_pa,
    }, output);
}

bool read_gps(const HakoRobotRuntimeIo&, const rr::SensorReading& reading, void* output)
{
    if (!reading.has_fix) {
        return false;
    }
    const auto& fix = reading.fix;
    return copy_record(HakoRobotRuntimeGpsV1 {
        reading.sample_time_usec, fix.latitude_deg, fix.longitude_deg, fix.altitude_m,
        {fix.velocity_nwu[0], fix.velocity_nwu[1], fix.velocity_nwu[2]},
        fix.horizontal_accuracy_m, fix.vertical_accuracy_m, fix.fix_type,
    }, output);
}

bool read_lidar(const HakoRobotRuntimeIo& io, const rr::SensorReading& reading, void* output)
{
    if (!reading.scan) {
        return false;
    }
    const auto& scan = *reading.scan;
    if (io.lidar_sample.lock() != reading.scan) {
        std::vector<HakoRobotRuntimeLidarPointV1> points;
        points.reserve(scan.points.size());
        for (const auto& point : scan.points) {
            points.push_back({
                point.x, point.y, point.z, point.intensity, point.ring, point.time_offset,
            });
        }
        io.lidar_points = std::move(points);
        io.lidar_sample = reading.scan;
    }
    return copy_record(HakoRobotRuntimeLidarV1 {
        reading.sample_time_usec,
        scan.angle_min, scan.angle_max, scan.angle_increment,
        scan.vertical_angle_min, scan.vertical_angle_max, scan.vertical_angle_increment,
        scan.horizontal_count, scan.vertical_count,
        scan.time_increment, scan.scan_time, scan.range_min, scan.range_max,
        scan.ranges.data(), scan.ranges.size(), scan.intensities.data(), scan.intensities.size(),
        io.lidar_points.data(), io.lidar_points.size(),
    }, output);
}

HakoRobotRuntimeCameraInfoV1 camera_info(const rr::CameraInfoReading& info)
{
    HakoRobotRuntimeCameraInfoV1 value {};
    value.width = info.width;
    value.height = info.height;
    value.distortion_model = info.distortion_model.c_str();
    value.d = info.d.data();
    value.d_count = info.d.size();
    std::copy(info.k.begin(), info.k.end(), value.k);
    std::copy(info.r.begin(), info.r.end(), value.r);
    std::copy(info.p.begin(), info.p.end(), value.p);
    return value;
}

bool read_depth_image(const HakoRobotRuntimeIo&, const rr::SensorReading& reading, void* output)
{
    if (!reading.depth_image) {
        return false;
    }
    const auto& image = *reading.depth_image;
    return copy_record(HakoRobotRuntimeDepthImageV1 {
        reading.sample_time_usec, image.width, image.height, static_cast<uint8_t>(image.planar),
        image.depths.data(), image.depths.size(), camera_info(image.info),
    }, output);
}

bool read_rgb_images(const HakoRobotRuntimeIo& io, const rr::SensorReading& reading, void* output)
{
    if (!reading.rgb_images) {
        return false;
    }
    if (io.rgb_sample.lock() != reading.rgb_images) {
        std::vector<HakoRobotRuntimeRgbCameraImageV1> cameras;
        cameras.reserve(reading.rgb_images->cameras.size());
        for (const auto& camera : reading.rgb_images->cameras) {
            cameras.push_back({
                camera.camera_name.c_str(), camera.width, camera.height,
                camera.rgb.data(), camera.rgb.size(), camera_info(camera.info),
            });
        }
        io.rgb_cameras = std::move(cameras);
        io.rgb_sample = reading.rgb_images;
    }
    return copy_record(HakoRobotRuntimeRgbImagesV1 {
        reading.sample_time_usec, io.rgb_cameras.data(), io.rgb_cameras.size(),
    }, output);
}

struct SensorType {
    std::string_view name;
    HakoRobotRuntimeDataType type;
    HakoRobotRuntimeIo::SensorReader read;
};

constexpr SensorType sensor_types[] = {
    {"joint", HAKO_ROBOT_RUNTIME_TYPE_JOINT_SENSOR_V1, read_joint},
    {"touch", HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1, read_touch},
    {"rangefinder", HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, read_range},
    {"imu", HAKO_ROBOT_RUNTIME_TYPE_IMU_V1, read_imu},
    {"force_torque", HAKO_ROBOT_RUNTIME_TYPE_FORCE_TORQUE_V1, read_force_torque},
    {"mag", HAKO_ROBOT_RUNTIME_TYPE_MAGNETIC_FIELD_V1, read_magnetic_field},
    {"baro", HAKO_ROBOT_RUNTIME_TYPE_PRESSURE_V1, read_pressure},
    {"gps", HAKO_ROBOT_RUNTIME_TYPE_GPS_V1, read_gps},
    {"lidar", HAKO_ROBOT_RUNTIME_TYPE_LIDAR_V1, read_lidar},
    {"depth_camera", HAKO_ROBOT_RUNTIME_TYPE_DEPTH_IMAGE_V1, read_depth_image},
    {"rgb_camera", HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1, read_rgb_images},
};

HakoRobotRuntimeIo make_io(
    const std::string& name, HakoRobotRuntimeIoKind kind, HakoRobotRuntimeDataType type,
    size_t index)
{
    const auto* definition = data_type_registry().find(type);
    if (definition == nullptr) {
        throw std::logic_error("standard I/O data type is missing");
    }
    HakoRobotRuntimeIo io;
    io.name = name;
    io.kind = kind;
    io.data_type = type;
    io.data_layout = definition->layout;
    io.data_size = definition->byte_size;
    io.state_index = index;
    return io;
}

} // namespace

std::vector<HakoRobotRuntimeIo> make_io_catalog(const rr::RuntimeDefinition& definition)
{
    std::vector<HakoRobotRuntimeIo> ports;
    for (size_t index = 0; index < definition.actuators.size(); ++index) {
        const auto& actuator = definition.actuators[index];
        auto command = make_io(actuator.component_id, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND,
            HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, index);
        command.command_type = command_type(actuator.command_type);
        command.command_min = actuator.limits.minimum;
        command.command_max = actuator.limits.maximum;
        ports.push_back(std::move(command));
        ports.push_back(make_io(actuator.component_id, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE,
            HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, index));
    }
    size_t body_index = 0;
    for (const auto& output : definition.multi_dof_state_outputs) {
        for (const auto& body : output.bodies) {
            ports.push_back(make_io(body.state_id, HAKO_ROBOT_RUNTIME_IO_BODY_STATE,
                HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1, body_index++));
        }
    }
    for (size_t index = 0; index < definition.sensors.size(); ++index) {
        const auto& sensor = definition.sensors[index];
        const auto descriptor = std::find_if(std::begin(sensor_types), std::end(sensor_types),
            [&](const SensorType& type) { return type.name == sensor.type; });
        if (descriptor == std::end(sensor_types)) {
            throw std::invalid_argument("unsupported embedded sensor type: " + sensor.type);
        }
        auto io = make_io(sensor.name, HAKO_ROBOT_RUNTIME_IO_SENSOR,
            descriptor->type, index);
        io.sensor_reader = descriptor->read;
        ports.push_back(std::move(io));
    }
    return ports;
}

HakoRobotRuntimeIoDirection io_direction(HakoRobotRuntimeIoKind kind) noexcept
{
    switch (kind) {
    case HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND:
    case HAKO_ROBOT_RUNTIME_IO_INPUT:
        return HAKO_ROBOT_RUNTIME_IO_WRITE;
    case HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE:
    case HAKO_ROBOT_RUNTIME_IO_SENSOR:
    case HAKO_ROBOT_RUNTIME_IO_BODY_STATE:
    case HAKO_ROBOT_RUNTIME_IO_OUTPUT:
        return HAKO_ROBOT_RUNTIME_IO_READ;
    default:
        return 0;
    }
}

HakoRobotRuntimeIoInfoV1 describe_io(const HakoRobotRuntimeIo& io) noexcept
{
    return {
        io.name.c_str(), io.kind, io_direction(io.kind),
        io.data_type, io.command_type, io.data_size, io.command_min, io.command_max,
    };
}

bool read_io(const HakoRobotRuntimeIo& io, const rr::RobotState& state, void* output)
{
    switch (io.kind) {
    case HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE: {
        const auto& actuator = state.actuators.at(io.state_index);
        if (actuator.actuator_id != io.name) {
            throw std::logic_error("actuator state binding changed: " + io.name);
        }
        return copy_record(HakoRobotRuntimeActuatorStateV1 {
            actuator.simulation_time_usec, actuator.position_rad,
            actuator.velocity_rad_per_sec, actuator.effort_newton_metre,
        }, output);
    }
    case HAKO_ROBOT_RUNTIME_IO_BODY_STATE: {
        const auto& body = state.bodies.at(io.state_index);
        if (body.body_id != io.name) {
            throw std::logic_error("body state binding changed: " + io.name);
        }
        return copy_record(HakoRobotRuntimeBodyStateV1 {
            body.simulation_time_usec,
            {body.position.x, body.position.y, body.position.z},
            {body.orientation.x, body.orientation.y, body.orientation.z, body.orientation.w},
            {body.linear_velocity.x, body.linear_velocity.y, body.linear_velocity.z},
            {body.angular_velocity.x, body.angular_velocity.y, body.angular_velocity.z},
        }, output);
    }
    case HAKO_ROBOT_RUNTIME_IO_SENSOR: {
        if (state.sensor_readings.empty()) {
            return false;
        }
        const auto& reading = state.sensor_readings.at(io.state_index);
        if (reading.sensor_name != io.name) {
            throw std::logic_error("sensor state binding changed: " + io.name);
        }
        return reading.has_sample && io.sensor_reader(io, reading, output);
    }
    default:
        throw std::logic_error("cannot read this I/O kind");
    }
}

} // namespace hakoniwa::robot_runtime::embedded::detail
