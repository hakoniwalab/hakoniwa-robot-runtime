#include "embedded/io.hpp"

#include <cstring>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace rr = hakoniwa::robot_runtime::runtime;
namespace io = hakoniwa::robot_runtime::embedded::detail;

namespace {
void check(bool ok, const char* condition)
{
    if (!ok) {
        throw std::runtime_error(condition);
    }
}
#define CHECK(condition) check((condition), #condition)

template<class Record>
Record read_record(
    const HakoRobotRuntimeIo& port, HakoRobotRuntimeDataType type,
    const rr::RobotState& state)
{
    const auto metadata = io::describe_io(port);
    CHECK(metadata.kind == HAKO_ROBOT_RUNTIME_IO_SENSOR);
    CHECK(metadata.direction == HAKO_ROBOT_RUNTIME_IO_READ);
    CHECK(metadata.data_type == type && metadata.data_size == sizeof(Record));
    Record value {};
    CHECK(io::read_io(port, state, &value));
    CHECK(value.sample_time_usec == 54321);
    return value;
}

} // namespace

int main()
{
    try {
        rr::RuntimeDefinition definition;
        rr::RobotState state;
        const char* names[] = {
            "joint", "rangefinder", "imu", "force_torque", "mag",
            "baro", "gps", "lidar", "depth_camera", "rgb_camera", "touch",
        };
        for (const auto* name : names) {
            rr::RuntimeSensorConfig config;
            config.name = name;
            config.type = name;
            definition.sensors.push_back(std::move(config));
            rr::SensorReading reading;
            reading.sensor_name = name;
            reading.sample_time_usec = 54321;
            reading.has_sample = true;
            state.sensor_readings.push_back(std::move(reading));
        }
        const auto ports = io::make_io_catalog(definition);
        CHECK(ports.size() == std::size(names));

        auto& joint = state.sensor_readings[0];
        joint.position = 1.25;
        joint.velocity = -2.5;
        joint.effort = 3.0;
        joint.has_effort = true;
        const auto joint_value = read_record<HakoRobotRuntimeJointSensorV1>(
            ports[0], HAKO_ROBOT_RUNTIME_TYPE_JOINT_SENSOR_V1, state);
        CHECK(joint_value.position == 1.25 && joint_value.velocity == -2.5
            && joint_value.has_effort == 1 && joint_value.effort == 3.0);

        auto& range = state.sensor_readings[1];
        range.has_range = true;
        range.range = {1, 0.5, 0.125, 4.0, 1.5, 0.25};
        HakoRobotRuntimeRangeV1 unsampled {};
        unsampled.range_m = 123;
        CHECK(!io::read_io(ports[1], rr::RobotState{}, &unsampled));
        CHECK(unsampled.range_m == 123);
        range.has_sample = false;
        CHECK(!io::read_io(ports[1], state, &unsampled));
        CHECK(unsampled.range_m == 123);
        range.has_sample = true;
        const auto range_value = read_record<HakoRobotRuntimeRangeV1>(
            ports[1], HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, state);
        CHECK(range_value.range_m == 1.5 && range_value.min_range_m == 0.125
            && range_value.max_range_m == 4.0 && range_value.field_of_view_rad == 0.5
            && range_value.variance_m2 == 0.25 && range_value.radiation_type == 1);

        auto& imu = state.sensor_readings[2];
        imu.has_imu = true;
        imu.angular_velocity = {1, 2, 3};
        imu.linear_acceleration = {4, 5, 6};
        const auto imu_value = read_record<HakoRobotRuntimeImuV1>(
            ports[2], HAKO_ROBOT_RUNTIME_TYPE_IMU_V1, state);
        CHECK(imu_value.angular_velocity_rad_per_sec[0] == 1
            && imu_value.angular_velocity_rad_per_sec[2] == 3
            && imu_value.linear_acceleration_mps2[1] == 5);

        auto& wrench = state.sensor_readings[3];
        wrench.has_wrench = true;
        wrench.force = {7, 8, 9};
        wrench.torque = {-1, -2, -3};
        const auto wrench_value = read_record<HakoRobotRuntimeForceTorqueV1>(
            ports[3], HAKO_ROBOT_RUNTIME_TYPE_FORCE_TORQUE_V1, state);
        CHECK(wrench_value.force_n[1] == 8 && wrench_value.torque_nm[2] == -3);

        auto& mag = state.sensor_readings[4];
        mag.has_magnetic_field = true;
        mag.magnetic_field_nT = {100, 200, 300};
        const auto mag_value = read_record<HakoRobotRuntimeMagneticFieldV1>(
            ports[4], HAKO_ROBOT_RUNTIME_TYPE_MAGNETIC_FIELD_V1, state);
        CHECK(mag_value.magnetic_field_nt[0] == 100 && mag_value.magnetic_field_nt[2] == 300);

        auto& baro = state.sensor_readings[5];
        baro.has_pressure = true;
        baro.pressure_pa = 101325.0;
        const auto pressure_value = read_record<HakoRobotRuntimePressureV1>(
            ports[5], HAKO_ROBOT_RUNTIME_TYPE_PRESSURE_V1, state);
        CHECK(pressure_value.pressure_pa == 101325.0);

        auto& gps = state.sensor_readings[6];
        gps.has_fix = true;
        gps.fix = {35.0, 139.0, 50.0, {1, 2, 3}, 0.5, 1.25, 3};
        const auto gps_value = read_record<HakoRobotRuntimeGpsV1>(
            ports[6], HAKO_ROBOT_RUNTIME_TYPE_GPS_V1, state);
        CHECK(gps_value.latitude_deg == 35 && gps_value.longitude_deg == 139
            && gps_value.altitude_m == 50 && gps_value.velocity_nwu_mps[2] == 3
            && gps_value.horizontal_accuracy_m == 0.5 && gps_value.vertical_accuracy_m == 1.25
            && gps_value.fix_type == 3);

        auto scan = std::make_shared<rr::LidarScanReading>();
        scan->angle_min = -1.0;
        scan->angle_max = 1.0;
        scan->angle_increment = 2.0;
        scan->vertical_angle_min = -0.5;
        scan->vertical_angle_max = 0.5;
        scan->vertical_angle_increment = 1.0;
        scan->horizontal_count = 2;
        scan->vertical_count = 2;
        scan->time_increment = 0.125;
        scan->scan_time = 0.5;
        scan->range_min = 0.25;
        scan->range_max = 10.0;
        scan->ranges = {1, 2, 3, 4};
        scan->intensities = {10, 20, 30, 40};
        scan->points = {{1, 2, 3, 4, 5, 0.25F}};
        state.sensor_readings[7].scan = scan;
        const auto lidar = read_record<HakoRobotRuntimeLidarV1>(
            ports[7], HAKO_ROBOT_RUNTIME_TYPE_LIDAR_V1, state);
        CHECK(lidar.horizontal_count == 2 && lidar.vertical_count == 2
            && lidar.angle_min_rad == -1 && lidar.vertical_angle_max_rad == 0.5
            && lidar.range_min_m == 0.25 && lidar.range_max_m == 10
            && lidar.time_increment_sec == 0.125 && lidar.scan_time_sec == 0.5);
        CHECK(lidar.ranges_m == scan->ranges.data() && lidar.range_count == 4
            && lidar.ranges_m[3] == 4 && lidar.intensities == scan->intensities.data()
            && lidar.intensity_count == 4);
        CHECK(lidar.point_count == 1 && lidar.points[0].x_m == 1
            && lidar.points[0].ring == 5 && lidar.points[0].time_offset_sec == 0.25F);
        const auto repeated_lidar = read_record<HakoRobotRuntimeLidarV1>(
            ports[7], HAKO_ROBOT_RUNTIME_TYPE_LIDAR_V1, state);
        CHECK(repeated_lidar.points == lidar.points);
        auto next_scan = std::make_shared<rr::LidarScanReading>(*scan);
        next_scan->points[0].x = 7;
        state.sensor_readings[7].scan = next_scan;
        CHECK(read_record<HakoRobotRuntimeLidarV1>(
            ports[7], HAKO_ROBOT_RUNTIME_TYPE_LIDAR_V1, state).points[0].x_m == 7);

        auto depth = std::make_shared<rr::DepthImageReading>();
        depth->width = 2;
        depth->height = 1;
        depth->planar = false;
        depth->depths = {0.25F, 1.5F};
        depth->info.width = 2;
        depth->info.height = 1;
        depth->info.distortion_model = "plumb_bob";
        depth->info.d = {0.1, 0.2};
        depth->info.k[0] = 12;
        depth->info.r[8] = 1;
        depth->info.p[2] = 3;
        state.sensor_readings[8].depth_image = depth;
        const auto depth_value = read_record<HakoRobotRuntimeDepthImageV1>(
            ports[8], HAKO_ROBOT_RUNTIME_TYPE_DEPTH_IMAGE_V1, state);
        CHECK(depth_value.width == 2 && depth_value.height == 1 && depth_value.planar == 0
            && depth_value.depth_count == 2 && depth_value.depths_m == depth->depths.data());
        CHECK(std::strcmp(depth_value.info.distortion_model, "plumb_bob") == 0
            && depth_value.info.width == 2 && depth_value.info.d_count == 2
            && depth_value.info.d[1] == 0.2 && depth_value.info.k[0] == 12
            && depth_value.info.r[8] == 1 && depth_value.info.p[2] == 3);

        auto rgb = std::make_shared<rr::RgbImagesReading>();
        rgb->cameras.resize(2);
        rgb->cameras[0].camera_name = "left";
        rgb->cameras[0].width = 1;
        rgb->cameras[0].height = 1;
        rgb->cameras[0].rgb = {10, 20, 30};
        rgb->cameras[0].info = depth->info;
        rgb->cameras[1].camera_name = "right";
        rgb->cameras[1].width = 1;
        rgb->cameras[1].height = 1;
        rgb->cameras[1].rgb = {40, 50, 60};
        state.sensor_readings[9].rgb_images = rgb;
        const auto rgb_value = read_record<HakoRobotRuntimeRgbImagesV1>(
            ports[9], HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1, state);
        CHECK(rgb_value.camera_count == 2
            && std::strcmp(rgb_value.cameras[0].camera_name, "left") == 0
            && std::strcmp(rgb_value.cameras[1].camera_name, "right") == 0);
        CHECK(rgb_value.cameras[0].rgb == rgb->cameras[0].rgb.data()
            && rgb_value.cameras[0].rgb_byte_count == 3 && rgb_value.cameras[1].rgb[2] == 60
            && rgb_value.cameras[0].info.k[0] == 12);
        const auto repeated_rgb = read_record<HakoRobotRuntimeRgbImagesV1>(
            ports[9], HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1, state);
        CHECK(repeated_rgb.cameras == rgb_value.cameras);
        auto next_rgb = std::make_shared<rr::RgbImagesReading>(*rgb);
        next_rgb->cameras[1].rgb[2] = 70;
        state.sensor_readings[9].rgb_images = next_rgb;
        CHECK(read_record<HakoRobotRuntimeRgbImagesV1>(
            ports[9], HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1, state).cameras[1].rgb[2] == 70);
        ports[9].clear_views();
        CHECK(read_record<HakoRobotRuntimeRgbImagesV1>(
            ports[9], HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1, state).cameras[1].rgb[2] == 70);

        static_assert(HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1 == 14);
        auto& touch = state.sensor_readings[10];
        HakoRobotRuntimeTouchV1 unsampled_touch {};
        CHECK(!io::read_io(ports[10], state, &unsampled_touch));
        touch.has_touch = true;
        touch.pressed = true;
        touch.has_force = true;
        touch.contact_force = 9.81;
        const auto touch_value = read_record<HakoRobotRuntimeTouchV1>(
            ports[10], HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1, state);
        CHECK(touch_value.pressed == 1 && touch_value.has_force == 1 && touch_value.force_n == 9.81);
        touch.pressed = false;
        touch.has_force = false;
        touch.contact_force = 0;
        const auto released = read_record<HakoRobotRuntimeTouchV1>(
            ports[10], HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1, state);
        CHECK(released.pressed == 0 && released.has_force == 0 && released.force_n == 0);

        std::cout << "PASS: all eleven standard sensor records and variable-size views\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
