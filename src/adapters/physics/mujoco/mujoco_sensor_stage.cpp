#include "adapters/physics/mujoco/mujoco_sensor_stage.hpp"
#include "hakoniwa/robot_runtime/runtime/sensor/sensor_state_io.hpp"
#include "runtime/state/parts.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace hakoniwa::robot_runtime::adapters::mujoco {

namespace sa = ::hakoniwa::sensor_adapter;

struct MujocoSensorStage::Sensor {
    std::string name;
    std::string implementation;
    std::string type;
    std::array<double, 3> orientation_deg {};
    int touch_id {-1};
    int exclude_body_id {-1};
    sa::ISensorState* adapter_state {};
    sa::ISensorState* vibration_state {};
    bool force_torque {false};
    // Joint sensors
    int joint_id {-1};
    int qpos_address {-1};
    int dof_address {-1};
    bool measures_torque {false};
    std::unique_ptr<sa::IJointSensorAdapter> joint_adapter;
    // Touch sensors share qpos_address for travel.
    int touch_force_address {-1};
    std::unique_ptr<sa::ITouchSensorAdapter> touch_adapter;
    // Joint and force-torque sensors: the body whose cfrc_int is read
    int body_id {-1};
    int root_id {-1};
    // Force-torque sensors: the mount relative to the body frame
    mjtNum mount_position[3] {0.0, 0.0, 0.0};
    mjtNum mount_rotation[9] {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    std::unique_ptr<sa::IForceTorqueSensorAdapter> force_torque_adapter;
    // Optional vibration of the moving arm, added to the truth before the
    // adapter; driven by the velocities of MJCF joints (dof addresses).
    std::unique_ptr<sa::IForceTorqueVibration> vibration;
    std::vector<int> vibration_dofs;
    std::vector<double> vibration_velocity;
    // Joint loads for a model with a load gain: the torque each joint transmits
    // (the parent side on the child side about the axis, as for joint torque).
    bool vibration_needs_load {false};
    std::vector<int> vibration_joint_ids;
    std::vector<double> vibration_load;
    // IMUs (mounted like force-torque sensors)
    bool imu {false};
    bool gyro_sampled {false};
    bool accel_sampled {false};
    std::unique_ptr<sa::IImuSensorAdapter> imu_adapter;
    // LiDARs and rangefinders (mounted like IMUs); the adapter casts
    // through ray_caster
    bool lidar {false};
    bool rangefinder {false};
    bool depth_camera {false};
    std::shared_ptr<sa::IRayCaster> ray_caster;
    std::unique_ptr<sa::ILidarSensorAdapter> lidar_adapter;
    std::unique_ptr<sa::IRangefinderSensorAdapter> rangefinder_adapter;
    std::unique_ptr<sa::IDepthCameraSensorAdapter> depth_camera_adapter;
    // RGB camera rigs (mounted like IMUs); the adapter draws through renderer
    bool rgb_camera {false};
    std::shared_ptr<sa::IImageRenderer> renderer;
    std::unique_ptr<sa::IRgbCameraSensorAdapter> rgb_camera_adapter;
    // Magnetometers, barometers and GPS receivers (mounted like IMUs)
    bool mag {false};
    bool baro {false};
    bool gps {false};
    std::unique_ptr<sa::IMagSensorAdapter> mag_adapter;
    std::unique_ptr<sa::IBaroSensorAdapter> baro_adapter;
    std::unique_ptr<sa::IGpsSensorAdapter> gps_adapter;

    runtime::SensorReading reading;
};

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

// Rotation matrix (row-major, body frame <- sensor frame) of roll, pitch, yaw
// in degrees: R = Rz(yaw) * Ry(pitch) * Rx(roll), the usual ZYX convention.
void rotation_from_rpy_deg(const std::array<double, 3>& rpy_deg, mjtNum rotation[9])
{
    const double r = rpy_deg[0] * kDegToRad;
    const double p = rpy_deg[1] * kDegToRad;
    const double y = rpy_deg[2] * kDegToRad;
    const double cr = std::cos(r), sr = std::sin(r);
    const double cp = std::cos(p), sp = std::sin(p);
    const double cy = std::cos(y), sy = std::sin(y);
    rotation[0] = cy * cp; rotation[1] = cy * sp * sr - sy * cr; rotation[2] = cy * sp * cr + sy * sr;
    rotation[3] = sy * cp; rotation[4] = sy * sp * sr + cy * cr; rotation[5] = sy * sp * cr - cy * sr;
    rotation[6] = -sp;     rotation[7] = cp * sr;                rotation[8] = cp * cr;
}

// A local NWU position [m] from the world origin to WGS-84 latitude,
// longitude [deg] and height [m] above the ellipsoid (through ECEF).
std::array<double, 3> nwu_to_geodetic(const runtime::RuntimeSensorWorld& world, const double nwu[3])
{
    constexpr double a = 6378137.0;
    constexpr double f = 1.0 / 298.257223563;
    constexpr double e2 = f * (2.0 - f);
    const double lat0 = world.latitude_deg * kDegToRad;
    const double lon0 = world.longitude_deg * kDegToRad;
    const double h0 = world.altitude_m;
    const double n0 = a / std::sqrt(1.0 - e2 * std::sin(lat0) * std::sin(lat0));
    const double x0 = (n0 + h0) * std::cos(lat0) * std::cos(lon0);
    const double y0 = (n0 + h0) * std::cos(lat0) * std::sin(lon0);
    const double z0 = (n0 * (1.0 - e2) + h0) * std::sin(lat0);
    // NWU to ENU, then ENU to ECEF at the origin.
    const double east = -nwu[1];
    const double north = nwu[0];
    const double up = nwu[2];
    const double sl = std::sin(lat0), cl = std::cos(lat0);
    const double so = std::sin(lon0), co = std::cos(lon0);
    const double x = x0 - so * east - sl * co * north + cl * co * up;
    const double y = y0 + co * east - sl * so * north + cl * so * up;
    const double z = z0 + cl * north + sl * up;
    // ECEF to geodetic (iterative; converges well below a millimetre).
    const double lon = std::atan2(y, x);
    const double p = std::hypot(x, y);
    double lat = std::atan2(z, p * (1.0 - e2));
    double h = 0.0;
    for (int i = 0; i < 10; ++i) {
        const double n = a / std::sqrt(1.0 - e2 * std::sin(lat) * std::sin(lat));
        h = p / std::cos(lat) - n;
        lat = std::atan2(z, p * (1.0 - e2 * n / (n + h)));
    }
    return {lat / kDegToRad, lon / kDegToRad, h};
}

// Mean number of the sensor's own surfaces (geoms under the excluded roots)
// a ray crosses before it leaves them, over 26 directions from the sensor
// origin. A housing gives about 1 (its own wall); more means the origin sits
// inside other parts, such as layered robot link meshes, and every ray is
// cast again through each of them.
double own_surfaces_per_ray(
    const mjModel* model, mjData* data, const double origin[3], const std::vector<int>& roots)
{
    auto excluded = [&](int geom) {
        for (int b = model->geom_bodyid[geom]; b > 0; b = model->body_parentid[b]) {
            for (const int root : roots) {
                if (b == root) {
                    return true;
                }
            }
        }
        return false;
    };
    int crossings = 0;
    int rays = 0;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            for (int z = -1; z <= 1; ++z) {
                if (x == 0 && y == 0 && z == 0) {
                    continue;
                }
                mjtNum dir[3] = {static_cast<mjtNum>(x), static_cast<mjtNum>(y), static_cast<mjtNum>(z)};
                mju_normalize3(dir);
                mjtNum start[3] = {origin[0], origin[1], origin[2]};
                ++rays;
                for (int attempt = 0; attempt < 32; ++attempt) {
                    int geom = -1;
                    const mjtNum dist = mj_ray(model, data, start, dir, nullptr, 1, -1, &geom, nullptr);
                    if (dist < 0 || !excluded(geom)) {
                        break;
                    }
                    ++crossings;
                    for (int r = 0; r < 3; ++r) {
                        start[r] += dir[r] * (dist + 1e-6);
                    }
                }
            }
        }
    }
    return rays > 0 ? static_cast<double>(crossings) / rays : 0.0;
}

} // namespace

MujocoSensorStage::MujocoSensorStage(
    const mjModel* model,
    mjData* data,
    const std::vector<runtime::RuntimeSensorConfig>& sensors,
    const std::uint64_t seed,
    const std::uint64_t physics_step_usec,
    const runtime::sensor::SensorImplementationRegistry& registry,
    const RayCasterFactory& ray_caster_factory,
    const runtime::RuntimeSensorWorld& world,
    const ImageRendererFactory& image_renderer_factory)
    : model_(model)
    , data_(data)
    , physics_step_usec_(physics_step_usec)
    , world_(world)
{
    if (model_ == nullptr || data_ == nullptr) {
        throw std::invalid_argument("sensor stage requires a MuJoCo model and data");
    }
    if (physics_step_usec == 0) {
        throw std::invalid_argument("sensor stage requires a positive physics step");
    }
    for (const auto& config : sensors) {
        const std::string owner = "sensor " + config.name;
        const auto* implementation = registry.find(config.implementation);
        if (implementation == nullptr) {
            throw std::invalid_argument(owner + ": implementation " + config.implementation
                + " is not linked");
        }
        auto sensor = std::make_unique<Sensor>();
        sensor->name = config.name;
        sensor->type = config.type;
        sensor->orientation_deg = config.orientation_deg;
        sensor->reading.sensor_name = config.name;
        std::string error;

        if (config.type == "joint") {
            const int joint_id = mj_name2id(model_, mjOBJ_JOINT, config.mjcf_joint.c_str());
            if (joint_id < 0) {
                throw std::invalid_argument(owner + ": MJCF joint not found: " + config.mjcf_joint);
            }
            const int joint_type = model_->jnt_type[joint_id];
            if (joint_type != mjJNT_HINGE && joint_type != mjJNT_SLIDE) {
                throw std::invalid_argument(owner + ": MJCF joint " + config.mjcf_joint
                    + " is not a hinge or slide joint");
            }
            if (implementation->create_joint == nullptr) {
                throw std::invalid_argument(owner + ": implementation " + config.implementation
                    + " has no joint sensor adapter");
            }
            sa::JointSensorAdapterSetup setup;
            setup.config_path = config.definition_path;
            setup.vehicle_name = config.pdu_robot;
            setup.sensor_name = config.name;
            setup.physics_step_ns = physics_step_usec * 1000;
            setup.has_random_seed = true;
            setup.random_seed = seed;
            sensor->joint_adapter = implementation->create_joint(setup, error);
            if (sensor->joint_adapter == nullptr) {
                throw std::invalid_argument(owner + ": cannot create the "
                    + config.implementation + " joint sensor adapter: " + error);
            }
            sensor->joint_id = joint_id;
            sensor->body_id = model_->jnt_bodyid[joint_id];
            sensor->root_id = model_->body_rootid[sensor->body_id];
            sensor->measures_torque = config.measures_torque;
            needs_dynamics_ = needs_dynamics_ || config.measures_torque;
            sensor->qpos_address = model_->jnt_qposadr[joint_id];
            sensor->dof_address = model_->jnt_dofadr[joint_id];
            sensor->reading.mount_name = config.mjcf_joint;
        } else if (config.type == "touch") {
            const auto factory = sa::touch_factory(*implementation);
            if (factory == nullptr) {
                throw std::invalid_argument(owner + ": implementation " + config.implementation
                    + " has no touch sensor adapter");
            }
            sa::TouchAdapterSetup setup;
            setup.config_path = config.definition_path;
            setup.vehicle_name = config.pdu_robot;
            setup.sensor_name = config.name;
            setup.physics_step_ns = physics_step_usec * 1000;
            setup.has_random_seed = true;
            setup.random_seed = seed;
            setup.provides_travel = !config.mjcf_joint.empty();
            setup.provides_force = !config.mjcf_touch_sensor.empty();
            if (!setup.provides_travel && !setup.provides_force) {
                throw std::invalid_argument(owner + ": touch requires mjcf_joint or mjcf_touch_sensor");
            }
            if (setup.provides_travel) {
                const int id = mj_name2id(model_, mjOBJ_JOINT, config.mjcf_joint.c_str());
                if (id < 0) {
                    throw std::invalid_argument(owner + ": MJCF joint not found: " + config.mjcf_joint);
                }
                if (model_->jnt_type[id] != mjJNT_SLIDE) {
                    throw std::invalid_argument(owner + ": MJCF joint " + config.mjcf_joint
                        + " is not a slide joint");
                }
                sensor->joint_id = id;
                sensor->qpos_address = model_->jnt_qposadr[id];
            }
            if (setup.provides_force) {
                const int id = mj_name2id(model_, mjOBJ_SENSOR, config.mjcf_touch_sensor.c_str());
                if (id < 0) {
                    throw std::invalid_argument(owner + ": MJCF sensor not found: " + config.mjcf_touch_sensor);
                }
                if (model_->sensor_type[id] != mjSENS_TOUCH) {
                    throw std::invalid_argument(owner + ": MJCF sensor " + config.mjcf_touch_sensor
                        + " is not a touch sensor");
                }
                sensor->touch_id = id;
                sensor->touch_force_address = model_->sensor_adr[id];
                needs_kinematics_ = true;
            }
            sensor->reading.mount_name = setup.provides_travel ? config.mjcf_joint : config.mjcf_touch_sensor;
            sensor->touch_adapter = factory(setup, error);
            if (!sensor->touch_adapter) {
                throw std::invalid_argument(owner + ": cannot create the "
                    + config.implementation + " touch sensor adapter: " + error);
            }
        } else if (config.type == "force_torque") {
            const int body_id = mj_name2id(model_, mjOBJ_BODY, config.mjcf_body.c_str());
            if (body_id < 0) {
                throw std::invalid_argument(owner + ": MJCF body not found: " + config.mjcf_body);
            }
            if (body_id == 0) {
                throw std::invalid_argument(owner + ": a force-torque sensor cannot be mounted on the world");
            }
            if (implementation->create_force_torque == nullptr) {
                throw std::invalid_argument(owner + ": implementation " + config.implementation
                    + " has no force-torque sensor adapter");
            }
            sa::ForceTorqueAdapterSetup setup;
            setup.config_path = config.definition_path;
            setup.vehicle_name = config.pdu_robot;
            setup.sensor_name = config.name;
            setup.physics_step_ns = physics_step_usec * 1000;
            setup.has_random_seed = true;
            setup.random_seed = seed;
            sensor->force_torque_adapter = implementation->create_force_torque(setup, error);
            if (sensor->force_torque_adapter == nullptr) {
                throw std::invalid_argument(owner + ": cannot create the "
                    + config.implementation + " force-torque sensor adapter: " + error);
            }
            sensor->force_torque = true;
            sensor->body_id = body_id;
            sensor->root_id = model_->body_rootid[body_id];
            for (int axis = 0; axis < 3; ++axis) {
                sensor->mount_position[axis] = config.position_m[static_cast<std::size_t>(axis)];
            }
            rotation_from_rpy_deg(config.orientation_deg, sensor->mount_rotation);
            sensor->reading.mount_name = config.mjcf_body;
            needs_dynamics_ = true;
            if (!config.vibration_definition_path.empty()) {
                const auto* models = registry.find_host_models(config.implementation);
                if (models == nullptr || models->create_force_torque_vibration == nullptr) {
                    throw std::invalid_argument(owner + ": implementation " + config.implementation
                        + " has no force-torque vibration model");
                }
                sa::ForceTorqueVibrationSetup vibration_setup;
                vibration_setup.config_path = config.vibration_definition_path;
                vibration_setup.vehicle_name = config.pdu_robot;
                vibration_setup.sensor_name = config.name;
                vibration_setup.physics_step_ns = physics_step_usec * 1000;
                vibration_setup.has_random_seed = true;
                vibration_setup.random_seed = seed;
                sensor->vibration = models->create_force_torque_vibration(vibration_setup, error);
                if (sensor->vibration == nullptr) {
                    throw std::invalid_argument(owner + ": cannot create the "
                        + config.implementation + " force-torque vibration model: " + error);
                }
                // Every joint of the model needs an MJCF joint (1 DOF) for its velocity.
                for (const auto& model_joint : sensor->vibration->joint_names()) {
                    const auto mapped = std::find_if(config.vibration_joints.begin(),
                        config.vibration_joints.end(),
                        [&](const auto& entry) { return entry.first == model_joint; });
                    if (mapped == config.vibration_joints.end()) {
                        throw std::invalid_argument(owner + ": vibration joint " + model_joint
                            + " has no MJCF joint in vibration.joints");
                    }
                    const int joint_id = mj_name2id(model_, mjOBJ_JOINT, mapped->second.c_str());
                    if (joint_id < 0) {
                        throw std::invalid_argument(owner + ": vibration MJCF joint not found: "
                            + mapped->second);
                    }
                    if (model_->jnt_type[joint_id] != mjJNT_HINGE && model_->jnt_type[joint_id] != mjJNT_SLIDE) {
                        throw std::invalid_argument(owner + ": vibration MJCF joint " + mapped->second
                            + " is not a hinge or slide joint");
                    }
                    sensor->vibration_dofs.push_back(model_->jnt_dofadr[joint_id]);
                    sensor->vibration_joint_ids.push_back(joint_id);
                }
                for (const auto& entry : config.vibration_joints) {
                    const auto names = sensor->vibration->joint_names();
                    if (std::find(names.begin(), names.end(), entry.first) == names.end()) {
                        throw std::invalid_argument(owner + ": vibration.joints names "
                            + entry.first + ", which is not a joint of the vibration model");
                    }
                }
                sensor->vibration_velocity.assign(sensor->vibration_dofs.size(), 0.0);
                sensor->vibration_needs_load = sensor->vibration->needs_joint_load();
                sensor->vibration_load.assign(sensor->vibration_dofs.size(), 0.0);
            }
        } else if (config.type == "imu") {
            const int body_id = mj_name2id(model_, mjOBJ_BODY, config.mjcf_body.c_str());
            if (body_id < 0) {
                throw std::invalid_argument(owner + ": MJCF body not found: " + config.mjcf_body);
            }
            if (body_id == 0) {
                throw std::invalid_argument(owner + ": an IMU cannot be mounted on the world");
            }
            if (implementation->create_imu == nullptr) {
                throw std::invalid_argument(owner + ": implementation " + config.implementation
                    + " has no IMU adapter");
            }
            sa::ImuAdapterSetup setup;
            setup.config_path = config.definition_path;
            setup.vehicle_name = config.pdu_robot;
            setup.sensor_name = config.name;
            setup.physics_step_ns = physics_step_usec * 1000;
            setup.has_random_seed = true;
            setup.random_seed = seed;
            sensor->imu_adapter = implementation->create_imu(setup, error);
            if (sensor->imu_adapter == nullptr) {
                throw std::invalid_argument(owner + ": cannot create the "
                    + config.implementation + " IMU adapter: " + error);
            }
            sensor->imu = true;
            sensor->body_id = body_id;
            sensor->root_id = model_->body_rootid[body_id];
            for (int axis = 0; axis < 3; ++axis) {
                sensor->mount_position[axis] = config.position_m[static_cast<std::size_t>(axis)];
            }
            rotation_from_rpy_deg(config.orientation_deg, sensor->mount_rotation);
            sensor->reading.mount_name = config.mjcf_body;
            needs_dynamics_ = true;
        } else if (config.type == "mag" || config.type == "baro" || config.type == "gps") {
            const int body_id = mj_name2id(model_, mjOBJ_BODY, config.mjcf_body.c_str());
            if (body_id < 0) {
                throw std::invalid_argument(owner + ": MJCF body not found: " + config.mjcf_body);
            }
            auto fill = [&](sa::SensorAdapterSetup& setup) {
                setup.config_path = config.definition_path;
                setup.vehicle_name = config.pdu_robot;
                setup.sensor_name = config.name;
                setup.physics_step_ns = physics_step_usec * 1000;
                setup.has_random_seed = true;
                setup.random_seed = seed;
            };
            const bool provided = config.type == "mag" ? implementation->create_mag != nullptr
                : config.type == "baro" ? implementation->create_baro != nullptr
                : implementation->create_gps != nullptr;
            if (!provided) {
                throw std::invalid_argument(owner + ": implementation " + config.implementation
                    + " has no " + config.type + " adapter");
            }
            if (config.type == "mag") {
                sa::MagAdapterSetup setup;
                fill(setup);
                sensor->mag_adapter = implementation->create_mag(setup, error);
                sensor->mag = sensor->mag_adapter != nullptr;
            } else if (config.type == "baro") {
                sa::BaroAdapterSetup setup;
                fill(setup);
                sensor->baro_adapter = implementation->create_baro(setup, error);
                sensor->baro = sensor->baro_adapter != nullptr;
            } else {
                sa::GpsAdapterSetup setup;
                fill(setup);
                setup.origin = {world_.latitude_deg, world_.longitude_deg, world_.altitude_m};
                sensor->gps_adapter = implementation->create_gps(setup, error);
                sensor->gps = sensor->gps_adapter != nullptr;
            }
            if (!sensor->mag && !sensor->baro && !sensor->gps) {
                throw std::invalid_argument(owner + ": cannot create the "
                    + config.implementation + " " + config.type + " adapter: " + error);
            }
            sensor->body_id = body_id;
            sensor->root_id = model_->body_rootid[body_id];
            for (int axis = 0; axis < 3; ++axis) {
                sensor->mount_position[axis] = config.position_m[static_cast<std::size_t>(axis)];
            }
            rotation_from_rpy_deg(config.orientation_deg, sensor->mount_rotation);
            sensor->reading.mount_name = config.mjcf_body;
            needs_kinematics_ = true;
        } else if (config.type == "rgb_camera") {
            const int body_id = mj_name2id(model_, mjOBJ_BODY, config.mjcf_body.c_str());
            if (body_id < 0) {
                throw std::invalid_argument(owner + ": MJCF body not found: " + config.mjcf_body);
            }
            if (implementation->create_rgb_camera == nullptr) {
                throw std::invalid_argument(owner + ": implementation " + config.implementation
                    + " has no rgb_camera adapter");
            }
            if (image_renderer_factory) {
                sensor->renderer = image_renderer_factory();
            }
            if (sensor->renderer == nullptr) {
                throw std::invalid_argument(owner + ": the world provides no image renderer");
            }
            sa::RgbCameraAdapterSetup setup;
            setup.config_path = config.definition_path;
            setup.vehicle_name = config.pdu_robot;
            setup.sensor_name = config.name;
            setup.physics_step_ns = physics_step_usec * 1000;
            setup.has_random_seed = true;
            setup.random_seed = seed;
            setup.renderer = sensor->renderer.get();
            sensor->rgb_camera_adapter = implementation->create_rgb_camera(setup, error);
            if (sensor->rgb_camera_adapter == nullptr) {
                throw std::invalid_argument(owner + ": cannot create the "
                    + config.implementation + " rgb_camera adapter: " + error);
            }
            sensor->rgb_camera = true;
            sensor->body_id = body_id;
            for (int axis = 0; axis < 3; ++axis) {
                sensor->mount_position[axis] = config.position_m[static_cast<std::size_t>(axis)];
            }
            rotation_from_rpy_deg(config.orientation_deg, sensor->mount_rotation);
            sensor->reading.mount_name = config.mjcf_body;
            needs_kinematics_ = true;
        } else if (config.type == "lidar" || config.type == "rangefinder"
            || config.type == "depth_camera") {
            const bool is_lidar = config.type == "lidar";
            const bool is_depth = config.type == "depth_camera";
            const int body_id = mj_name2id(model_, mjOBJ_BODY, config.mjcf_body.c_str());
            if (body_id < 0) {
                throw std::invalid_argument(owner + ": MJCF body not found: " + config.mjcf_body);
            }
            if (body_id == 0) {
                throw std::invalid_argument(owner
                    + ": a range sensor is mounted on a body (its housing), not on the world");
            }
            sensor->exclude_body_id = config.exclude_mjcf_body.empty() ? body_id
                : mj_name2id(model_, mjOBJ_BODY, config.exclude_mjcf_body.c_str());
            if (sensor->exclude_body_id <= 0) {
                throw std::invalid_argument(owner + ": MJCF body to exclude not found: "
                    + config.exclude_mjcf_body);
            }
            if (is_lidar ? implementation->create_lidar == nullptr
                : is_depth ? implementation->create_depth_camera == nullptr
                : implementation->create_rangefinder == nullptr) {
                throw std::invalid_argument(owner + ": implementation " + config.implementation
                    + " has no " + config.type + " adapter");
            }
            // The implementation's ray caster when one is registered and
            // serves this world (RCP-200); otherwise the world's own.
            if (!ray_world_tried_) {
                ray_world_tried_ = true;
                if (const auto* provider = registry.ray_caster_provider()) {
                    sa::RayCastWorldSetup world_setup;
                    world_setup.physics = sa::RayCastPhysics::kMujoco;
                    world_setup.physics_version = static_cast<std::uint32_t>(mjVERSION_HEADER);
                    world_setup.model = model_;
                    world_setup.data = data_;
                    world_setup.threads = world_.ray_cast_threads;
                    std::string world_error;
                    ray_world_ = provider->create_world(world_setup, world_error);
                    if (ray_world_ == nullptr) {
                        std::cerr << "[WARN] ray caster provider " << provider->name
                                  << " refused this world, the world casts rays itself: " << world_error
                                  << std::endl;
                    } else {
                        ray_provider_ = provider->name;
                        std::cerr << "[INFO] rays are cast by the ray caster provider " << provider->name
                                  << std::endl;
                    }
                }
            }
            if (!ray_caster_factory && ray_world_ == nullptr) {
                throw std::invalid_argument(owner + ": the world provides no ray caster");
            }
            mjtNum mount_rotation[9];
            rotation_from_rpy_deg(config.orientation_deg, mount_rotation);
            mjtNum q[4];
            mju_mat2Quat(q, mount_rotation);
            RayCasterMount mount;
            mount.body = config.mjcf_body;
            mount.position_m = config.position_m;
            mount.orientation_wxyz = {q[0], q[1], q[2], q[3]};
            mount.exclude_root_body = config.exclude_mjcf_body;
            if (ray_world_ != nullptr) {
                sa::RayCasterMount provider_mount;
                provider_mount.body = mount.body;
                provider_mount.position_m = mount.position_m;
                provider_mount.orientation_wxyz = mount.orientation_wxyz;
                provider_mount.exclude_root_body = mount.exclude_root_body;
                std::string caster_error;
                sensor->ray_caster = ray_world_->create_caster(provider_mount, caster_error);
                if (sensor->ray_caster == nullptr) {
                    throw std::invalid_argument(owner + ": " + caster_error);
                }
            } else {
                sensor->ray_caster = ray_caster_factory(mount);
            }
            if (sensor->ray_caster == nullptr) {
                throw std::invalid_argument(owner + ": the world provides no ray caster");
            }
            auto fill = [&](sa::RangeImageAdapterSetup& setup) {
                setup.config_path = config.definition_path;
                setup.vehicle_name = config.pdu_robot;
                setup.sensor_name = config.name;
                setup.physics_step_ns = physics_step_usec * 1000;
                setup.has_random_seed = true;
                setup.random_seed = seed;
                setup.ray_caster = sensor->ray_caster.get();
            };
            if (is_depth) {
                // The ray caster and, when the world has one, the image renderer:
                // the definition chooses (method ray or render).
                sa::DepthCameraAdapterSetup setup;
                fill(setup);
                if (image_renderer_factory) {
                    sensor->renderer = image_renderer_factory();
                }
                setup.renderer = sensor->renderer.get();
                sensor->depth_camera_adapter = implementation->create_depth_camera(setup, error);
                sensor->depth_camera = sensor->depth_camera_adapter != nullptr;
            } else if (is_lidar) {
                sa::LidarAdapterSetup setup;
                fill(setup);
                sensor->lidar_adapter = implementation->create_lidar(setup, error);
                sensor->lidar = sensor->lidar_adapter != nullptr;
            } else {
                sa::RangefinderAdapterSetup setup;
                fill(setup);
                sensor->rangefinder_adapter = implementation->create_rangefinder(setup, error);
                sensor->rangefinder = sensor->rangefinder_adapter != nullptr;
            }
            if (!sensor->lidar && !sensor->rangefinder && !sensor->depth_camera) {
                throw std::invalid_argument(owner + ": cannot create the "
                    + config.implementation + " " + config.type + " adapter: " + error);
            }
            sensor->body_id = body_id;
            for (int axis = 0; axis < 3; ++axis) {
                sensor->mount_position[axis] = config.position_m[static_cast<std::size_t>(axis)];
            }
            mju_copy(sensor->mount_rotation, mount_rotation, 9);
            sensor->reading.mount_name = config.mjcf_body;
            needs_kinematics_ = true;
            {
                // A mount inside the robot's own parts is the user's choice, but
                // it slows every ray: warn, do not stop.
                std::vector<int> roots {body_id};
                if (!config.exclude_mjcf_body.empty()) {
                    roots.push_back(mj_name2id(model_, mjOBJ_BODY, config.exclude_mjcf_body.c_str()));
                }
                double origin[3], rotation[9];
                mount_pose(*sensor, origin, rotation);
                const double surfaces = own_surfaces_per_ray(model_, data_, origin, roots);
                if (surfaces > 1.0 + 1e-9) {
                    std::cerr << "[WARN] " << owner << ": rays cross " << surfaces
                              << " of its own surfaces on average before leaving the mount body"
                                 " (a housing gives 1). The sensor is inside parts of the robot,"
                                 " such as link meshes, which slows every ray. Mount it on a"
                                 " housing body (see sensor-pdu.md, mounting).\n";
                }
            }
        } else {
            throw std::invalid_argument(owner + ": type " + config.type
                + " is not supported by the MuJoCo sensor stage yet");
        }
        sensor->implementation = config.implementation;
        if (const auto* provider = registry.find_state_provider(config.implementation)) {
            sa::ISensorAdapter* adapters[] {
                sensor->joint_adapter.get(), sensor->touch_adapter.get(),
                sensor->force_torque_adapter.get(), sensor->imu_adapter.get(),
                sensor->lidar_adapter.get(), sensor->rangefinder_adapter.get(),
                sensor->depth_camera_adapter.get(), sensor->rgb_camera_adapter.get(),
                sensor->mag_adapter.get(), sensor->baro_adapter.get(), sensor->gps_adapter.get()
            };
            for (auto* adapter : adapters) {
                if (adapter) {
                    sensor->adapter_state = provider->find(*adapter);
                    break;
                }
            }
            if (sensor->vibration && provider->find_vibration) {
                sensor->vibration_state = provider->find_vibration(*sensor->vibration);
            }
        }
        sensors_.push_back(std::move(sensor));
    }
}

MujocoSensorStage::~MujocoSensorStage() = default;

void MujocoSensorStage::step_joint(Sensor& sensor, std::uint64_t local_time_ns)
{
    sa::JointSensorTruth truth;
    truth.sim_time_ns = local_time_ns;
    truth.position = data_->qpos[sensor.qpos_address];
    truth.velocity = data_->qvel[sensor.dof_address];
    truth.actuator_torque = data_->qfrc_actuator[sensor.dof_address];
    if (sensor.measures_torque) {
        // The torque the parent side exerts on the child side about the joint
        // axis: the child body's cfrc_int (at the subtree COM of its root)
        // moved to the joint anchor and projected on the joint axis.
        mjtNum spatial[6];
        mju_transformSpatial(spatial, data_->cfrc_int + 6 * sensor.body_id, 1,
            data_->xanchor + 3 * sensor.joint_id,
            data_->subtree_com + 3 * sensor.root_id, nullptr);
        truth.transmitted_torque = mju_dot3(spatial, data_->xaxis + 3 * sensor.joint_id);
        truth.has_transmitted_torque = true;
    } else {
        truth.transmitted_torque = truth.actuator_torque;
        truth.has_transmitted_torque = false;
    }

    sa::JointSensorSample sample;
    std::string error;
    if (!sensor.joint_adapter->step(truth, sample, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = sample.updated;
    if (sample.updated) {
        sensor.reading.has_sample = true;
        sensor.reading.sample_time_usec = first_step_time_usec_ + sample.sample_time_ns / 1000;
        sensor.reading.position = sample.position;
        sensor.reading.velocity = sample.velocity;
        sensor.reading.has_effort = sample.has_effort;
        sensor.reading.effort = sample.effort;
    }
}

void MujocoSensorStage::step_touch(Sensor& sensor, std::uint64_t local_time_ns)
{
    sa::TouchTruth truth;
    truth.sim_time_ns = local_time_ns;
    if (sensor.qpos_address >= 0) {
        truth.travel = data_->qpos[sensor.qpos_address];
    }
    if (sensor.touch_force_address >= 0) {
        truth.force = data_->sensordata[sensor.touch_force_address];
    }
    sa::TouchSample sample;
    std::string error;
    if (!sensor.touch_adapter->step(truth, sample, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = sample.updated;
    if (sample.updated) {
        sensor.reading.has_sample = true;
        sensor.reading.has_touch = true;
        sensor.reading.sample_time_usec = first_step_time_usec_ + sample.sample_time_ns / 1000;
        sensor.reading.pressed = sample.pressed;
        sensor.reading.has_force = sample.has_force;
        sensor.reading.contact_force = sample.force;
    }
}

void MujocoSensorStage::step_force_torque(Sensor& sensor, std::uint64_t local_time_ns)
{
    // Sensor origin and axes in the world: the body pose composed with the mount.
    const mjtNum* body_rotation = data_->xmat + 9 * sensor.body_id;
    mjtNum origin[3];
    mju_mulMatVec(origin, body_rotation, sensor.mount_position, 3, 3);
    mju_addTo3(origin, data_->xpos + 3 * sensor.body_id);
    mjtNum rotation[9];  // world <- sensor
    mju_mulMatMat(rotation, body_rotation, sensor.mount_rotation, 3, 3, 3);

    // cfrc_int is what the robot side (parent) exerts on the tool side, at the
    // subtree COM of the root, world axes. Move it to the sensor origin and
    // axes, and negate it: the interface wants what the tool exerts on the
    // robot (a hanging tool reads its weight along gravity).
    mjtNum spatial[6];
    mju_transformSpatial(spatial, data_->cfrc_int + 6 * sensor.body_id, 1, origin,
        data_->subtree_com + 3 * sensor.root_id, rotation);

    sa::ForceTorqueTruth truth;
    truth.sim_time_ns = local_time_ns;
    truth.wrench.torque = {-spatial[0], -spatial[1], -spatial[2]};
    truth.wrench.force = {-spatial[3], -spatial[4], -spatial[5]};
    mjtNum q[4];
    mju_mat2Quat(q, rotation);  // sensor -> world
    truth.orientation_world_to_sensor = {q[0], -q[1], -q[2], -q[3]};
    truth.gravity_world = {model_->opt.gravity[0], model_->opt.gravity[1], model_->opt.gravity[2]};
    if (sensor.vibration) {
        // The vibration of the moving arm, from the joint velocities at the
        // same state, added to the physics wrench before the sensor model.
        // A model with a load gain also gets the torque each joint transmits
        // (what its gear carries): the parent side on the child side about the
        // joint axis, from cfrc_int at the same state, as for the joint torque
        // truth. Not qfrc_actuator: a position servo recomputed after the step
        // with the next target differs from the torque that acted by kp times
        // one step of the target, and it misses the motor-side inertia split.
        for (std::size_t index = 0; index < sensor.vibration_dofs.size(); ++index) {
            sensor.vibration_velocity[index] = data_->qvel[sensor.vibration_dofs[index]];
            if (sensor.vibration_needs_load) {
                const int joint_id = sensor.vibration_joint_ids[index];
                const int body_id = model_->jnt_bodyid[joint_id];
                mjtNum spatial[6];
                mju_transformSpatial(spatial, data_->cfrc_int + 6 * body_id, 1, data_->xanchor + 3 * joint_id,
                    data_->subtree_com + 3 * model_->body_rootid[body_id], nullptr);
                sensor.vibration_load[index] = mju_dot3(spatial, data_->xaxis + 3 * joint_id);
            }
        }
        // Every model gets the sensor orientation of this step (the same as the
        // truth's); a model with a mode in world axes rotates it into the
        // sensor axes, the others ignore it. The loads are zeros for a model
        // without a load gain, which ignores them.
        sa::Wrench vibration;
        std::string vibration_error;
        const bool stepped = sensor.vibration->step(local_time_ns, sensor.vibration_velocity, sensor.vibration_load,
            truth.orientation_world_to_sensor, vibration, vibration_error);
        if (!stepped) {
            throw std::runtime_error("sensor " + sensor.name + " vibration failed: " + vibration_error);
        }
        truth.wrench.force.x += vibration.force.x;
        truth.wrench.force.y += vibration.force.y;
        truth.wrench.force.z += vibration.force.z;
        truth.wrench.torque.x += vibration.torque.x;
        truth.wrench.torque.y += vibration.torque.y;
        truth.wrench.torque.z += vibration.torque.z;
    }

    sa::ForceTorqueSample sample;
    std::string error;
    if (!sensor.force_torque_adapter->step(truth, sample, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = sample.updated;
    if (sample.updated) {
        sensor.reading.has_sample = true;
        sensor.reading.has_wrench = true;
        sensor.reading.sample_time_usec = first_step_time_usec_ + sample.sample_time_ns / 1000;
        sensor.reading.force = {sample.wrench.force.x, sample.wrench.force.y, sample.wrench.force.z};
        sensor.reading.torque = {sample.wrench.torque.x, sample.wrench.torque.y, sample.wrench.torque.z};
    }
}

void MujocoSensorStage::step_imu(Sensor& sensor, std::uint64_t local_time_ns)
{
    // Sensor origin and axes in the world: the body pose composed with the mount.
    const mjtNum* body_rotation = data_->xmat + 9 * sensor.body_id;
    mjtNum origin[3];
    mju_mulMatVec(origin, body_rotation, sensor.mount_position, 3, 3);
    mju_addTo3(origin, data_->xpos + 3 * sensor.body_id);
    mjtNum rotation[9];  // world <- sensor
    mju_mulMatMat(rotation, body_rotation, sensor.mount_rotation, 3, 3, 3);

    // Velocity and acceleration of the body at the sensor point (world axes).
    // cvel and cacc are given at the subtree COM of the root; cacc includes
    // -gravity, so the classical acceleration below is the specific force an
    // ideal accelerometer measures: a = a_spatial(p) + w x v(p), the same as
    // mj_objectAcceleration.
    const mjtNum* com = data_->subtree_com + 3 * sensor.root_id;
    mjtNum velocity[6], acceleration[6];
    mju_transformSpatial(velocity, data_->cvel + 6 * sensor.body_id, 0, origin, com, nullptr);
    mju_transformSpatial(acceleration, data_->cacc + 6 * sensor.body_id, 0, origin, com, nullptr);
    mjtNum coriolis[3];
    mju_cross(coriolis, velocity, velocity + 3);
    mjtNum specific_force_world[3];
    mju_add3(specific_force_world, acceleration + 3, coriolis);

    mjtNum angular_velocity[3], specific_force[3];
    mju_mulMatTVec3(angular_velocity, rotation, velocity);
    mju_mulMatTVec3(specific_force, rotation, specific_force_world);

    sa::ImuTruth truth;
    truth.sim_time_ns = local_time_ns;
    truth.angular_velocity = {angular_velocity[0], angular_velocity[1], angular_velocity[2]};
    truth.specific_force = {specific_force[0], specific_force[1], specific_force[2]};
    mjtNum q[4];
    mju_mat2Quat(q, rotation);  // sensor -> world
    truth.orientation_world_to_sensor = {q[0], -q[1], -q[2], -q[3]};
    truth.gravity_world = {model_->opt.gravity[0], model_->opt.gravity[1], model_->opt.gravity[2]};

    sa::ImuSample sample;
    std::string error;
    if (!sensor.imu_adapter->step(truth, sample, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = sample.gyro.updated || sample.accel.updated;
    if (sample.gyro.updated) {
        sensor.gyro_sampled = true;
        sensor.reading.angular_velocity = {sample.gyro.value.x, sample.gyro.value.y, sample.gyro.value.z};
        sensor.reading.sample_time_usec = first_step_time_usec_ + sample.gyro.sample_time_ns / 1000;
    }
    if (sample.accel.updated) {
        sensor.accel_sampled = true;
        sensor.reading.linear_acceleration = {sample.accel.value.x, sample.accel.value.y, sample.accel.value.z};
        sensor.reading.sample_time_usec = first_step_time_usec_ + sample.accel.sample_time_ns / 1000;
    }
    // Published once both the gyroscope and the accelerometer have measured.
    sensor.reading.has_imu = sensor.gyro_sampled && sensor.accel_sampled;
    sensor.reading.has_sample = sensor.reading.has_imu;
}

void MujocoSensorStage::mount_pose(const Sensor& sensor, double origin[3], double rotation[9]) const
{
    // The body pose composed with the mount: origin in the world, and the
    // rotation world <- sensor (row-major).
    const mjtNum* body_rotation = data_->xmat + 9 * sensor.body_id;
    mju_mulMatVec(origin, body_rotation, sensor.mount_position, 3, 3);
    mju_addTo3(origin, data_->xpos + 3 * sensor.body_id);
    mju_mulMatMat(rotation, body_rotation, sensor.mount_rotation, 3, 3, 3);
}

void MujocoSensorStage::step_mag(Sensor& sensor, std::uint64_t local_time_ns)
{
    mjtNum origin[3], rotation[9];
    mount_pose(sensor, origin, rotation);
    // The earth field in NED from intensity, declination and inclination,
    // then NWU (x north, y west, z up), then the sensor axes.
    const double f = world_.magnetic_intensity_nT;
    const double d = world_.magnetic_declination_deg * kDegToRad;
    const double i = world_.magnetic_inclination_deg * kDegToRad;
    const mjtNum field_world[3] = {
        f * std::cos(i) * std::cos(d),
        -f * std::cos(i) * std::sin(d),
        -f * std::sin(i)};
    mjtNum field[3];
    mju_mulMatTVec3(field, rotation, field_world);

    sa::MagTruth truth;
    truth.sim_time_ns = local_time_ns;
    truth.magnetic_field = {field[0], field[1], field[2]};
    truth.magnetic_field_world = {field_world[0], field_world[1], field_world[2]};
    mjtNum q[4];
    mju_mat2Quat(q, rotation);  // sensor -> world
    truth.orientation_world_to_sensor = {q[0], -q[1], -q[2], -q[3]};

    sa::MagSample sample;
    std::string error;
    if (!sensor.mag_adapter->step(truth, sample, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = sample.updated;
    if (sample.updated) {
        sensor.reading.has_sample = true;
        sensor.reading.has_magnetic_field = true;
        sensor.reading.sample_time_usec = first_step_time_usec_ + sample.sample_time_ns / 1000;
        sensor.reading.magnetic_field_nT = {sample.value.x, sample.value.y, sample.value.z};
    }
}

void MujocoSensorStage::step_baro(Sensor& sensor, std::uint64_t local_time_ns)
{
    mjtNum origin[3], rotation[9];
    mount_pose(sensor, origin, rotation);
    sa::BaroTruth truth;
    truth.sim_time_ns = local_time_ns;
    truth.altitude_m = world_.altitude_m + origin[2];
    truth.sea_level_pressure_pa = world_.sea_level_pressure_pa;
    truth.sea_level_temperature_c = world_.sea_level_temperature_c;

    sa::BaroSample sample;
    std::string error;
    if (!sensor.baro_adapter->step(truth, sample, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = sample.updated;
    if (sample.updated) {
        sensor.reading.has_sample = true;
        sensor.reading.has_pressure = true;
        sensor.reading.sample_time_usec = first_step_time_usec_ + sample.sample_time_ns / 1000;
        sensor.reading.pressure_pa = sample.pressure_pa;
    }
}

void MujocoSensorStage::step_gps(Sensor& sensor, std::uint64_t local_time_ns)
{
    mjtNum origin[3], rotation[9];
    mount_pose(sensor, origin, rotation);
    // Velocity of the antenna point (world axes, NWU): cvel moved to the point.
    mjtNum velocity[6];
    mju_transformSpatial(velocity, data_->cvel + 6 * sensor.body_id, 0, origin,
        data_->subtree_com + 3 * sensor.root_id, nullptr);

    sa::GpsTruth truth;
    truth.sim_time_ns = local_time_ns;
    truth.position_nwu = {origin[0], origin[1], origin[2]};
    truth.velocity_nwu = {velocity[3], velocity[4], velocity[5]};
    const auto geodetic = nwu_to_geodetic(world_, origin);
    truth.position = {geodetic[0], geodetic[1], geodetic[2]};

    sa::GpsSample sample;
    std::string error;
    if (!sensor.gps_adapter->step(truth, sample, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = sample.updated;
    if (sample.updated) {
        sensor.reading.has_sample = true;
        sensor.reading.has_fix = true;
        sensor.reading.sample_time_usec = first_step_time_usec_ + sample.sample_time_ns / 1000;
        auto& fix = sensor.reading.fix;
        fix.latitude_deg = sample.position.latitude_deg;
        fix.longitude_deg = sample.position.longitude_deg;
        fix.altitude_m = sample.position.altitude_m;
        fix.velocity_nwu = {sample.velocity_nwu.x, sample.velocity_nwu.y, sample.velocity_nwu.z};
        fix.horizontal_accuracy_m = sample.horizontal_accuracy_m;
        fix.vertical_accuracy_m = sample.vertical_accuracy_m;
        fix.fix_type = sample.fix_type;
    }
}

sa::SensorPoseTruth MujocoSensorStage::sensor_pose(const Sensor& sensor, std::uint64_t local_time_ns) const
{
    // Sensor pose in the world: the body pose composed with the mount (the
    // same pose the ray caster casts from).
    const mjtNum* body_rotation = data_->xmat + 9 * sensor.body_id;
    mjtNum origin[3];
    mju_mulMatVec(origin, body_rotation, sensor.mount_position, 3, 3);
    mju_addTo3(origin, data_->xpos + 3 * sensor.body_id);
    mjtNum rotation[9];  // world <- sensor
    mju_mulMatMat(rotation, body_rotation, sensor.mount_rotation, 3, 3, 3);

    sa::SensorPoseTruth truth;
    truth.sim_time_ns = local_time_ns;
    truth.position_world = {origin[0], origin[1], origin[2]};
    mjtNum q[4];
    mju_mat2Quat(q, rotation);  // sensor -> world
    truth.orientation_world_to_sensor = {q[0], -q[1], -q[2], -q[3]};
    return truth;
}

void MujocoSensorStage::step_rangefinder(Sensor& sensor, std::uint64_t local_time_ns)
{
    const auto truth = sensor_pose(sensor, local_time_ns);
    sa::RangeSample sample;
    std::string error;
    if (!sensor.rangefinder_adapter->step(truth, sample, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = sample.updated;
    if (!sample.updated) {
        return;
    }
    sensor.reading.has_sample = true;
    sensor.reading.has_range = true;
    sensor.reading.sample_time_usec = first_step_time_usec_ + sample.sample_time_ns / 1000;
    sensor.reading.range.radiation_type = static_cast<std::uint8_t>(sample.radiation_type);
    sensor.reading.range.field_of_view = sample.field_of_view;
    sensor.reading.range.min_range = sample.min_range;
    sensor.reading.range.max_range = sample.max_range;
    sensor.reading.range.range = sample.range;
    sensor.reading.range.variance = sample.variance;
}

void MujocoSensorStage::step_depth_camera(Sensor& sensor, std::uint64_t local_time_ns)
{
    const auto truth = sensor_pose(sensor, local_time_ns);
    sa::DepthImage image;
    std::string error;
    if (!sensor.depth_camera_adapter->step(truth, image, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = image.updated;
    if (!image.updated) {
        return;
    }
    auto reading = std::make_shared<runtime::DepthImageReading>();
    reading->width = image.width;
    reading->height = image.height;
    reading->planar = image.depth_type == sa::DepthType::kPlanar;
    const std::size_t count = static_cast<std::size_t>(image.width) * image.height;
    if (image.data != nullptr) {
        reading->depths.assign(image.data, image.data + count);
    }
    reading->info.width = image.info.width;
    reading->info.height = image.info.height;
    reading->info.distortion_model = image.info.distortion_model;
    reading->info.d = image.info.d;
    reading->info.k = image.info.k;
    reading->info.r = image.info.r;
    reading->info.p = image.info.p;
    sensor.reading.has_sample = true;
    sensor.reading.sample_time_usec = first_step_time_usec_ + image.sample_time_ns / 1000;
    sensor.reading.depth_image = std::move(reading);
}

void MujocoSensorStage::step_rgb_camera(Sensor& sensor, std::uint64_t local_time_ns)
{
    const auto truth = sensor_pose(sensor, local_time_ns);
    sa::RgbImages images;
    std::string error;
    if (!sensor.rgb_camera_adapter->step(truth, images, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    bool updated = false;
    for (std::uint32_t i = 0; i < images.count; ++i) {
        updated = updated || images.images[i].updated;
    }
    sensor.reading.updated = updated;
    if (!updated) {
        return;
    }
    auto reading = std::make_shared<runtime::RgbImagesReading>();
    reading->cameras.reserve(images.count);
    for (std::uint32_t i = 0; i < images.count; ++i) {
        const auto& image = images.images[i];
        runtime::RgbCameraImageReading camera;
        camera.camera_name = image.camera_name;
        camera.width = image.width;
        camera.height = image.height;
        // Rows may be padded (step); keep width * 3 bytes per row.
        const std::size_t row = static_cast<std::size_t>(image.width) * 3;
        camera.rgb.resize(row * image.height);
        for (std::uint32_t v = 0; v < image.height; ++v) {
            std::copy_n(image.data + static_cast<std::size_t>(v) * image.step, row,
                camera.rgb.data() + static_cast<std::size_t>(v) * row);
        }
        camera.info.width = image.info.width;
        camera.info.height = image.info.height;
        camera.info.distortion_model = image.info.distortion_model;
        camera.info.d = image.info.d;
        camera.info.k = image.info.k;
        camera.info.r = image.info.r;
        camera.info.p = image.info.p;
        reading->cameras.push_back(std::move(camera));
    }
    sensor.reading.has_sample = true;
    sensor.reading.sample_time_usec = first_step_time_usec_ + images.images[0].sample_time_ns / 1000;
    sensor.reading.rgb_images = std::move(reading);
}

void MujocoSensorStage::step_lidar(Sensor& sensor, std::uint64_t local_time_ns)
{
    const auto truth = sensor_pose(sensor, local_time_ns);
    sa::LidarScan scan;
    std::string error;
    if (!sensor.lidar_adapter->step(truth, scan, error)) {
        throw std::runtime_error("sensor " + sensor.name + " failed: " + error);
    }
    sensor.reading.updated = scan.updated;
    if (!scan.updated) {
        return;
    }
    auto reading = std::make_shared<runtime::LidarScanReading>();
    reading->angle_min = scan.angle_min;
    reading->angle_max = scan.angle_max;
    reading->angle_increment = scan.angle_increment;
    reading->vertical_angle_min = scan.vertical_angle_min;
    reading->vertical_angle_max = scan.vertical_angle_max;
    reading->vertical_angle_increment = scan.vertical_angle_increment;
    reading->horizontal_count = scan.horizontal_count;
    reading->vertical_count = scan.vertical_count;
    reading->time_increment = scan.time_increment;
    reading->scan_time = scan.scan_time;
    reading->range_min = scan.range_min;
    reading->range_max = scan.range_max;
    const std::size_t count =
        static_cast<std::size_t>(scan.horizontal_count) * scan.vertical_count;
    if (count > 0 && scan.ranges != nullptr) {
        reading->ranges.assign(scan.ranges, scan.ranges + count);
    }
    if (count > 0 && scan.intensities != nullptr) {
        reading->intensities.assign(scan.intensities, scan.intensities + count);
    }
    if (scan.points != nullptr) {
        reading->points.reserve(scan.point_count);
        for (std::uint32_t i = 0; i < scan.point_count; ++i) {
            const auto& point = scan.points[i];
            reading->points.push_back(
                {point.x, point.y, point.z, point.intensity, point.ring, point.time_offset});
        }
    }
    sensor.reading.has_sample = true;
    // ROS LaserScan and PointCloud2: the stamp is the time of the first ray.
    sensor.reading.sample_time_usec = first_step_time_usec_ + scan.sample_time_ns / 1000;
    sensor.reading.scan = std::move(reading);
}

void MujocoSensorStage::step(runtime::RobotState& state)
{
    if (steps_ == 0) {
        first_step_time_usec_ = state.sample_time_usec;
    } else if (state.sample_time_usec != first_step_time_usec_ + steps_ * physics_step_usec_) {
        throw std::runtime_error("sensor stage: the Runtime time did not advance by one physics step");
    }
    const std::uint64_t local_time_ns = steps_ * physics_step_usec_ * 1000;
    ++steps_;

    if (needs_dynamics_) {
        // Forces at the state after the step: mj_step computed them for the
        // state before it. Both calls only recompute derived quantities.
        mj_forward(model_, data_);
        // mj_forward gives the explicit acceleration. With the implicit
        // integrators, the step applied an acceleration in which damping and
        // other velocity-dependent forces are treated implicitly, and the two
        // differ a lot under strong velocity feedback (issue #56). The
        // accelerations of the truth (cacc, cfrc_int) must be those that moved
        // the state: the change of velocity over the step. The stage runs
        // after every physics step, so the previous velocity is one step old.
        if (has_previous_qvel_) {
            const mjtNum h = model_->opt.timestep;
            for (int dof = 0; dof < model_->nv; ++dof) {
                data_->qacc[dof] = (data_->qvel[dof] - previous_qvel_[static_cast<std::size_t>(dof)]) / h;
            }
        }
        mj_rnePostConstraint(model_, data_);
    } else if (needs_kinematics_) {
        // Geom poses and touch forces at the state after the step.
        mj_forward(model_, data_);
    }
    if (ray_world_ != nullptr) {
        // After the step and before any sensor of it casts (RCP-050).
        std::string error;
        if (!ray_world_->begin_step(error)) {
            throw std::runtime_error("sensor stage: ray caster world: " + error);
        }
    }

    state.sensor_readings.clear();
    state.sensor_readings.reserve(sensors_.size());
    for (auto& sensor : sensors_) {
        if (sensor->force_torque) {
            step_force_torque(*sensor, local_time_ns);
        } else if (sensor->touch_adapter) {
            step_touch(*sensor, local_time_ns);
        } else if (sensor->imu) {
            step_imu(*sensor, local_time_ns);
        } else if (sensor->lidar) {
            step_lidar(*sensor, local_time_ns);
        } else if (sensor->rangefinder) {
            step_rangefinder(*sensor, local_time_ns);
        } else if (sensor->depth_camera) {
            step_depth_camera(*sensor, local_time_ns);
        } else if (sensor->rgb_camera) {
            step_rgb_camera(*sensor, local_time_ns);
        } else if (sensor->mag) {
            step_mag(*sensor, local_time_ns);
        } else if (sensor->baro) {
            step_baro(*sensor, local_time_ns);
        } else if (sensor->gps) {
            step_gps(*sensor, local_time_ns);
        } else {
            step_joint(*sensor, local_time_ns);
        }
        state.sensor_readings.push_back(sensor->reading);
    }
    previous_qvel_.assign(data_->qvel, data_->qvel + model_->nv);
    has_previous_qvel_ = true;
}

void MujocoSensorStage::reset()
{
    steps_ = 0;
    first_step_time_usec_ = 0;
    previous_qvel_.clear();
    has_previous_qvel_ = false;
    for (auto& sensor : sensors_) {
        std::string error;
        bool reset = false;
        if (sensor->force_torque) {
            reset = sensor->force_torque_adapter->reset(error)
                && (!sensor->vibration || sensor->vibration->reset(error));
        } else if (sensor->touch_adapter) {
            reset = sensor->touch_adapter->reset(error);
        } else if (sensor->imu) {
            reset = sensor->imu_adapter->reset(error);
        } else if (sensor->lidar) {
            reset = sensor->lidar_adapter->reset(error);
        } else if (sensor->rangefinder) {
            reset = sensor->rangefinder_adapter->reset(error);
        } else if (sensor->depth_camera) {
            reset = sensor->depth_camera_adapter->reset(error);
        } else if (sensor->rgb_camera) {
            reset = sensor->rgb_camera_adapter->reset(error);
        } else if (sensor->mag) {
            reset = sensor->mag_adapter->reset(error);
        } else if (sensor->baro) {
            reset = sensor->baro_adapter->reset(error);
        } else if (sensor->gps) {
            reset = sensor->gps_adapter->reset(error);
        } else {
            reset = sensor->joint_adapter->reset(error);
        }
        sensor->gyro_sampled = false;
        sensor->accel_sampled = false;
        if (!reset) {
            throw std::runtime_error("sensor " + sensor->name + " reset failed: " + error);
        }
        const auto name = sensor->reading.sensor_name;
        const auto mount = sensor->reading.mount_name;
        sensor->reading = {};
        sensor->reading.sensor_name = name;
        sensor->reading.mount_name = mount;
    }
}


namespace {

namespace state = runtime::state;

template<class T, class Visit>
void payload(const HakoRobotRuntimeStateIo& io, const char* name,
    std::shared_ptr<const T>& field, Visit visit)
{
    bool present = static_cast<bool>(field);
    if (!state::value(io, name, present)) {
        if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
            field.reset();
        }
        return;
    }
    if (state::reads(io)) {
        T reading;
        visit(reading);
        if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
            field = std::make_shared<T>(std::move(reading));
        }
    } else {
        // The I/O contract only reads immutable samples in these modes.
        visit(const_cast<T&>(*field));
    }
}

constexpr std::uint64_t max_pixels = 16 * 1024 * 1024;

void scan_state(const HakoRobotRuntimeStateIo& io, runtime::LidarScanReading& scan)
{
    state::value(io, "angle_min", scan.angle_min);
    state::value(io, "angle_max", scan.angle_max);
    state::value(io, "angle_increment", scan.angle_increment);
    state::value(io, "vertical_angle_min", scan.vertical_angle_min);
    state::value(io, "vertical_angle_max", scan.vertical_angle_max);
    state::value(io, "vertical_angle_increment", scan.vertical_angle_increment);
    const auto h = state::value(io, "horizontal_count", scan.horizontal_count, max_pixels);
    const auto v = state::value(io, "vertical_count", scan.vertical_count, h ? max_pixels / h : 0);
    const auto cells = h * v;
    state::value(io, "time_increment", scan.time_increment);
    state::value(io, "scan_time", scan.scan_time);
    state::value(io, "range_min", scan.range_min);
    state::value(io, "range_max", scan.range_max);
    const auto ranges = state::list(io, "ranges", scan.ranges, cells);
    const auto intensities = state::list(io, "intensities", scan.intensities, cells);
    if (!cells || (ranges && ranges != cells) || (intensities && intensities != cells)) {
        state::refuse(io, "the scan dimensions do not match its grids");
    }
    std::uint64_t count = scan.points.size();
    count = state::value(io, "points", count, cells);
    if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
        scan.points.resize(count);
    }
    for (std::size_t i = 0; i < count; ++i) {
        runtime::LidarPointReading unused;
        auto& point = io.mode == HAKO_ROBOT_RUNTIME_STATE_CHECK ? unused : scan.points[i];
        state::value(io, "x", point.x);
        state::value(io, "y", point.y);
        state::value(io, "z", point.z);
        state::value(io, "intensity", point.intensity);
        state::value(io, "ring", point.ring, v ? std::min<std::uint64_t>(v - 1, UINT16_MAX) : 0);
        state::value(io, "time_offset", point.time_offset);
    }
}

void camera_state(const HakoRobotRuntimeStateIo& io, runtime::CameraInfoReading& info)
{
    state::value(io, "info_width", info.width, max_pixels);
    state::value(io, "info_height", info.height, max_pixels);
    state::text(io, "distortion_model", info.distortion_model, 256);
    state::list(io, "d", info.d, 1024);
    io.bytes(io.context, "k", info.k.data(), sizeof(info.k));
    io.bytes(io.context, "r", info.r.data(), sizeof(info.r));
    io.bytes(io.context, "p", info.p.data(), sizeof(info.p));
}

template<class Image>
std::uint64_t image_size(const HakoRobotRuntimeStateIo& io, Image& image, std::uint64_t remaining)
{
    const auto width = state::value(io, "width", image.width, remaining);
    const auto height = state::value(io, "height", image.height, width ? remaining / width : 0);
    if (!width || !height) {
        state::refuse(io, "the image has no pixels");
    }
    return width * height;
}

void reading_state(const HakoRobotRuntimeStateIo& io, runtime::SensorReading& reading)
{
    state::value(io, "has_sample", reading.has_sample);
    state::value(io, "updated", reading.updated);
    state::value(io, "sample_time_usec", reading.sample_time_usec, INT64_MAX);
    state::value(io, "position", reading.position);
    state::value(io, "velocity", reading.velocity);
    state::value(io, "has_effort", reading.has_effort);
    state::value(io, "effort", reading.effort);
    state::value(io, "has_wrench", reading.has_wrench);
    io.bytes(io.context, "force", reading.force.data(), sizeof(reading.force));
    io.bytes(io.context, "torque", reading.torque.data(), sizeof(reading.torque));
    state::value(io, "has_imu", reading.has_imu);
    io.bytes(io.context, "angular_velocity", reading.angular_velocity.data(), sizeof(reading.angular_velocity));
    io.bytes(io.context, "linear_acceleration", reading.linear_acceleration.data(), sizeof(reading.linear_acceleration));
    payload(io, "scan", reading.scan, [&](auto& scan) { scan_state(io, scan); });
    state::value(io, "has_range", reading.has_range);
    state::value(io, "radiation_type", reading.range.radiation_type, 2);
    state::value(io, "field_of_view", reading.range.field_of_view);
    state::value(io, "min_range", reading.range.min_range);
    state::value(io, "max_range", reading.range.max_range);
    state::value(io, "range", reading.range.range);
    state::value(io, "variance", reading.range.variance);
    state::value(io, "has_touch", reading.has_touch);
    state::value(io, "pressed", reading.pressed);
    state::value(io, "has_force", reading.has_force);
    state::value(io, "contact_force", reading.contact_force);
    state::value(io, "has_magnetic_field", reading.has_magnetic_field);
    io.bytes(io.context, "magnetic_field_nT", reading.magnetic_field_nT.data(), sizeof(reading.magnetic_field_nT));
    state::value(io, "has_pressure", reading.has_pressure);
    state::value(io, "pressure_pa", reading.pressure_pa);
    payload(io, "rgb_images", reading.rgb_images, [&](auto& rig) {
        std::uint64_t count = rig.cameras.size();
        count = state::value(io, "cameras", count, 256);
        if (!count) {
            state::refuse(io, "the rig has no cameras");
        }
        if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
            rig.cameras.resize(count);
        }
        auto remaining = max_pixels;
        for (std::size_t i = 0; i < count; ++i) {
            runtime::RgbCameraImageReading unused;
            auto& camera = io.mode == HAKO_ROBOT_RUNTIME_STATE_CHECK ? unused : rig.cameras[i];
            state::text(io, "camera_name", camera.camera_name, 4096);
            const auto pixels = image_size(io, camera, remaining);
            remaining -= pixels;
            if (state::list(io, "rgb", camera.rgb, pixels * 3) != pixels * 3) {
                state::refuse(io, "the RGB buffer does not match the image");
            }
            camera_state(io, camera.info);
        }
    });
    payload(io, "depth_image", reading.depth_image, [&](auto& image) {
        const auto pixels = image_size(io, image, max_pixels);
        state::value(io, "planar", image.planar);
        const auto count = state::list(io, "depths", image.depths, pixels);
        if (count && count != pixels) {
            state::refuse(io, "the depth buffer does not match the image");
        }
        camera_state(io, image.info);
    });
    state::value(io, "has_fix", reading.has_fix);
    state::value(io, "latitude_deg", reading.fix.latitude_deg);
    state::value(io, "longitude_deg", reading.fix.longitude_deg);
    state::value(io, "altitude_m", reading.fix.altitude_m);
    io.bytes(io.context, "velocity_nwu", reading.fix.velocity_nwu.data(), sizeof(reading.fix.velocity_nwu));
    state::value(io, "horizontal_accuracy_m", reading.fix.horizontal_accuracy_m);
    state::value(io, "vertical_accuracy_m", reading.fix.vertical_accuracy_m);
    state::value(io, "fix_type", reading.fix.fix_type, 3);
}

} // namespace

void MujocoSensorStage::settings(const HakoRobotRuntimeSettings& out) const
{
    state::setting(out, "world.has_origin", world_.has_origin);
    state::setting(out, "world.latitude_deg", world_.latitude_deg);
    state::setting(out, "world.longitude_deg", world_.longitude_deg);
    state::setting(out, "world.altitude_m", world_.altitude_m);
    state::setting(out, "world.has_magnetic_field", world_.has_magnetic_field);
    state::setting(out, "world.magnetic_intensity_nT", world_.magnetic_intensity_nT);
    state::setting(out, "world.magnetic_declination_deg", world_.magnetic_declination_deg);
    state::setting(out, "world.magnetic_inclination_deg", world_.magnetic_inclination_deg);
    state::setting(out, "world.sea_level_pressure_pa", world_.sea_level_pressure_pa);
    state::setting(out, "world.sea_level_temperature_c", world_.sea_level_temperature_c);
    state::setting(out, "ray_provider", ray_provider_);
    out.count(out.context, "sensors", sensors_.size());
    for (std::size_t i = 0; i < sensors_.size(); ++i) {
        const auto& sensor = *sensors_[i];
        const auto prefix = "sensors." + std::to_string(i);
        state::setting(out, (prefix + ".type").c_str(), sensor.type);
        state::setting(out, (prefix + ".implementation").c_str(), sensor.implementation);
        state::setting(out, (prefix + ".body_id").c_str(), sensor.body_id);
        state::setting(out, (prefix + ".joint_id").c_str(), sensor.joint_id);
        state::setting(out, (prefix + ".touch_id").c_str(), sensor.touch_id);
        state::setting(out, (prefix + ".exclude_body_id").c_str(), sensor.exclude_body_id);
        state::setting(out, (prefix + ".measures_torque").c_str(), sensor.measures_torque);
        for (std::size_t j = 0; j < 3; ++j) {
            state::setting(out, (prefix + ".position_m." + std::to_string(j)).c_str(), sensor.mount_position[j]);
            state::setting(out, (prefix + ".orientation_deg." + std::to_string(j)).c_str(), sensor.orientation_deg[j]);
        }
        const auto joints = prefix + ".vibration_joints";
        out.count(out.context, joints.c_str(), sensor.vibration_joint_ids.size());
        for (std::size_t j = 0; j < sensor.vibration_joint_ids.size(); ++j) {
            state::setting(out, (joints + "." + std::to_string(j)).c_str(), sensor.vibration_joint_ids[j]);
        }
    }
}

void MujocoSensorStage::state(const HakoRobotRuntimeStateIo& io)
{
    if (!state::matches(io, "sensors", sensors_.size())) {
        return;
    }
    const auto steps = state::value(io, "steps", steps_, UINT64_MAX / 1000 / physics_step_usec_);
    state::value(io, "first_step_time_usec", first_step_time_usec_,
        steps ? INT64_MAX - (steps - 1) * physics_step_usec_ : 0);
    const auto previous = state::value(io, "has_previous_qvel", has_previous_qvel_);
    const auto count = state::list(io, "previous_qvel", previous_qvel_, previous ? model_->nv : 0);
    if (previous != (steps != 0) || count != (previous ? static_cast<std::size_t>(model_->nv) : 0)) {
        state::refuse(io, "the velocity history does not match the sensor steps");
    }
    for (auto& sensor : sensors_) {
        state::value(io, "gyro_sampled", sensor->gyro_sampled);
        state::value(io, "accel_sampled", sensor->accel_sampled);
    }
}

void MujocoSensorStage::sensor_parts(const HakoRobotRuntimeStateParts& parts)
{
    for (auto& sensor : sensors_) {
        const auto visit = [&](const std::string& name, sa::ISensorState* object, bool reading) {
            if (!object) {
                const auto reason = "implementation " + sensor->implementation + " provides no state for " + name;
                parts.refuse(parts.context, "sensor", name.c_str(), reason.c_str());
                return;
            }
            const auto info = object->info();
            if (!info.type || !info.type[0] || !info.version) {
                const auto reason = "implementation " + sensor->implementation + " has invalid state information";
                parts.refuse(parts.context, "sensor", name.c_str(), reason.c_str());
                return;
            }
            state::settings(parts, "sensor", name.c_str(), [&](const auto& out) {
                runtime::SensorSettings adapter(out);
                object->settings(adapter);
            });
            state::part(parts, "sensor", name.c_str(), info.type, info.version,
                [&](const auto& io) {
                    runtime::SensorStateIo adapter(io);
                    object->state(adapter);
                    if (reading) {
                        reading_state(io, sensor->reading);
                    }
                }, [&] { object->loaded(); });
            if (info.noise) {
                state::part(parts, "noise", name.c_str(), info.type, info.version,
                    [&](const auto& io) {
                        runtime::SensorStateIo adapter(io);
                        object->noise(adapter);
                    }, [] {});
            }
        };
        visit(sensor->name, sensor->adapter_state, true);
        if (sensor->vibration) {
            visit(sensor->name + "/vibration", sensor->vibration_state, false);
        }
    }
}

void MujocoSensorStage::restore_readings(runtime::RobotState& snapshot) const
{
    snapshot.sensor_readings.clear();
    if (steps_) {
        for (const auto& sensor : sensors_) {
            snapshot.sensor_readings.push_back(sensor->reading);
        }
    }
}

} // namespace hakoniwa::robot_runtime::adapters::mujoco
