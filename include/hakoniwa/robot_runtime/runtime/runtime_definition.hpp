#pragma once

#include "types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace hakoniwa::robot_runtime::runtime {

struct RuntimeInitialBodyPoseConfig {
    std::string mjcf_freejoint;
    Vector3State position;
    std::array<double, 3> rpy_rad {0.0, 0.0, 0.0};
};

struct RuntimePersonSeatConfig {
    std::string name;
    Vector3State offset;
};

struct RuntimePersonVehicleConfig {
    std::string name;
    std::string mjcf_freejoint;
    std::vector<RuntimePersonSeatConfig> seats;
};

/** Initial world yaw of a PersonStep-controlled articulated person. */
struct RuntimePersonInitialPoseConfig {
    std::string name;
    double yaw_rad {0.0};
};

struct RuntimeActuatorConfig {
    std::string component_id;
    std::string component_type;
    std::string config_path;
    std::string pdu_robot;
    std::string pdu_name;
    std::string joint_name;
    std::string mujoco_actuator_name;
    ActuatorCommandType command_type {ActuatorCommandType::Position};
    ActuatorLimits limits {};
    double update_rate_hz {0.0};
    std::uint64_t command_timeout_usec {0};
};

struct RuntimeJointStateBinding {
    std::string joint_name;
    std::string actuator_id;
};

struct RuntimeStateOutputConfig {
    std::string component_id;
    std::string config_path;
    std::string pdu_robot;
    std::string pdu_name;
    double update_rate_hz {0.0};
    std::vector<RuntimeJointStateBinding> joints;
};

struct RuntimeMultiDofBodyBinding {
    std::string name;
    std::string state_id;
    std::string mjcf_freejoint;
};

struct RuntimeMultiDofStateOutputConfig {
    std::string component_id;
    std::string config_path;
    std::string pdu_robot;
    std::string pdu_name;
    std::string frame_id;
    double update_rate_hz {0.0};
    std::vector<RuntimeMultiDofBodyBinding> bodies;
};

struct RuntimeTrajectoryBinding {
    std::string joint_name;
    std::string actuator_id;
};

struct RuntimeTrajectoryControllerConfig {
    std::string component_id;
    std::string config_path;
    std::string pdu_robot;
    std::string pdu_name;
    double update_rate_hz {0.0};
    std::vector<RuntimeTrajectoryBinding> joints;
};

#if defined(HAKONIWA_ROBOT_RUNTIME_ENABLE_CONTROLLER_PLUGIN) && HAKONIWA_ROBOT_RUNTIME_ENABLE_CONTROLLER_PLUGIN
/**
 * Controller backed by a controller plugin (kind "controller", type "plugin";
 * include/hakoniwa/robot_runtime/plugin/controller_plugin.h).
 */
struct RuntimePluginControllerConfig {
    std::string component_id;
    std::string config_path;           ///< the component config file
    std::string plugin_path;           ///< resolved shared library path
    std::string plugin_config_path;    ///< resolved plugin config; empty when not given
    std::vector<std::string> actuator_ids;  ///< joints passed to the plugin, in this order
    std::int32_t priority {10};        ///< Arbiter priority (trajectory controllers use 10)
    std::string joint_state_source {"truth"};  ///< "truth" ("observed" is not implemented yet)
    /// Sensor output PDUs passed to the plugin ("pdus"), in this order.
    std::vector<std::string> pdu_names;
    /// Their message types, filled from the sensor outputs after loading.
    std::vector<std::string> pdu_types;
    bool stop_on_error {true};         ///< an Error status ends the run
};
#endif

struct RuntimeManualAxisBinding {
    std::size_t axis_index {0};
    std::string joint_name;
    std::string actuator_id;
    double velocity_per_sec {0.0};
    bool invert {false};
};

struct RuntimeManualBankConfig {
    std::string id;
    std::optional<std::size_t> select_button_index;
    std::vector<RuntimeManualAxisBinding> bindings;
};

struct RuntimeManualControllerConfig {
    std::string component_id;
    std::string config_path;
    std::string pdu_robot;
    std::string pdu_name;
    std::uint64_t input_timeout_usec {0};
    double update_rate_hz {0.0};
    double deadzone {0.0};
    double expo {0.0};
    std::size_t joy_axis_count {0};
    std::size_t joy_button_count {0};
    std::size_t manual_enable_button_index {0};
    std::vector<RuntimeManualBankConfig> banks;
};

struct RuntimeAckermannGeometry {
    double wheelbase_m {0.0};
    double track_width_m {0.0};
    double wheel_radius_m {0.0};
    double max_steering_angle_rad {0.0};
    double max_wheel_angular_velocity_rad_s {0.0};
};

struct RuntimeAckermannActuatorBindings {
    std::string steering_left;
    std::string steering_right;
    std::string drive_left;
    std::string drive_right;
};

struct RuntimeAckermannControllerConfig {
    std::string component_id;
    std::string config_path;
    std::string pdu_robot;
    std::string pdu_name;
    std::uint64_t input_timeout_usec {0};
    double update_rate_hz {0.0};
    RuntimeAckermannGeometry geometry;
    RuntimeAckermannActuatorBindings actuators;
};

struct RuntimeMirrorContactBodyBinding {
    std::string body_id;
    std::string mjcf_freejoint;
};

struct RuntimeMirrorBodyConfig {
    std::string component_id;
    std::string config_path;
    std::string mirror_id;
    std::string pdu_robot;
    std::string pose_pdu_name;
    std::optional<std::string> velocity_pdu_name;
    MirrorVelocityFrame velocity_frame {MirrorVelocityFrame::World};
    std::string mjcf_freejoint;
    std::vector<RuntimeMirrorContactBodyBinding> contact_bodies;
    bool has_input {true};
};

#if defined(HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE) && HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE
struct RuntimeImpulseCollisionOutputConfig {
    std::string component_id;
    std::string config_path;
    std::string mirror_component_id;
    std::string mirror_id;
    std::string pdu_robot;
    std::string pdu_name;
    double restitution_coefficient {0.3};
    double relative_normal_speed_threshold_mps {0.2};
    std::uint64_t cooldown_usec {100'000};
};
#endif

/** Binding for the sliding friction of named geoms. */
struct RuntimeGeomFrictionConfig {
    std::string component_id;
    std::string config_path;
    std::string pdu_robot;
    std::string pdu_name;
    /**
     * MuJoCo geoms whose sliding friction is set. Which friction wins in a
     * contact is decided by the model (geom priority), not by the Runtime.
     */
    std::vector<std::string> geoms;
    bool ackermann_step {false};
};

/**
 * Resolved Runtime-local definition produced from the declarative manifest.
 *
 * This is not the source manifest document. Paths, component references,
 * message bindings, command types, limits, and controller relationships have
 * already been validated and normalized for Runtime composition.
 */
#if defined(HAKONIWA_ROBOT_RUNTIME_ENABLE_SENSOR) && HAKONIWA_ROBOT_RUNTIME_ENABLE_SENSOR
/** One sensor of a `sensor` component (schemas/components/sensor-instances.schema.json). */
struct RuntimeSensorConfig {
    std::string component_id;
    std::string pdu_robot;
    std::string name;
    std::string type;
    std::string implementation;
    std::string definition_path;     ///< resolved sensor definition file
    bool measures_torque {false};    ///< joint sensor whose definition has "torque"
    bool scans_3d {false};           ///< LiDAR whose definition has more than one vertical sample
    std::string mjcf_joint;          ///< joint mount or touch travel
    std::string mjcf_touch_sensor;   ///< touch force
    std::string mjcf_body;           ///< body mount
    std::array<double, 3> position_m {0.0, 0.0, 0.0};
    std::array<double, 3> orientation_deg {0.0, 0.0, 0.0};  ///< roll, pitch, yaw
    /// RGB camera rigs: the camera names of the definition ("" for a single camera).
    std::vector<std::string> camera_names;
    /// Range sensors: the root body whose subtree the rays never hit. Empty
    /// means the mount body (the sensor housing).
    std::string exclude_mjcf_body;
    /// Force-torque sensors: optional vibration of the moving arm added to the
    /// truth before the adapter (hakoniwa-sensor-adapter force-torque vibration
    /// model of the same implementation). Empty path: none.
    std::string vibration_definition_path;
    /// Model joint name -> MJCF joint whose velocity drives it.
    std::vector<std::pair<std::string, std::string>> vibration_joints;
};

/**
 * Where the simulated world is on the earth (runtime_config.sensors.world).
 * The MuJoCo world axes are NWU (x north, y west, z up) from origin.
 */
struct RuntimeSensorWorld {
    bool has_origin {false};
    double latitude_deg {0.0};
    double longitude_deg {0.0};
    double altitude_m {0.0};              ///< of the world origin, above sea level
    bool has_magnetic_field {false};
    double magnetic_intensity_nT {0.0};
    double magnetic_declination_deg {0.0};  ///< east of true north is positive
    double magnetic_inclination_deg {0.0};  ///< downward is positive
    double sea_level_pressure_pa {101325.0};
    double sea_level_temperature_c {15.0};
    /// Threads the ray caster provider may use for this world, the calling thread included
    /// (sensors.ray_cast.threads); 0 lets the provider choose.
    std::uint32_t ray_cast_threads {0};
};

/** A sensor output (schemas/components/sensor-output.schema.json). */
struct RuntimeSensorOutputConfig {
    std::string component_id;
    std::string pdu_robot;
    std::string pdu_name;
    std::string message_type;        ///< sensor_msgs/JointState or geometry_msgs/WrenchStamped
    std::string camera_info_pdu_name;  ///< sensor_msgs/Image outputs: the CameraInfo channel
    /// sensor_msgs/CompressedImage outputs: one entry per camera of the rig.
    struct CameraChannels {
        std::string camera;          ///< camera name in the rig ("" for a single camera)
        std::string pdu_name;        ///< CompressedImage channel
        std::string camera_info_pdu_name;
    };
    std::vector<CameraChannels> cameras;
    int jpeg_quality {95};
    double update_rate_hz {0.0};
    std::vector<std::string> sensors;
};
#endif

enum class RuntimeServiceType { AckermannStep, PersonStep, Plugin };

struct RuntimeServiceConfig {
    std::string name;
    RuntimeServiceType type;
    std::string pdu_robot;
    bool lockstep {false};
    std::string plugin_library;
    std::string plugin_config_json;
    std::int32_t priority {16};
};

struct RuntimeDefinition {
    std::string model_path;
    std::vector<RuntimeInitialBodyPoseConfig> initial_body_poses;
    std::vector<RuntimePersonInitialPoseConfig> person_initial_poses;
    std::vector<RuntimePersonVehicleConfig> person_vehicles;
    std::vector<RuntimeActuatorConfig> actuators;
    std::vector<RuntimeStateOutputConfig> state_outputs;
    std::vector<RuntimeMultiDofStateOutputConfig> multi_dof_state_outputs;
    std::vector<RuntimeTrajectoryControllerConfig> trajectory_controllers;
    std::vector<RuntimeManualControllerConfig> manual_controllers;
    std::vector<RuntimeAckermannControllerConfig> ackermann_controllers;
    std::vector<RuntimeServiceConfig> services;
#if defined(HAKONIWA_ROBOT_RUNTIME_ENABLE_CONTROLLER_PLUGIN) && HAKONIWA_ROBOT_RUNTIME_ENABLE_CONTROLLER_PLUGIN
    std::vector<RuntimePluginControllerConfig> plugin_controllers;
#endif
    std::vector<RuntimeMirrorBodyConfig> mirror_bodies;
#if defined(HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE) && HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE
    std::vector<RuntimeImpulseCollisionOutputConfig> impulse_collision_outputs;
#endif
    std::vector<RuntimeGeomFrictionConfig> geom_frictions;
#if defined(HAKONIWA_ROBOT_RUNTIME_ENABLE_SENSOR) && HAKONIWA_ROBOT_RUNTIME_ENABLE_SENSOR
    std::vector<RuntimeSensorConfig> sensors;
    std::vector<RuntimeSensorOutputConfig> sensor_outputs;
    std::uint64_t sensor_seed {0};
    RuntimeSensorWorld sensor_world;
#endif
};

} // namespace hakoniwa::robot_runtime::runtime
