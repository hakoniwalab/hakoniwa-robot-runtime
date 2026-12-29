#pragma once

#include "runtime/runtime_definition.hpp"
#include "runtime/sensor/sensor_registry.hpp"
#include "runtime/sensor/sensor_stage.hpp"
#include "hakoniwa/robot_runtime/runtime/state/stateful_part.hpp"

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace hakoniwa::sensor_adapter {
class IRayCaster;
class IImageRenderer;
}

struct mjData_;
struct mjModel_;
using mjData = mjData_;
using mjModel = mjModel_;

namespace hakoniwa::robot_runtime::adapters::mujoco {

/**
 * Sensor stage backed by MuJoCo: reads the truth of every configured sensor
 * from mjData after the physics step and passes it to the sensor adapter of
 * the chosen implementation.
 *
 * Joint sensors: the truth is the position and velocity of the 1-DOF MJCF
 * joint (hinge or slide) after mj_step, stamped with the state time. When a
 * sensor measures the joint torque, the actuator force and the torque
 * transmitted through the joint are taken at that same state: mj_step leaves
 * forces computed for the state before the step, so the stage runs mj_forward
 * and mj_rnePostConstraint once after the step. These recompute derived
 * quantities only; they change neither the state nor the next step. The
 * accelerations used for the truth are the change of velocity over the step
 * (the acceleration the integrator applied), not mj_forward's explicit one,
 * which differs under implicit integration with strong damping (issue #56).
 *
 * Touch sensors: travel is the qpos of a slide joint whose axis points in
 * the direction of the push. Force is the normal force from an MJCF touch
 * sensor. A mount can supply either or both. Force needs mj_forward after
 * mj_step, shared with the ray sensors. Travel alone needs no extra call.
 *
 * Force-torque sensors: mounted on an MJCF body with a position and a
 * roll/pitch/yaw orientation (degrees, R = Rz(yaw) Ry(pitch) Rx(roll)) in the
 * body frame. The truth is the wrench the tool side (that body's subtree)
 * exerts on the robot side, in the sensor axes, torque about the sensor
 * origin, at the state after the step.
 * With a vibration model (the implementation's force-torque vibration, a host
 * model), the stage passes it the velocities of the mapped MJCF joints at that
 * state and adds its output to the truth before the adapter When
 * the model has a load gain, the stage also passes the torque those joints
 * transmit (the parent side on the child side about the axis, as for the
 * joint torque truth) as the joint loads.
 *
 * IMUs: mounted like force-torque sensors. The truth is the angular velocity
 * and the specific force (acceleration including -gravity, as an ideal
 * accelerometer measures) at the sensor point, in the sensor axes, at the
 * state after the step.
 *
 * Magnetometers, barometers and GPS receivers: mounted like IMUs. The world
 * axes are NWU (x north, y west, z up) from runtime_config.sensors.world.origin.
 * The magnetic field is the configured earth field rotated into the sensor
 * axes; the barometer gets the sensor altitude above sea level; the GPS gets
 * the antenna position and velocity in NWU and as WGS-84 coordinates.
 *
 * RGB camera rigs (1..N cameras): mounted like IMUs, usually on a housing
 * body. The adapter asks the world's image renderer for all cameras of the rig
 * in one call; the renderer draws on the render server's thread at the state
 * after the step (the stage runs mj_forward once after mj_step).
 *
 * LiDARs (2D and 3D), rangefinders and depth cameras (measured by rays):
 * mounted like IMUs, usually on a housing body. The world's ray
 * caster casts the rays at the state after the step (the stage runs
 * mj_forward once after mj_step). The rays never hit the subtree of the
 * exclusion root, by default the mount body, so the robot stays visible.
 */
class MujocoSensorStage final : public runtime::ISensorStage, public runtime::IStatefulPart {
public:
    const char* state_type() const noexcept override { return "mujoco/sensors"; }
    std::uint32_t state_version() const noexcept override { return 1; }
    void settings(const HakoRobotRuntimeSettings& out) const override;
    void state(const HakoRobotRuntimeStateIo& io) override;
    void sensor_parts(const HakoRobotRuntimeStateParts& parts);
    void restore_readings(runtime::RobotState& snapshot) const;

    /** Mount of a ray caster: body, pose in the body frame, exclusion root. */
    struct RayCasterMount {
        std::string body;
        std::array<double, 3> position_m {0.0, 0.0, 0.0};
        std::array<double, 4> orientation_wxyz {1.0, 0.0, 0.0, 0.0};
        std::string exclude_root_body;  ///< empty: the mount body
    };
    /** Creates a ray caster from the world (nullptr when the world has none). */
    using RayCasterFactory =
        std::function<std::shared_ptr<::hakoniwa::sensor_adapter::IRayCaster>(const RayCasterMount&)>;
    /** Creates the world's image renderer (nullptr when the world has none). */
    using ImageRendererFactory =
        std::function<std::shared_ptr<::hakoniwa::sensor_adapter::IImageRenderer>()>;

    /**
     * Resolves every mount in the model and creates the adapters.
     * Throws std::invalid_argument naming the sensor when a mount does not
     * exist or does not fit the sensor type, or when an adapter cannot be made.
     */
    MujocoSensorStage(
        const mjModel* model,
        mjData* data,
        const std::vector<runtime::RuntimeSensorConfig>& sensors,
        std::uint64_t seed,
        std::uint64_t physics_step_usec,
        const runtime::sensor::SensorImplementationRegistry& registry,
        const RayCasterFactory& ray_caster_factory = {},
        const runtime::RuntimeSensorWorld& world = {},
        const ImageRendererFactory& image_renderer_factory = {});
    ~MujocoSensorStage() override;

    void step(runtime::RobotState& state) override;
    void reset() override;

private:
    struct Sensor;
    void step_joint(Sensor& sensor, std::uint64_t local_time_ns);
    void step_touch(Sensor& sensor, std::uint64_t local_time_ns);
    void step_force_torque(Sensor& sensor, std::uint64_t local_time_ns);
    void step_imu(Sensor& sensor, std::uint64_t local_time_ns);
    void step_lidar(Sensor& sensor, std::uint64_t local_time_ns);
    void step_rangefinder(Sensor& sensor, std::uint64_t local_time_ns);
    void step_depth_camera(Sensor& sensor, std::uint64_t local_time_ns);
    void step_rgb_camera(Sensor& sensor, std::uint64_t local_time_ns);
    void step_mag(Sensor& sensor, std::uint64_t local_time_ns);
    void step_baro(Sensor& sensor, std::uint64_t local_time_ns);
    void step_gps(Sensor& sensor, std::uint64_t local_time_ns);
    void mount_pose(const Sensor& sensor, double origin[3], double rotation[9]) const;
    [[nodiscard]] ::hakoniwa::sensor_adapter::SensorPoseTruth sensor_pose(
        const Sensor& sensor, std::uint64_t local_time_ns) const;

    const mjModel* model_;
    mjData* data_;
    // A joint torque needs forces at the state after the step (see step()).
    bool needs_dynamics_ {false};
    // Rays, cameras and touch forces need derived values after the step.
    bool needs_kinematics_ {false};
    std::uint64_t physics_step_usec_;
    runtime::RuntimeSensorWorld world_;
    // Sensor adapters count time from 0 in whole physics steps. The stage
    // keeps that count and the Runtime time of its first step since reset.
    std::uint64_t steps_ {0};
    std::uint64_t first_step_time_usec_ {0};
    // qvel at the end of the previous step, for the applied acceleration
    // (step(): the first step after reset uses mj_forward's acceleration).
    std::vector<double> previous_qvel_;
    bool has_previous_qvel_ {false};
    // The implementation's ray caster world (RCP-040), shared by every ray
    // sensor; null when the world casts rays itself. Declared before the
    // sensors so that their casters go first.
    std::unique_ptr<::hakoniwa::sensor_adapter::IRayCastWorld> ray_world_;
    std::string ray_provider_ {"world"};
    bool ray_world_tried_ {false};
    std::vector<std::unique_ptr<Sensor>> sensors_;
};

} // namespace hakoniwa::robot_runtime::adapters::mujoco
