#ifndef HAKONIWA_ROBOT_RUNTIME_EMBEDDED_RUNTIME_H
#define HAKONIWA_ROBOT_RUNTIME_EMBEDDED_RUNTIME_H

#include <stdint.h>

#if defined(_WIN32)
#if defined(HAKO_ROBOT_RUNTIME_EMBEDDED_EXPORTS)
#define HAKO_ROBOT_RUNTIME_API __declspec(dllexport)
#else
#define HAKO_ROBOT_RUNTIME_API __declspec(dllimport)
#endif
#elif defined(__GNUC__)
#define HAKO_ROBOT_RUNTIME_API __attribute__((visibility("default")))
#else
#define HAKO_ROBOT_RUNTIME_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION 1U

typedef struct HakoRobotRuntime HakoRobotRuntime;

enum HakoRobotRuntimeStatus {
    HAKO_ROBOT_RUNTIME_OK = 0,
    HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT = -1,
    HAKO_ROBOT_RUNTIME_NOT_FOUND = -2,
    HAKO_ROBOT_RUNTIME_NOT_READY = -3,
    HAKO_ROBOT_RUNTIME_ERROR = -4
};

typedef struct HakoRobotRuntimeActuatorState {
    uint64_t sample_time_usec;
    double position_rad;
    double velocity_rad_per_sec;
    double effort_newton_metre;
} HakoRobotRuntimeActuatorState;

typedef struct HakoRobotRuntimeBodyState {
    uint64_t sample_time_usec;
    double position_m[3];
    double orientation_xyzw[4];
    double linear_velocity_mps[3];
    double angular_velocity_rad_per_sec[3];
} HakoRobotRuntimeBodyState;

typedef struct HakoRobotRuntimeRange {
    uint64_t sample_time_usec;
    double range_m;
    double min_range_m;
    double max_range_m;
    double field_of_view_rad;
    double variance_m2;
    uint8_t radiation_type;
} HakoRobotRuntimeRange;

HAKO_ROBOT_RUNTIME_API uint32_t hako_robot_runtime_abi_version(void);
/* The message is owned by the calling thread until its next API operation. */
HAKO_ROBOT_RUNTIME_API const char* hako_robot_runtime_last_error(void);

/*
 * Register a hakoniwa-sensor-adapter SensorAdapterImplementation descriptor.
 * The descriptor and its implementation library must outlive the runtimes
 * that use them. Register each implementation before creating those runtimes.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_register_sensor_implementation(
    const void* descriptor);

/*
 * Load and start the embedded manifest. The caller owns the returned handle.
 * No background simulation loop is started. On failure, *out is NULL.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_create(
    const char* manifest_path, HakoRobotRuntime** out);
HAKO_ROBOT_RUNTIME_API void hako_robot_runtime_destroy(HakoRobotRuntime* runtime);

/* Reset model, retained commands and sensors at a model-step boundary. */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_reset(
    HakoRobotRuntime* runtime, uint64_t simulation_time_usec);
/* Advance exactly count fixed physics steps (count >= 1). */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_step(
    HakoRobotRuntime* runtime, uint32_t count);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_get_time(
    const HakoRobotRuntime* runtime, uint64_t* simulation_time_usec,
    uint64_t* physics_step_usec);

/*
 * The actuator's manifest component ID selects its configured command type.
 * The value uses that type's physical unit (rad, rad/s or Nm). It is retained
 * until another command or reset; the Plant applies its configured limits.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_set_actuator(
    HakoRobotRuntime* runtime, const char* actuator_id, double value);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_get_actuator(
    const HakoRobotRuntime* runtime, const char* actuator_id,
    HakoRobotRuntimeActuatorState* out);
/* The body ID is "<MultiDOF component ID>/<configured body name>". */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_get_body(
    const HakoRobotRuntime* runtime, const char* body_id,
    HakoRobotRuntimeBodyState* out);
/* Range readings retain their own sample time between sensor updates. */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_get_range(
    const HakoRobotRuntime* runtime, const char* sensor_name,
    HakoRobotRuntimeRange* out);

/*
 * Serialize calls to a given handle, including reads. Separate handles own
 * separate simulations. After an execution failure, reset or destroy the
 * handle before resuming. Configuration and API errors leave it usable.
 */

#ifdef __cplusplus
}
#endif
#endif
