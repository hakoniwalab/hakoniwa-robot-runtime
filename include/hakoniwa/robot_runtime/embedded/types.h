#ifndef HAKONIWA_ROBOT_RUNTIME_EMBEDDED_TYPES_H
#define HAKONIWA_ROBOT_RUNTIME_EMBEDDED_TYPES_H

#include <stddef.h>
#include <stdint.h>

/*
 * Standard embedded I/O data contracts. These IDs identify both the semantic
 * type and the version of its C layout. A new layout gets a new type ID.
 *
 * All output records carry their own simulation sample time in microseconds.
 * Pointer members of output records refer to immutable Runtime-owned memory.
 * They are valid until the next step, reset or destruction of that Runtime.
 * The caller owns the record itself and must never free the pointed-to memory.
 */
typedef uint32_t HakoRobotRuntimeDataType;
typedef uint32_t HakoRobotRuntimeDataLayout;
enum HakoRobotRuntimeDataLayoutId {
    HAKO_ROBOT_RUNTIME_DATA_FIXED = 1,
    HAKO_ROBOT_RUNTIME_DATA_VARIABLE = 2
};

enum HakoRobotRuntimeDataTypeId {
    HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1 = 1,
    HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1 = 2,
    HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1 = 3,
    HAKO_ROBOT_RUNTIME_TYPE_JOINT_SENSOR_V1 = 4,
    HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1 = 5,
    HAKO_ROBOT_RUNTIME_TYPE_IMU_V1 = 6,
    HAKO_ROBOT_RUNTIME_TYPE_FORCE_TORQUE_V1 = 7,
    HAKO_ROBOT_RUNTIME_TYPE_MAGNETIC_FIELD_V1 = 8,
    HAKO_ROBOT_RUNTIME_TYPE_PRESSURE_V1 = 9,
    HAKO_ROBOT_RUNTIME_TYPE_GPS_V1 = 10,
    HAKO_ROBOT_RUNTIME_TYPE_LIDAR_V1 = 11,
    HAKO_ROBOT_RUNTIME_TYPE_DEPTH_IMAGE_V1 = 12,
    HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1 = 13,
    HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1 = 14
};

typedef uint32_t HakoRobotRuntimeCommandType;
enum HakoRobotRuntimeCommandTypeId {
    HAKO_ROBOT_RUNTIME_COMMAND_NONE = 0,
    HAKO_ROBOT_RUNTIME_COMMAND_POSITION = 1,
    HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY = 2,
    HAKO_ROBOT_RUNTIME_COMMAND_EFFORT = 3
};

/* A scalar target in the configured actuator's physical units (rad, rad/s or Nm). */
typedef struct HakoRobotRuntimeActuatorCommandV1 {
    HakoRobotRuntimeCommandType command_type;
    double value;
} HakoRobotRuntimeActuatorCommandV1;

typedef struct HakoRobotRuntimeActuatorStateV1 {
    uint64_t sample_time_usec;
    double position_rad;
    double velocity_rad_per_sec;
    double effort_newton_metre;
} HakoRobotRuntimeActuatorStateV1;

/* World axes. The velocities are those of the pose: of the body origin (not the
 * center of mass), at the same time after the step. */
typedef struct HakoRobotRuntimeBodyStateV1 {
    uint64_t sample_time_usec;
    double position_m[3];
    double orientation_xyzw[4];
    double linear_velocity_mps[3];
    double angular_velocity_rad_per_sec[3];
} HakoRobotRuntimeBodyStateV1;

/* Joint position/velocity use the measured joint's physical units. */
typedef struct HakoRobotRuntimeJointSensorV1 {
    uint64_t sample_time_usec;
    double position;
    double velocity;
    double effort;
    uint8_t has_effort;
} HakoRobotRuntimeJointSensorV1;

typedef struct HakoRobotRuntimeTouchV1 {
    uint64_t sample_time_usec;
    double force_n;
    uint8_t pressed;
    uint8_t has_force;
} HakoRobotRuntimeTouchV1;

typedef struct HakoRobotRuntimeRangeV1 {
    uint64_t sample_time_usec;
    double range_m;
    double min_range_m;
    double max_range_m;
    double field_of_view_rad;
    double variance_m2;
    uint8_t radiation_type; /* 0 ultrasound, 1 infrared, 2 laser */
} HakoRobotRuntimeRangeV1;

typedef struct HakoRobotRuntimeImuV1 {
    uint64_t sample_time_usec;
    double angular_velocity_rad_per_sec[3];
    double linear_acceleration_mps2[3];
} HakoRobotRuntimeImuV1;

typedef struct HakoRobotRuntimeForceTorqueV1 {
    uint64_t sample_time_usec;
    double force_n[3];
    double torque_nm[3];
} HakoRobotRuntimeForceTorqueV1;

typedef struct HakoRobotRuntimeMagneticFieldV1 {
    uint64_t sample_time_usec;
    double magnetic_field_nt[3];
} HakoRobotRuntimeMagneticFieldV1;

typedef struct HakoRobotRuntimePressureV1 {
    uint64_t sample_time_usec;
    double pressure_pa;
} HakoRobotRuntimePressureV1;

typedef struct HakoRobotRuntimeGpsV1 {
    uint64_t sample_time_usec;
    double latitude_deg;
    double longitude_deg;
    double altitude_m;
    double velocity_nwu_mps[3];
    double horizontal_accuracy_m;
    double vertical_accuracy_m;
    uint32_t fix_type; /* 0 no fix, 2 2D, 3 3D */
} HakoRobotRuntimeGpsV1;

typedef struct HakoRobotRuntimeLidarPointV1 {
    float x_m;
    float y_m;
    float z_m;
    float intensity;
    uint16_t ring;
    float time_offset_sec;
} HakoRobotRuntimeLidarPointV1;

/* Scan samples are row-major, one row per vertical sample. */
typedef struct HakoRobotRuntimeLidarV1 {
    uint64_t sample_time_usec;
    double angle_min_rad;
    double angle_max_rad;
    double angle_increment_rad;
    double vertical_angle_min_rad;
    double vertical_angle_max_rad;
    double vertical_angle_increment_rad;
    uint32_t horizontal_count;
    uint32_t vertical_count;
    double time_increment_sec;
    double scan_time_sec;
    double range_min_m;
    double range_max_m;
    const float* ranges_m;
    size_t range_count;
    const float* intensities;
    size_t intensity_count;
    const HakoRobotRuntimeLidarPointV1* points;
    size_t point_count;
} HakoRobotRuntimeLidarV1;

typedef struct HakoRobotRuntimeCameraInfoV1 {
    uint32_t width;
    uint32_t height;
    const char* distortion_model;
    const double* d;
    size_t d_count;
    double k[9];
    double r[9];
    double p[12];
} HakoRobotRuntimeCameraInfoV1;

/* Depth is float32 in metres, row-major from the top. */
typedef struct HakoRobotRuntimeDepthImageV1 {
    uint64_t sample_time_usec;
    uint32_t width;
    uint32_t height;
    uint8_t planar; /* 1 distance from the camera plane, 0 along the ray */
    const float* depths_m;
    size_t depth_count;
    HakoRobotRuntimeCameraInfoV1 info;
} HakoRobotRuntimeDepthImageV1;

/* One camera in an RGB rig. Pixels are rgb8, row-major from the top. */
typedef struct HakoRobotRuntimeRgbCameraImageV1 {
    const char* camera_name;
    uint32_t width;
    uint32_t height;
    const uint8_t* rgb;
    size_t rgb_byte_count;
    HakoRobotRuntimeCameraInfoV1 info;
} HakoRobotRuntimeRgbCameraImageV1;

typedef struct HakoRobotRuntimeRgbImagesV1 {
    uint64_t sample_time_usec;
    const HakoRobotRuntimeRgbCameraImageV1* cameras;
    size_t camera_count;
} HakoRobotRuntimeRgbImagesV1;

#endif
