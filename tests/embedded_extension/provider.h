#ifndef HAKO_EMBEDDED_TEST_PROVIDER_H
#define HAKO_EMBEDDED_TEST_PROVIDER_H

#include <hakoniwa/robot_runtime/embedded/io_extension.h>

#define TEST_ENCODER_NAME "org.hakoniwa.test.EncoderPacket"
#define TEST_TWIST_NAME "org.hakoniwa.test.WheelTwist"
#define TEST_HISTORY_NAME "org.hakoniwa.test.EncoderHistory"
#define TEST_TRAJECTORY_NAME "org.hakoniwa.test.WheelTrajectory"
#define TEST_BATTERY_NAME "org.hakoniwa.test.BatteryStatus"
#define TEST_MAX_SAMPLES 8

typedef struct EncoderPacket {
    uint64_t time_usec;
    double left_position;
    double right_position;
    double left_velocity;
    double right_velocity;
} EncoderPacket;

typedef struct WheelTwist {
    double forward_mps;
    double yaw_rad_s;
} WheelTwist;

typedef struct WheelPoint {
    uint64_t time_from_start_usec;
    double left_rad_s;
    double right_rad_s;
} WheelPoint;

typedef struct BatteryStatus {
    uint64_t time_usec;
    double voltage;
} BatteryStatus;

typedef struct ExternalPorts {
    const HakoRobotRuntimeIo* encoder;
    const HakoRobotRuntimeIo* twist;
    const HakoRobotRuntimeIo* history;
    const HakoRobotRuntimeIo* trajectory;
    HakoRobotRuntimeDataType encoder_type;
    HakoRobotRuntimeDataType twist_type;
    HakoRobotRuntimeDataType history_type;
    HakoRobotRuntimeDataType trajectory_type;
} ExternalPorts;

int32_t external_register_drive(HakoRobotRuntime* runtime, ExternalPorts* out);
int32_t external_register_battery(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIo** out, HakoRobotRuntimeDataType* type);
size_t external_released_contexts(void);

#endif
