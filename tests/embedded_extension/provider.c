#include "provider.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct EncoderContext {
    const HakoRobotRuntimeTypedIo* left;
    const HakoRobotRuntimeTypedIo* right;
    EncoderPacket packet;
    EncoderPacket history[TEST_MAX_SAMPLES];
    size_t count;
} EncoderContext;

typedef struct DriveContext {
    const HakoRobotRuntimeIo* left;
    const HakoRobotRuntimeIo* right;
} DriveContext;

static size_t released_contexts;

static void release(void* context)
{
    ++released_contexts;
    free(context);
}

size_t external_released_contexts(void)
{
    return released_contexts;
}

static int32_t register_type(
    const char* name, HakoRobotRuntimeDataLayout layout, size_t size, HakoRobotRuntimeDataType* out)
{
    const HakoRobotRuntimeDataTypeInfoV1 info = {name, 1, layout, size};
    return hako_robot_runtime_register_data_type(&info, sizeof(info), out);
}

static int32_t register_owned(
    HakoRobotRuntime* runtime, HakoRobotRuntimeIoAdapterV1 adapter, const HakoRobotRuntimeIo** out)
{
    adapter.release = release;
    const int32_t status = hako_robot_runtime_register_io(runtime, &adapter, sizeof(adapter), out);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        free(adapter.context);
    }
    return status;
}

static int32_t resolve_wheels(
    const HakoRobotRuntime* runtime, HakoRobotRuntimeIoKind kind,
    const HakoRobotRuntimeIo** left, const HakoRobotRuntimeIo** right)
{
    int32_t status = hako_robot_runtime_find_io(runtime, kind, "left", left);
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_find_io(runtime, kind, "right", right);
    }
    return status;
}

static int32_t measure_encoder(
    const EncoderContext* context, const HakoRobotRuntime* runtime, EncoderPacket* packet)
{
    HakoRobotRuntimeActuatorStateV1 left, right;
    int32_t status = hako_robot_runtime_read_typed(runtime, context->left, &left, sizeof(left));
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    status = hako_robot_runtime_read_typed(runtime, context->right, &right, sizeof(right));
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    if (left.sample_time_usec != right.sample_time_usec) {
        return HAKO_ROBOT_RUNTIME_ERROR;
    }
    *packet = (EncoderPacket) {
        left.sample_time_usec, left.position_rad, right.position_rad,
        left.velocity_rad_per_sec, right.velocity_rad_per_sec,
    };
    return HAKO_ROBOT_RUNTIME_OK;
}

static int32_t read_encoder(void* user, const HakoRobotRuntime* runtime,
    const void** data, size_t* size)
{
    EncoderContext* context = user;
    const int32_t status = measure_encoder(context, runtime, &context->packet);
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        *data = &context->packet;
        *size = sizeof(context->packet);
    }
    return status;
}

static int32_t sample_history(void* user, const HakoRobotRuntime* runtime)
{
    EncoderContext* context = user;
    EncoderPacket packet;
    const int32_t status = measure_encoder(context, runtime, &packet);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    if (context->count == TEST_MAX_SAMPLES) {
        memmove(context->history, context->history + 1,
            (TEST_MAX_SAMPLES - 1) * sizeof(EncoderPacket));
        --context->count;
    }
    context->history[context->count++] = packet;
    return HAKO_ROBOT_RUNTIME_OK;
}

static int32_t read_history(void* user, const HakoRobotRuntime* runtime,
    const void** data, size_t* size)
{
    (void)runtime;
    const EncoderContext* context = user;
    *data = context->count == 0 ? NULL : context->history;
    *size = context->count * sizeof(EncoderPacket);
    return HAKO_ROBOT_RUNTIME_OK;
}

static int32_t reset_history(void* user, uint64_t time_usec)
{
    (void)time_usec;
    EncoderContext* context = user;
    context->count = 0;
    return HAKO_ROBOT_RUNTIME_OK;
}

static int32_t stage_wheels(
    const DriveContext* context, HakoRobotRuntimeCommandSink* sink, double left, double right)
{
    int32_t status = hako_robot_runtime_command_sink_set(
        sink, context->left, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, left);
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_command_sink_set(
            sink, context->right, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, right);
    }
    return status;
}

static int32_t write_twist(void* user, const HakoRobotRuntime* runtime,
    const void* data, size_t size, uint64_t accepted_time, HakoRobotRuntimeCommandSink* sink)
{
    (void)runtime;
    (void)accepted_time;
    WheelTwist twist;
    if (size != sizeof(twist)) {
        return HAKO_ROBOT_RUNTIME_SIZE_MISMATCH;
    }
    memcpy(&twist, data, sizeof(twist));
    if (!isfinite(twist.forward_mps) || !isfinite(twist.yaw_rad_s)) {
        return HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT;
    }
    const double radius = 0.05;
    const double half_track = 0.15;
    return stage_wheels(user, sink,
        (twist.forward_mps - twist.yaw_rad_s * half_track) / radius,
        (twist.forward_mps + twist.yaw_rad_s * half_track) / radius);
}

static int32_t write_trajectory(void* user, const HakoRobotRuntime* runtime,
    const void* data, size_t size, uint64_t accepted_time, HakoRobotRuntimeCommandSink* sink)
{
    if (size == 0 || size % sizeof(WheelPoint) != 0
        || size > TEST_MAX_SAMPLES * sizeof(WheelPoint)) {
        return HAKO_ROBOT_RUNTIME_SIZE_MISMATCH;
    }
    WheelPoint points[TEST_MAX_SAMPLES];
    memcpy(points, data, size);
    const size_t count = size / sizeof(WheelPoint);
    if (points[0].time_from_start_usec != 0) {
        return HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT;
    }
    for (size_t i = 0; i < count; ++i) {
        if (!isfinite(points[i].left_rad_s) || !isfinite(points[i].right_rad_s)
            || (i != 0 && points[i].time_from_start_usec <= points[i - 1].time_from_start_usec)) {
            return HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT;
        }
    }

    uint64_t now, delta;
    const int32_t status = hako_robot_runtime_get_time(runtime, &now, &delta);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    if (now < accepted_time) {
        return HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT;
    }
    const uint64_t elapsed = now - accepted_time;
    for (size_t i = 1; i < count; ++i) {
        if (elapsed < points[i].time_from_start_usec) {
            const double fraction = (double)(elapsed - points[i - 1].time_from_start_usec)
                / (double)(points[i].time_from_start_usec - points[i - 1].time_from_start_usec);
            const double left = points[i - 1].left_rad_s
                + fraction * (points[i].left_rad_s - points[i - 1].left_rad_s);
            const double right = points[i - 1].right_rad_s
                + fraction * (points[i].right_rad_s - points[i - 1].right_rad_s);
            return stage_wheels(user, sink, left, right);
        }
    }
    return stage_wheels(user, sink, points[count - 1].left_rad_s, points[count - 1].right_rad_s);
}

static int32_t add_encoder(
    HakoRobotRuntime* runtime, HakoRobotRuntimeDataType type, int history,
    const HakoRobotRuntimeIo** out)
{
    EncoderContext* context = calloc(1, sizeof(*context));
    if (context == NULL) {
        return HAKO_ROBOT_RUNTIME_ERROR;
    }
    const HakoRobotRuntimeIo *left = NULL, *right = NULL;
    int32_t status = resolve_wheels(runtime, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE, &left, &right);
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_bind_io(runtime, left, HAKO_ROBOT_RUNTIME_IO_READ,
            HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
            sizeof(HakoRobotRuntimeActuatorStateV1), &context->left);
    }
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_bind_io(runtime, right, HAKO_ROBOT_RUNTIME_IO_READ,
            HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
            sizeof(HakoRobotRuntimeActuatorStateV1), &context->right);
    }
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        free(context);
        return status;
    }
    HakoRobotRuntimeIoAdapterV1 adapter = {0};
    adapter.name = history ? "encoder_history" : "encoder";
    adapter.kind = HAKO_ROBOT_RUNTIME_IO_SENSOR;
    adapter.data_type = type;
    adapter.context = context;
    adapter.read = history ? read_history : read_encoder;
    if (history) {
        adapter.sample = sample_history;
        adapter.reset = reset_history;
    }
    return register_owned(runtime, adapter, out);
}

static int32_t add_drive(
    HakoRobotRuntime* runtime, HakoRobotRuntimeDataType type, int trajectory,
    const HakoRobotRuntimeIo** out)
{
    DriveContext* context = calloc(1, sizeof(*context));
    if (context == NULL) {
        return HAKO_ROBOT_RUNTIME_ERROR;
    }
    const int32_t status = resolve_wheels(runtime, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND,
        &context->left, &context->right);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        free(context);
        return status;
    }
    HakoRobotRuntimeIoAdapterV1 adapter = {0};
    adapter.name = trajectory ? "wheel_trajectory" : "wheel_twist";
    adapter.kind = HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND;
    adapter.data_type = type;
    adapter.context = context;
    adapter.write = trajectory ? write_trajectory : write_twist;
    adapter.update = trajectory ? write_trajectory : NULL;
    return register_owned(runtime, adapter, out);
}

int32_t external_register_drive(HakoRobotRuntime* runtime, ExternalPorts* out)
{
    int32_t status = register_type(TEST_ENCODER_NAME, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(EncoderPacket), &out->encoder_type);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    status = register_type(TEST_TWIST_NAME, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(WheelTwist), &out->twist_type);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    status = register_type(TEST_HISTORY_NAME, HAKO_ROBOT_RUNTIME_DATA_VARIABLE,
        TEST_MAX_SAMPLES * sizeof(EncoderPacket), &out->history_type);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    status = register_type(TEST_TRAJECTORY_NAME, HAKO_ROBOT_RUNTIME_DATA_VARIABLE,
        TEST_MAX_SAMPLES * sizeof(WheelPoint), &out->trajectory_type);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    status = add_encoder(runtime, out->encoder_type, 0, &out->encoder);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    status = add_drive(runtime, out->twist_type, 0, &out->twist);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    status = add_encoder(runtime, out->history_type, 1, &out->history);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    return add_drive(runtime, out->trajectory_type, 1, &out->trajectory);
}

static int32_t read_battery(void* user, const HakoRobotRuntime* runtime,
    const void** data, size_t* size)
{
    BatteryStatus* battery = user;
    uint64_t delta;
    const int32_t status = hako_robot_runtime_get_time(runtime, &battery->time_usec, &delta);
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        battery->voltage = 4.2 - (double)battery->time_usec / 1e9;
        *data = battery;
        *size = sizeof(*battery);
    }
    return status;
}

int32_t external_register_battery(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIo** out, HakoRobotRuntimeDataType* type)
{
    const int32_t status = register_type(TEST_BATTERY_NAME, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(BatteryStatus), type);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    BatteryStatus* context = calloc(1, sizeof(*context));
    if (context == NULL) {
        return HAKO_ROBOT_RUNTIME_ERROR;
    }
    HakoRobotRuntimeIoAdapterV1 adapter = {0};
    adapter.name = "battery";
    adapter.kind = HAKO_ROBOT_RUNTIME_IO_SENSOR;
    adapter.data_type = *type;
    adapter.context = context;
    adapter.read = read_battery;
    return register_owned(runtime, adapter, out);
}
