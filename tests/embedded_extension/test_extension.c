#include "provider.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(expression)                                                        \
    do {                                                                         \
        if (!(expression)) {                                                     \
            fprintf(stderr, "%s:%d: %s: %s\n", __FILE__, __LINE__, #expression,   \
                hako_robot_runtime_last_error());                                 \
            goto cleanup;                                                        \
        }                                                                        \
    } while (0)

typedef struct RejectedCommand {
    const HakoRobotRuntimeIo* left;
    const HakoRobotRuntimeIo* right;
} RejectedCommand;

static int32_t reject_transaction(void* user, const HakoRobotRuntime* runtime,
    const void* data, size_t size, uint64_t time, HakoRobotRuntimeCommandSink* sink)
{
    (void)data;
    (void)size;
    (void)time;
    const RejectedCommand* context = user;
    // Mutation from a callback must fail before advancing physics.
    if (hako_robot_runtime_step((HakoRobotRuntime*)runtime, 1)
        != HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT) {
        return HAKO_ROBOT_RUNTIME_ERROR;
    }
    if (hako_robot_runtime_command_sink_set(sink, context->left,
            HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 9.0) != HAKO_ROBOT_RUNTIME_OK) {
        return HAKO_ROBOT_RUNTIME_ERROR;
    }
    // Even if a provider ignores a failed submission, no target is committed.
    (void)hako_robot_runtime_command_sink_set(
        sink, context->right, HAKO_ROBOT_RUNTIME_COMMAND_POSITION, 9.0);
    return HAKO_ROBOT_RUNTIME_OK;
}

static int32_t invalid_read(void* context, const HakoRobotRuntime* runtime,
    const void** data, size_t* size)
{
    (void)runtime;
    *data = context;
    *size = sizeof(EncoderPacket) - 1;
    return HAKO_ROBOT_RUNTIME_OK;
}

typedef struct RecursiveRead {
    const HakoRobotRuntimeIo* port;
    HakoRobotRuntimeDataType type;
} RecursiveRead;

static int32_t recursive_read(void* user, const HakoRobotRuntime* runtime,
    const void** data, size_t* size)
{
    (void)data;
    (void)size;
    const RecursiveRead* context = user;
    EncoderPacket packet;
    return hako_robot_runtime_read(runtime, context->port, context->type, &packet, sizeof(packet));
}

static int32_t accept_command(void* user, const HakoRobotRuntime* runtime,
    const void* data, size_t size, uint64_t time, HakoRobotRuntimeCommandSink* sink)
{
    (void)user;
    (void)runtime;
    (void)data;
    (void)size;
    (void)time;
    (void)sink;
    return HAKO_ROBOT_RUNTIME_OK;
}

static int32_t fail_update(void* user, const HakoRobotRuntime* runtime,
    const void* data, size_t size, uint64_t time, HakoRobotRuntimeCommandSink* sink)
{
    (void)user;
    (void)runtime;
    (void)data;
    (void)size;
    (void)time;
    (void)sink;
    return HAKO_ROBOT_RUNTIME_ERROR;
}

static int32_t read_encoder(
    const HakoRobotRuntime* runtime, const ExternalPorts* ports, EncoderPacket* packet)
{
    return hako_robot_runtime_read(runtime, ports->encoder, ports->encoder_type,
        packet, sizeof(*packet));
}

int main(int argc, char** argv)
{
    if (argc != 3) {
        return 1;
    }

    HakoRobotRuntime *first = NULL, *second = NULL, *passive = NULL;
    ExternalPorts ports = {0}, second_ports = {0};
    const HakoRobotRuntimeIo *left = NULL, *right = NULL, *io = NULL, *bad_write = NULL;
    const HakoRobotRuntimeIo *bad_read = NULL, *faulting = NULL, *battery_port = NULL;
    const HakoRobotRuntimeTypedIo *typed_encoder = NULL, *typed_twist = NULL;
    const HakoRobotRuntimeTypedIo *typed_history = NULL, *typed_trajectory = NULL;
    const HakoRobotRuntimeTypedIo *typed_second = NULL, *typed = NULL;
    HakoRobotRuntimeDataType type = 0, other_type = 0, battery_type = 0;
    HakoRobotRuntimeDataTypeInfoV1 type_info = {0};
    HakoRobotRuntimeIoInfoV1 io_info = {0};
    EncoderPacket encoder = {0}, sentinel = {0}, history[TEST_MAX_SAMPLES] = {0};
    WheelTwist twist = {0.1, 0.0};
    uint64_t time = 0, delta = 0;
    size_t actual = 0, count = 0;
    int result = 1;

    CHECK(hako_robot_runtime_create(argv[1], &first) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_create(argv[1], &second) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND,
        "left", &left) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND,
        "right", &right) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(external_register_drive(first, &ports) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(external_register_drive(second, &second_ports) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(ports.encoder_type == second_ports.encoder_type
        && ports.twist_type == second_ports.twist_type
        && ports.history_type == second_ports.history_type
        && ports.trajectory_type == second_ports.trajectory_type);
    CHECK(ports.encoder_type != ports.twist_type && ports.history_type != ports.trajectory_type);
    CHECK(hako_robot_runtime_get_io_count(first, &count) == HAKO_ROBOT_RUNTIME_OK && count == 9);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND,
        "left", &io) == HAKO_ROBOT_RUNTIME_OK && io == left);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_SENSOR,
        "encoder", &io) == HAKO_ROBOT_RUNTIME_OK && io == ports.encoder);
    CHECK(hako_robot_runtime_get_io_at(first, 8, &io) == HAKO_ROBOT_RUNTIME_OK && io == ports.trajectory);

    CHECK(hako_robot_runtime_find_data_type(TEST_ENCODER_NAME, 1, &type) == HAKO_ROBOT_RUNTIME_OK
        && type == ports.encoder_type);
    CHECK(hako_robot_runtime_get_data_type_info(type, &type_info, sizeof(type_info))
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(strcmp(type_info.name, TEST_ENCODER_NAME) == 0 && type_info.version == 1
        && type_info.layout == HAKO_ROBOT_RUNTIME_DATA_FIXED && type_info.byte_size == sizeof(EncoderPacket));
    CHECK(hako_robot_runtime_register_data_type(&type_info, sizeof(type_info), &other_type)
        == HAKO_ROBOT_RUNTIME_OK && other_type == type);
    ++type_info.byte_size;
    CHECK(hako_robot_runtime_register_data_type(&type_info, sizeof(type_info), &other_type)
        == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH && other_type == 0);
    --type_info.byte_size;
    ++type_info.version;
    CHECK(hako_robot_runtime_register_data_type(&type_info, sizeof(type_info), &other_type)
        == HAKO_ROBOT_RUNTIME_OK && other_type != type);
    CHECK(hako_robot_runtime_find_data_type("hakoniwa.robot_runtime.ActuatorCommand", 1, &type)
        == HAKO_ROBOT_RUNTIME_OK && type == HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1);
    CHECK(hako_robot_runtime_get_io_info(first, ports.history, &io_info, sizeof(io_info))
        == HAKO_ROBOT_RUNTIME_OK && io_info.data_size == sizeof(history));
    CHECK(hako_robot_runtime_get_data_type_info(io_info.data_type, &type_info, sizeof(type_info))
        == HAKO_ROBOT_RUNTIME_OK && type_info.layout == HAKO_ROBOT_RUNTIME_DATA_VARIABLE);
    CHECK(hako_robot_runtime_bind_io(first, ports.encoder, HAKO_ROBOT_RUNTIME_IO_READ,
        other_type, HAKO_ROBOT_RUNTIME_DATA_FIXED, sizeof(encoder), &typed)
        == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH && typed == NULL);
    CHECK(hako_robot_runtime_bind_io(first, ports.history, HAKO_ROBOT_RUNTIME_IO_READ,
        ports.history_type, HAKO_ROBOT_RUNTIME_DATA_VARIABLE, sizeof(history) - 1, &typed)
        == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH && typed == NULL);
    CHECK(hako_robot_runtime_bind_io(first, ports.encoder, HAKO_ROBOT_RUNTIME_IO_READ,
        ports.encoder_type, HAKO_ROBOT_RUNTIME_DATA_FIXED, sizeof(encoder), &typed_encoder)
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_bind_io(first, ports.twist, HAKO_ROBOT_RUNTIME_IO_WRITE,
        ports.twist_type, HAKO_ROBOT_RUNTIME_DATA_FIXED, sizeof(twist), &typed_twist)
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_bind_io(first, ports.history, HAKO_ROBOT_RUNTIME_IO_READ,
        ports.history_type, HAKO_ROBOT_RUNTIME_DATA_VARIABLE, sizeof(history), &typed_history)
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_bind_io(first, ports.trajectory, HAKO_ROBOT_RUNTIME_IO_WRITE,
        ports.trajectory_type, HAKO_ROBOT_RUNTIME_DATA_VARIABLE,
        TEST_MAX_SAMPLES * sizeof(WheelPoint), &typed_trajectory) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_bind_io(second, second_ports.encoder, HAKO_ROBOT_RUNTIME_IO_READ,
        second_ports.encoder_type, HAKO_ROBOT_RUNTIME_DATA_FIXED, sizeof(encoder), &typed_second)
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read_typed(first, typed_second, &encoder, sizeof(encoder))
        == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);

    // The original fixed-size API can read and write provider-defined records.
    CHECK(read_encoder(first, &ports, &encoder) == HAKO_ROBOT_RUNTIME_OK && encoder.time_usec == 0);
    sentinel.time_usec = 12345;
    sentinel.left_position = 123.0;
    CHECK(hako_robot_runtime_read(first, ports.encoder, other_type, &sentinel, sizeof(sentinel))
        == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH && sentinel.time_usec == 12345);
    CHECK(hako_robot_runtime_read_raw(first, ports.encoder, ports.encoder_type,
        NULL, 0, &actual) == HAKO_ROBOT_RUNTIME_OK && actual == sizeof(EncoderPacket));
    CHECK(hako_robot_runtime_read_raw(first, ports.encoder, ports.encoder_type,
        &sentinel, sizeof(sentinel) - 1, &actual) == HAKO_ROBOT_RUNTIME_BUFFER_TOO_SMALL
        && actual == sizeof(sentinel) && sentinel.left_position == 123.0);
    CHECK(hako_robot_runtime_read_raw(first, ports.history, ports.history_type,
        NULL, 0, &actual) == HAKO_ROBOT_RUNTIME_OK && actual == 0);
    CHECK(hako_robot_runtime_read(first, ports.history, ports.history_type, history, sizeof(history))
        == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH);
    CHECK(hako_robot_runtime_read_typed(first, typed_history, history, sizeof(history))
        == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH);
    CHECK(hako_robot_runtime_write(first, ports.encoder, ports.encoder_type, &encoder, sizeof(encoder))
        == HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH);
    CHECK(hako_robot_runtime_write(first, ports.twist, ports.twist_type, &twist, sizeof(twist) - 1)
        == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH);
    CHECK(hako_robot_runtime_write(first, second_ports.twist, ports.twist_type, &twist, sizeof(twist))
        == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(hako_robot_runtime_write(first, ports.twist, ports.twist_type, &twist, sizeof(twist))
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_write_typed(first, typed_twist, &twist, sizeof(twist))
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_step(first, 500) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read_typed(first, typed_encoder, &encoder, sizeof(encoder))
        == HAKO_ROBOT_RUNTIME_OK
        && encoder.time_usec == 500000 && encoder.left_velocity > 1.7 && encoder.right_velocity > 1.7);
    CHECK(read_encoder(second, &second_ports, &encoder) == HAKO_ROBOT_RUNTIME_OK
        && encoder.time_usec == 0 && encoder.left_velocity == 0.0);

    // A failed conversion cannot partially change two physical commands.
    RejectedCommand rejected = {left, right};
    HakoRobotRuntimeIoAdapterV1 adapter = {0};
    adapter.name = "rejected_twist";
    adapter.kind = HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND;
    adapter.data_type = ports.twist_type;
    adapter.context = &rejected;
    adapter.write = reject_transaction;
    CHECK(hako_robot_runtime_register_io(first, &adapter, sizeof(adapter), &bad_write)
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_register_io(first, &adapter, sizeof(adapter), &io)
        == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT && io == NULL);
    CHECK(hako_robot_runtime_write(first, bad_write, ports.twist_type, &twist, sizeof(twist))
        == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH);
    CHECK(hako_robot_runtime_step(first, 200) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(read_encoder(first, &ports, &encoder) == HAKO_ROBOT_RUNTIME_OK
        && encoder.time_usec == 700000
        && encoder.left_velocity > 1.7 && encoder.left_velocity < 2.1
        && encoder.right_velocity > 1.7 && encoder.right_velocity < 2.1);

    // The provider defines a variable-length trajectory and the Runtime retains
    // the accepted bytes, re-evaluating them at each fixed physics boundary.
    WheelPoint path[] = {{0, 0, 0}, {100000, -4.0, 4.0}, {250000, -4.0, 4.0}};
    CHECK(hako_robot_runtime_write(first, ports.trajectory, ports.trajectory_type, path, sizeof(path))
        == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH);
    CHECK(hako_robot_runtime_write_raw_typed(first, typed_trajectory, path, sizeof(path))
        == HAKO_ROBOT_RUNTIME_OK);
    memset(path, 0, sizeof(path));
    CHECK(hako_robot_runtime_write_raw(first, ports.trajectory, ports.trajectory_type, path, 1)
        == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH);
    CHECK(hako_robot_runtime_write_raw_typed(first, typed_trajectory, path,
        TEST_MAX_SAMPLES * sizeof(WheelPoint) + 1) == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH);
    CHECK(hako_robot_runtime_step(first, 600) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(read_encoder(first, &ports, &encoder) == HAKO_ROBOT_RUNTIME_OK
        && encoder.time_usec == 1300000 && encoder.left_velocity < -3.5 && encoder.right_velocity > 3.5);
    CHECK(hako_robot_runtime_read_raw_typed(first, typed_history, NULL, 0, &actual)
        == HAKO_ROBOT_RUNTIME_OK && actual == sizeof(history));
    memset(history, 0xA5, sizeof(history));
    CHECK(hako_robot_runtime_read_raw_typed(first, typed_history,
        history, sizeof(history) - 1, &actual) == HAKO_ROBOT_RUNTIME_BUFFER_TOO_SMALL
        && actual == sizeof(history));
    for (size_t i = 0; i < sizeof(history); ++i) {
        CHECK(((const unsigned char*)history)[i] == 0xA5);
    }
    CHECK(hako_robot_runtime_read_raw_typed(first, typed_history,
        history, sizeof(history), &actual) == HAKO_ROBOT_RUNTIME_OK && actual == sizeof(history));
    CHECK(history[TEST_MAX_SAMPLES - 1].time_usec == encoder.time_usec
        && history[TEST_MAX_SAMPLES - 1].left_velocity == encoder.left_velocity);
    for (size_t i = 1; i < TEST_MAX_SAMPLES; ++i) {
        CHECK(history[i].time_usec == history[i - 1].time_usec + 1000);
    }

    // Invalid provider data and recursive reads also leave the caller's buffer alone.
    adapter = (HakoRobotRuntimeIoAdapterV1){0};
    adapter.name = "invalid_encoder";
    adapter.kind = HAKO_ROBOT_RUNTIME_IO_SENSOR;
    adapter.data_type = ports.encoder_type;
    adapter.context = &encoder;
    adapter.read = invalid_read;
    CHECK(hako_robot_runtime_register_io(first, &adapter, sizeof(adapter), &bad_read)
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read_raw(first, bad_read, ports.encoder_type, &sentinel,
        sizeof(sentinel), &actual) == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH && actual == 0
        && sentinel.time_usec == 12345);
    RecursiveRead recursive = {NULL, ports.encoder_type};
    adapter.name = "recursive_encoder";
    adapter.context = &recursive;
    adapter.read = recursive_read;
    CHECK(hako_robot_runtime_register_io(first, &adapter, sizeof(adapter), &recursive.port)
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read(first, recursive.port, ports.encoder_type, &sentinel, sizeof(sentinel))
        == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT && sentinel.time_usec == 12345);

    CHECK(hako_robot_runtime_reset(first, 0) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read_raw_typed(first, typed_history, NULL, 0, &actual)
        == HAKO_ROBOT_RUNTIME_OK && actual == 0);
    CHECK(hako_robot_runtime_step(first, 100) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read_typed(first, typed_encoder, &encoder, sizeof(encoder))
        == HAKO_ROBOT_RUNTIME_OK
        && encoder.time_usec == 100000 && fabs(encoder.left_velocity) < 0.01
        && fabs(encoder.right_velocity) < 0.01);

    // Failed per-step conversion faults the execution. Reset discards its
    // retained payload and the same Runtime can advance again.
    adapter = (HakoRobotRuntimeIoAdapterV1){0};
    adapter.name = "faulting_update";
    adapter.kind = HAKO_ROBOT_RUNTIME_IO_INPUT;
    adapter.data_type = ports.twist_type;
    adapter.write = accept_command;
    adapter.update = fail_update;
    CHECK(hako_robot_runtime_register_io(first, &adapter, sizeof(adapter), &faulting)
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_write(first, faulting, ports.twist_type, &twist, sizeof(twist))
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_step(first, 1) == HAKO_ROBOT_RUNTIME_ERROR);
    CHECK(hako_robot_runtime_get_time(first, &time, &delta) == HAKO_ROBOT_RUNTIME_ERROR);
    CHECK(hako_robot_runtime_reset(first, 0) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_step(first, 1) == HAKO_ROBOT_RUNTIME_OK);

    // A passive model with zero physical actuators can publish custom data.
    CHECK(hako_robot_runtime_create(argv[2], &passive) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_get_io_count(passive, &count) == HAKO_ROBOT_RUNTIME_OK && count == 1);
    CHECK(external_register_battery(passive, &battery_port, &battery_type) == HAKO_ROBOT_RUNTIME_OK);
    BatteryStatus battery = {0};
    CHECK(hako_robot_runtime_step(passive, 100) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read(passive, battery_port, battery_type, &battery, sizeof(battery))
        == HAKO_ROBOT_RUNTIME_OK && battery.time_usec == 100000 && battery.voltage < 4.2);

    hako_robot_runtime_destroy(first);
    first = NULL;
    hako_robot_runtime_destroy(second);
    second = NULL;
    hako_robot_runtime_destroy(passive);
    passive = NULL;
    CHECK(external_released_contexts() == 9);
    puts("PASS: external fixed/variable C data types, Twist, trajectory, sampling, passive model and lifecycle");
    result = 0;

cleanup:
    hako_robot_runtime_destroy(first);
    hako_robot_runtime_destroy(second);
    hako_robot_runtime_destroy(passive);
    return result;
}
