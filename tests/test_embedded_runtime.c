#include "hakoniwa/robot_runtime/embedded/runtime.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(expression)                                                       \
    do {                                                                        \
        if (!(expression)) {                                                    \
            fprintf(stderr, "%s:%d: %s: %s\n", __FILE__, __LINE__, #expression, \
                hako_robot_runtime_last_error());                                \
            goto cleanup;                                                       \
        }                                                                       \
    } while (0)

int main(int argc, char** argv)
{
    if (argc != 2) {
        return 1;
    }

    HakoRobotRuntime* first = NULL;
    HakoRobotRuntime* second = NULL;
    const HakoRobotRuntimeIo *left_command = NULL, *right_command = NULL;
    const HakoRobotRuntimeIo *left_state = NULL, *right_state = NULL, *body_state = NULL;
    const HakoRobotRuntimeIo *second_left = NULL, *io = NULL;
    const HakoRobotRuntimeTypedIo *typed_left_command = NULL, *typed_left_state = NULL;
    const HakoRobotRuntimeTypedIo *typed_body = NULL, *typed_second = NULL, *typed = NULL;
    HakoRobotRuntimeIoInfoV1 info = {0};
    HakoRobotRuntimeActuatorStateV1 left = {0}, right = {0};
    HakoRobotRuntimeBodyStateV1 body = {0};
    HakoRobotRuntimeActuatorCommandV1 command = {HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 3.0};
    uint64_t time = 0, step = 0;
    size_t count = 0;
    int result = 1;

    CHECK(hako_robot_runtime_abi_version() == HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION);
    CHECK(hako_robot_runtime_create(NULL, &first) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(first == NULL);
    CHECK(hako_robot_runtime_create(argv[1], &first) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_create(argv[1], &second) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_get_time(first, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 0 && step == 1000);
    CHECK(hako_robot_runtime_get_io_count(first, &count) == HAKO_ROBOT_RUNTIME_OK && count == 5);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND,
        "left", &left_command) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND,
        "right", &right_command) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE,
        "left", &left_state) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE,
        "right", &right_state) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_BODY_STATE,
        "body/base", &body_state) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_find_io(second, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE,
        "left", &second_left) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_get_io_at(first, 0, &io) == HAKO_ROBOT_RUNTIME_OK && io == left_command);
    CHECK(hako_robot_runtime_get_io_at(first, count, &io) == HAKO_ROBOT_RUNTIME_NOT_FOUND && io == NULL);
    CHECK(hako_robot_runtime_get_io_info(first, left_command, &info, sizeof(info)) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(strcmp(info.name, "left") == 0 && info.kind == HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND);
    CHECK(info.data_type == HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1
        && info.data_size == sizeof(command) && info.direction == HAKO_ROBOT_RUNTIME_IO_WRITE);
    CHECK(info.command_type == HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY
        && info.command_min == -10.0 && info.command_max == 10.0);
    CHECK(hako_robot_runtime_bind_io(first, left_command, HAKO_ROBOT_RUNTIME_IO_READ,
        HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(command), &typed) == HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH && typed == NULL);
    CHECK(hako_robot_runtime_bind_io(first, left_command, HAKO_ROBOT_RUNTIME_IO_WRITE,
        HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(command), &typed) == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH && typed == NULL);
    CHECK(hako_robot_runtime_bind_io(first, left_command, HAKO_ROBOT_RUNTIME_IO_WRITE,
        HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_DATA_VARIABLE,
        sizeof(command), &typed) == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH && typed == NULL);
    CHECK(hako_robot_runtime_bind_io(first, left_command, HAKO_ROBOT_RUNTIME_IO_WRITE,
        HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(command) - 1, &typed) == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH && typed == NULL);
    CHECK(hako_robot_runtime_bind_io(first, second_left, HAKO_ROBOT_RUNTIME_IO_READ,
        HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(left), &typed) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT && typed == NULL);
    CHECK(hako_robot_runtime_bind_io(first, left_command, HAKO_ROBOT_RUNTIME_IO_WRITE,
        HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(command), &typed_left_command) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_bind_io(first, left_command, HAKO_ROBOT_RUNTIME_IO_WRITE,
        HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(command), &typed) == HAKO_ROBOT_RUNTIME_OK && typed == typed_left_command);
    CHECK(hako_robot_runtime_bind_io(first, left_state, HAKO_ROBOT_RUNTIME_IO_READ,
        HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(left), &typed_left_state) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_bind_io(first, body_state, HAKO_ROBOT_RUNTIME_IO_READ,
        HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(body), &typed_body) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_bind_io(second, second_left, HAKO_ROBOT_RUNTIME_IO_READ,
        HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
        sizeof(left), &typed_second) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read_typed(first, typed_second, &left, sizeof(left))
        == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(hako_robot_runtime_read_typed(first, (const HakoRobotRuntimeTypedIo*)left_state,
        &left, sizeof(left)) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(hako_robot_runtime_read_typed(first, typed_left_command, &command, sizeof(command))
        == HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH);
    CHECK(hako_robot_runtime_write_typed(first, typed_left_state, &left, sizeof(left))
        == HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH);
    CHECK(hako_robot_runtime_read_typed(first, typed_body, &body, sizeof(body))
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read_raw_typed(first, typed_body, NULL, 0, &count)
        == HAKO_ROBOT_RUNTIME_OK && count == sizeof(body));
    CHECK(hako_robot_runtime_get_io_info(first, left_command, &info, sizeof(info) - 1)
        == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH);
    CHECK(hako_robot_runtime_read(first, body_state, HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1,
        &body, sizeof(body)) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(body.sample_time_usec == 0 && body.orientation_xyzw[3] == 1.0);
    CHECK(hako_robot_runtime_find_io(first, HAKO_ROBOT_RUNTIME_IO_SENSOR,
        "unknown", &io) == HAKO_ROBOT_RUNTIME_NOT_FOUND && io == NULL);
    CHECK(hako_robot_runtime_read(first, second_left, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1,
        &left, sizeof(left)) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(hako_robot_runtime_read(first, left_command, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1,
        &command, sizeof(command)) == HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH);
    CHECK(hako_robot_runtime_write_typed(first, typed_left_command,
        &command, sizeof(command)) == HAKO_ROBOT_RUNTIME_OK);
    command.value = -2.0;
    CHECK(hako_robot_runtime_write(first, right_command, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1,
        &command, sizeof(command)) == HAKO_ROBOT_RUNTIME_OK);
    // The declaration and the payload are both validated before accepting a command.
    CHECK(hako_robot_runtime_write(first, left_command, HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1,
        &command, sizeof(command)) == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH);
    CHECK(hako_robot_runtime_write(first, left_command, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1,
        &command, sizeof(command) - 1) == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH);
    CHECK(hako_robot_runtime_write_typed(first, typed_left_command,
        &command, sizeof(command) - 1) == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH);
    CHECK(hako_robot_runtime_write(first, left_state, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1,
        &command, sizeof(command)) == HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH);
    command.command_type = HAKO_ROBOT_RUNTIME_COMMAND_POSITION;
    CHECK(hako_robot_runtime_write(first, left_command, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1,
        &command, sizeof(command)) == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH);
    CHECK(hako_robot_runtime_write_typed(first, typed_left_command,
        &command, sizeof(command)) == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH);
    command.command_type = HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY;
    command.value = NAN;
    CHECK(hako_robot_runtime_write(first, left_command, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1,
        &command, sizeof(command)) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    left.position_rad = 123.0;
    CHECK(hako_robot_runtime_read(first, left_state, HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1,
        &left, sizeof(left)) == HAKO_ROBOT_RUNTIME_TYPE_MISMATCH && left.position_rad == 123.0);
    CHECK(hako_robot_runtime_read(first, left_state, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1,
        &left, sizeof(left) - 1) == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH && left.position_rad == 123.0);
    CHECK(hako_robot_runtime_read_typed(first, typed_left_state, &left, sizeof(left) - 1)
        == HAKO_ROBOT_RUNTIME_SIZE_MISMATCH && left.position_rad == 123.0);
    CHECK(hako_robot_runtime_step(first, 0) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);

    // A register-style write remains active across many simulation steps.
    CHECK(hako_robot_runtime_step(first, 500) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_get_time(first, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 500000);
    CHECK(hako_robot_runtime_read_typed(first, typed_left_state, &left, sizeof(left))
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_read(first, right_state, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1,
        &right, sizeof(right)) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(left.sample_time_usec == time && right.sample_time_usec == time);
    CHECK(left.velocity_rad_per_sec > 2.5 && right.velocity_rad_per_sec < -1.5);
    CHECK(hako_robot_runtime_read(first, body_state, HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1,
        &body, sizeof(body)) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(body.sample_time_usec == time);
    CHECK(hako_robot_runtime_get_time(second, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 0);
    CHECK(hako_robot_runtime_read(second, second_left, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1,
        &left, sizeof(left)) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(fabs(left.position_rad) < 1e-12 && fabs(left.velocity_rad_per_sec) < 1e-12);

    CHECK(hako_robot_runtime_reset(first, 500001) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(hako_robot_runtime_get_time(first, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 500000);
    CHECK(hako_robot_runtime_reset(first, 2000) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_step(first, 10) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_get_time(first, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 12000);
    CHECK(hako_robot_runtime_read_typed(first, typed_left_state, &left, sizeof(left))
        == HAKO_ROBOT_RUNTIME_OK);
    CHECK(fabs(left.velocity_rad_per_sec) < 1e-12);
    CHECK(hako_robot_runtime_read(first, right_state, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1,
        &right, sizeof(right)) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(fabs(right.velocity_rad_per_sec) < 1e-12);

    puts("PASS: typed C ABI, handle ownership, retained commands, physical time and reset");
    result = 0;
cleanup:
    hako_robot_runtime_destroy(second);
    hako_robot_runtime_destroy(first);
    return result;
}
