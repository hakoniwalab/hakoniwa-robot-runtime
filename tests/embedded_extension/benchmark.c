#define _POSIX_C_SOURCE 200809L
#include <hakoniwa/robot_runtime/embedded/runtime.h>

#include <stdbool.h>
#include <stdio.h>
#include <time.h>

enum { ITERATIONS = 2000000, ROUNDS = 7 };

static uint64_t now_ns(void)
{
    struct timespec time;
    clock_gettime(CLOCK_MONOTONIC, &time);
    return (uint64_t)time.tv_sec * 1000000000ULL + (uint64_t)time.tv_nsec;
}

static double read_time(HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* raw,
    const HakoRobotRuntimeTypedIo* typed, bool bound)
{
    HakoRobotRuntimeActuatorStateV1 state;
    const uint64_t start = now_ns();
    if (bound) {
        for (int i = 0; i < ITERATIONS; ++i) {
            if (hako_robot_runtime_read_typed(runtime, typed, &state, sizeof(state)) != 0) {
                return -1;
            }
        }
    } else {
        for (int i = 0; i < ITERATIONS; ++i) {
            if (hako_robot_runtime_read(runtime, raw, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1,
                    &state, sizeof(state)) != 0) {
                return -1;
            }
        }
    }
    return (double)(now_ns() - start) / ITERATIONS;
}

static double write_time(HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* raw,
    const HakoRobotRuntimeTypedIo* typed, bool bound)
{
    const HakoRobotRuntimeActuatorCommandV1 command = {HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 2.0};
    const uint64_t start = now_ns();
    if (bound) {
        for (int i = 0; i < ITERATIONS; ++i) {
            if (hako_robot_runtime_write_typed(runtime, typed, &command, sizeof(command)) != 0) {
                return -1;
            }
        }
    } else {
        for (int i = 0; i < ITERATIONS; ++i) {
            if (hako_robot_runtime_write(runtime, raw, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1,
                    &command, sizeof(command)) != 0) {
                return -1;
            }
        }
    }
    return (double)(now_ns() - start) / ITERATIONS;
}

int main(int argc, char** argv)
{
    if (argc != 2) {
        fprintf(stderr, "Usage: %s manifest.json\n", argv[0]);
        return 1;
    }
    HakoRobotRuntime* runtime = NULL;
    const HakoRobotRuntimeIo *read_port = NULL, *write_port = NULL;
    const HakoRobotRuntimeTypedIo *read_typed = NULL, *write_typed = NULL;
    int result = 1;

    if (hako_robot_runtime_create(argv[1], &runtime) != 0
        || hako_robot_runtime_find_io(runtime, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE,
            "left", &read_port) != 0
        || hako_robot_runtime_find_io(runtime, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND,
            "left", &write_port) != 0
        || hako_robot_runtime_bind_io(runtime, read_port, HAKO_ROBOT_RUNTIME_IO_READ,
            HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
            sizeof(HakoRobotRuntimeActuatorStateV1), &read_typed) != 0
        || hako_robot_runtime_bind_io(runtime, write_port, HAKO_ROBOT_RUNTIME_IO_WRITE,
            HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
            sizeof(HakoRobotRuntimeActuatorCommandV1), &write_typed) != 0) {
        goto cleanup;
    }

    // Warm up both paths. Binding and physics steps are outside the measurement.
    if (read_time(runtime, read_port, read_typed, false) < 0
        || read_time(runtime, read_port, read_typed, true) < 0
        || write_time(runtime, write_port, write_typed, false) < 0
        || write_time(runtime, write_port, write_typed, true) < 0) {
        goto cleanup;
    }
    for (int i = 0; i < ROUNDS; ++i) {
        // Alternate the order to reduce the effect of CPU scheduling and warm-up.
        const int first = i % 2;
        double reads[2], writes[2];
        reads[first] = read_time(runtime, read_port, read_typed, first != 0);
        reads[1 - first] = read_time(runtime, read_port, read_typed, first == 0);
        writes[first] = write_time(runtime, write_port, write_typed, first != 0);
        writes[1 - first] = write_time(runtime, write_port, write_typed, first == 0);
        if (reads[0] < 0 || reads[1] < 0 || writes[0] < 0 || writes[1] < 0) {
            goto cleanup;
        }
        printf("round %d legacy_read %.2f typed_read %.2f legacy_write %.2f typed_write %.2f ns/call\n",
            i + 1, reads[0], reads[1], writes[0], writes[1]);
    }
    result = 0;

cleanup:
    if (result != 0) {
        fprintf(stderr, "%s\n", hako_robot_runtime_last_error());
    }
    hako_robot_runtime_destroy(runtime);
    return result;
}
