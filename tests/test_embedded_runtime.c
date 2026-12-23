#include "hakoniwa/robot_runtime/embedded/runtime.h"

#include <math.h>
#include <stdio.h>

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
    HakoRobotRuntimeActuatorState left = {0}, right = {0};
    HakoRobotRuntimeBodyState body = {0};
    HakoRobotRuntimeRange range = {0};
    uint64_t time = 0, step = 0;
    int result = 1;

    CHECK(hako_robot_runtime_abi_version() == HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION);
    CHECK(hako_robot_runtime_create(NULL, &first) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(first == NULL);
    CHECK(hako_robot_runtime_create(argv[1], &first) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_create(argv[1], &second) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_get_time(first, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 0 && step == 1000);
    CHECK(hako_robot_runtime_get_body(first, "body/base", &body) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(body.sample_time_usec == 0 && body.orientation_xyzw[3] == 1.0);
    CHECK(hako_robot_runtime_get_range(first, "unknown", &range) == HAKO_ROBOT_RUNTIME_NOT_FOUND);
    CHECK(hako_robot_runtime_get_actuator(first, "unknown", &left) == HAKO_ROBOT_RUNTIME_NOT_FOUND);
    CHECK(hako_robot_runtime_set_actuator(first, "left", 3.0) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_set_actuator(first, "right", -2.0) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_set_actuator(first, "left", NAN) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(hako_robot_runtime_set_actuator(first, "unknown", 1.0) == HAKO_ROBOT_RUNTIME_NOT_FOUND);
    CHECK(hako_robot_runtime_step(first, 0) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);

    // A register-style write remains active across many simulation steps.
    CHECK(hako_robot_runtime_step(first, 500) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_get_time(first, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 500000);
    CHECK(hako_robot_runtime_get_actuator(first, "left", &left) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_get_actuator(first, "right", &right) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(left.sample_time_usec == time && right.sample_time_usec == time);
    CHECK(left.velocity_rad_per_sec > 2.5 && right.velocity_rad_per_sec < -1.5);
    CHECK(hako_robot_runtime_get_body(first, "body/base", &body) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(body.sample_time_usec == time);
    CHECK(hako_robot_runtime_get_time(second, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 0);
    CHECK(hako_robot_runtime_get_actuator(second, "left", &left) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(fabs(left.position_rad) < 1e-12 && fabs(left.velocity_rad_per_sec) < 1e-12);

    CHECK(hako_robot_runtime_reset(first, 500001) == HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT);
    CHECK(hako_robot_runtime_get_time(first, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 500000);
    CHECK(hako_robot_runtime_reset(first, 2000) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_step(first, 10) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(hako_robot_runtime_get_time(first, &time, &step) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(time == 12000);
    CHECK(hako_robot_runtime_get_actuator(first, "left", &left) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(fabs(left.velocity_rad_per_sec) < 1e-12);
    CHECK(hako_robot_runtime_get_actuator(first, "right", &right) == HAKO_ROBOT_RUNTIME_OK);
    CHECK(fabs(right.velocity_rad_per_sec) < 1e-12);

    puts("PASS: C ABI, independent runtimes, retained commands, physical time and reset");
    result = 0;
cleanup:
    hako_robot_runtime_destroy(second);
    hako_robot_runtime_destroy(first);
    return result;
}
