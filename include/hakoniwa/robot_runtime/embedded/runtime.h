#ifndef HAKONIWA_ROBOT_RUNTIME_EMBEDDED_RUNTIME_H
#define HAKONIWA_ROBOT_RUNTIME_EMBEDDED_RUNTIME_H

#include "hakoniwa/robot_runtime/embedded/types.h"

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

#define HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION 2U

typedef struct HakoRobotRuntime HakoRobotRuntime;
typedef struct HakoRobotRuntimeIo HakoRobotRuntimeIo;
typedef struct HakoRobotRuntimeTypedIo HakoRobotRuntimeTypedIo;

enum HakoRobotRuntimeStatus {
    HAKO_ROBOT_RUNTIME_OK = 0,
    HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT = -1,
    HAKO_ROBOT_RUNTIME_NOT_FOUND = -2,
    HAKO_ROBOT_RUNTIME_NOT_READY = -3,
    HAKO_ROBOT_RUNTIME_ERROR = -4,
    HAKO_ROBOT_RUNTIME_TYPE_MISMATCH = -5,
    HAKO_ROBOT_RUNTIME_SIZE_MISMATCH = -6,
    HAKO_ROBOT_RUNTIME_DIRECTION_MISMATCH = -7,
    HAKO_ROBOT_RUNTIME_BUFFER_TOO_SMALL = -8
};

typedef uint32_t HakoRobotRuntimeIoKind;
enum HakoRobotRuntimeIoKindId {
    HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND = 1,
    HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE = 2,
    HAKO_ROBOT_RUNTIME_IO_SENSOR = 3,
    HAKO_ROBOT_RUNTIME_IO_BODY_STATE = 4,
    HAKO_ROBOT_RUNTIME_IO_INPUT = 5,
    HAKO_ROBOT_RUNTIME_IO_OUTPUT = 6
};

typedef uint32_t HakoRobotRuntimeIoDirection;
enum HakoRobotRuntimeIoDirectionId {
    HAKO_ROBOT_RUNTIME_IO_READ = 1,
    HAKO_ROBOT_RUNTIME_IO_WRITE = 2
};

/* Immutable metadata of an I/O handle. name is owned by the Runtime. */
typedef struct HakoRobotRuntimeIoInfoV1 {
    const char* name;
    HakoRobotRuntimeIoKind kind;
    HakoRobotRuntimeIoDirection direction;
    HakoRobotRuntimeDataType data_type;
    HakoRobotRuntimeCommandType command_type;
    size_t data_size; /* fixed record size or maximum variable payload length */
    /* The command type and limits describe standard scalar actuator commands. */
    double command_min;
    double command_max;
} HakoRobotRuntimeIoInfoV1;

HAKO_ROBOT_RUNTIME_API uint32_t hako_robot_runtime_abi_version(void);
/* The message is owned by the calling thread until its next API operation. */
HAKO_ROBOT_RUNTIME_API const char* hako_robot_runtime_last_error(void);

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
 * Discover immutable I/O handles during initialization. Actuator names are
 * manifest component IDs; sensor names are sensor instance names. Body state
 * names are "<MultiDOF component ID>/<configured body name>".
 * Handles belong to their Runtime and remain valid through step and reset
 * until that Runtime is destroyed. Never free an I/O handle.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_get_io_count(
    const HakoRobotRuntime* runtime, size_t* count);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_get_io_at(
    const HakoRobotRuntime* runtime, size_t index, const HakoRobotRuntimeIo** out);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_find_io(
    const HakoRobotRuntime* runtime, HakoRobotRuntimeIoKind kind, const char* name,
    const HakoRobotRuntimeIo** out);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_get_io_info(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeIoInfoV1* out, size_t out_size);

/*
 * During initialization, bind a discovered I/O handle to the caller's
 * expected direction, data type, layout and fixed size or variable maximum.
 * Success returns an immutable typed handle owned by the same Runtime.
 * Rebinding the same port and contract returns the same handle. A typed
 * handle remains valid through subsequent port registration, step and reset.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_bind_io(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeIoDirection direction, HakoRobotRuntimeDataType expected_type,
    HakoRobotRuntimeDataLayout layout, size_t data_size,
    const HakoRobotRuntimeTypedIo** out);

/*
 * Every transfer checks handle ownership, direction and expected data type.
 * read/write require the exact size of a fixed-size data type.
 * read copies the record to caller-owned memory. Variable-size fields use
 * borrowed views as specified in types.h. A sensor which has not sampled yet
 * returns NOT_READY. A failed read leaves the output buffer untouched.
 *
 * For standard scalar actuator commands, the configured command type must
 * match and the value must be finite. The target is retained until replaced
 * or reset. The Plant applies limits. External adapters can register other
 * fixed-size and variable-size data types using io_extension.h.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_read(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeDataType expected_type, void* out, size_t out_size);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_write(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeDataType expected_type, const void* data, size_t data_size);

/*
 * Raw transfers work with fixed-size and variable-size data types. For read,
 * actual_size receives the payload length. NULL / 0 queries that length.
 * If capacity is insufficient, BUFFER_TOO_SMALL reports the required length
 * and leaves the buffer untouched. On other failures actual_size is zero.
 * A fixed-size raw write still requires the exact record size. A variable-size
 * raw write accepts up to the type's registered maximum, including zero bytes.
 * A raw copy of a standard record containing a borrowed view follows the same
 * lifetime rules as read().
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_read_raw(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeDataType expected_type, void* out, size_t capacity,
    size_t* actual_size);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_write_raw(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIo* io,
    HakoRobotRuntimeDataType expected_type, const void* data, size_t data_size);

/*
 * The typed transfer path uses the validated contract from bind_io. It needs
 * no type lookup or expected type argument. Ownership, direction, buffer
 * bounds and data-dependent command/adapter validation still apply.
 * Fixed/variable payload and borrowed-view contracts are identical to the
 * corresponding read/write and raw transfer functions.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_read_typed(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeTypedIo* io,
    void* out, size_t out_size);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_write_typed(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeTypedIo* io,
    const void* data, size_t data_size);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_read_raw_typed(
    const HakoRobotRuntime* runtime, const HakoRobotRuntimeTypedIo* io,
    void* out, size_t capacity, size_t* actual_size);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_write_raw_typed(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeTypedIo* io,
    const void* data, size_t data_size);

/*
 * Serialize calls to a given handle, including reads. Separate handles own
 * separate simulations. After an execution failure, reset or destroy the
 * handle before resuming. Configuration and API errors leave it usable.
 */

#ifdef __cplusplus
}
#endif
#endif
