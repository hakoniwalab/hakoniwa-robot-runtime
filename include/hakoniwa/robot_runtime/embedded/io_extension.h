#ifndef HAKONIWA_ROBOT_RUNTIME_EMBEDDED_IO_EXTENSION_H
#define HAKONIWA_ROBOT_RUNTIME_EMBEDDED_IO_EXTENSION_H

#include "hakoniwa/robot_runtime/embedded/runtime.h"
#include "hakoniwa/robot_runtime/embedded/state.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * A process-wide type identity is (case-sensitive name, version).
 * Use a namespace-qualified name owned by the provider. Identical registrations
 * return the same ID; conflicting layout categories or sizes for the same identity fail.
 * The registry compares the declared layout category and byte size. Providers
 * must increment the version when fields, encoding or semantics change, even
 * when the byte size stays the same.
 * Custom IDs are allocated by the Runtime and must be resolved each process.
 * The Runtime copies the name. Type metadata stays valid for the process.
 */
typedef struct HakoRobotRuntimeDataTypeInfoV1 {
    const char* name;
    uint32_t version;
    HakoRobotRuntimeDataLayout layout;
    size_t byte_size; /* exact size for FIXED, maximum size for VARIABLE */
} HakoRobotRuntimeDataTypeInfoV1;

HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_register_data_type(
    const HakoRobotRuntimeDataTypeInfoV1* info, size_t info_size,
    HakoRobotRuntimeDataType* out);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_find_data_type(
    const char* name, uint32_t version, HakoRobotRuntimeDataType* out);
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_get_data_type_info(
    HakoRobotRuntimeDataType type, HakoRobotRuntimeDataTypeInfoV1* out,
    size_t out_size);

typedef struct HakoRobotRuntimeCommandSink HakoRobotRuntimeCommandSink;

/*
 * A read adapter returns an immutable byte view. Its storage must remain
 * valid until the enclosing read returns. The Runtime validates the size and
 * copies the bytes to the caller. NOT_READY indicates no sample is available.
 * A size query can call this function, so reads must not consume a sample.
 */
typedef int32_t (*HakoRobotRuntimeIoReadFnV1)(
    void* context, const HakoRobotRuntime* runtime,
    const void** data, size_t* data_size);

/*
 * A write adapter validates/decodes the caller's payload. It can submit
 * multiple scalar physical targets through the sink. All submitted targets
 * are committed together only if the callback and every submission succeed.
 *
 * An optional update callback receives the retained copy of a successfully
 * written payload and its original acceptance time before each physics step.
 * For each physical actuator, use at most one active update adapter. A successful
 * write to the same port replaces its retained input. Reset clears retained inputs.
 * Writing to another port leaves the active update in effect, and it can replace
 * the other port's target on the following physics step. Duplicate actuator targets
 * across active updates fail the step transaction and require a Runtime reset.
 * To switch modes without resetting, encode the mode in a single active adapter's
 * input. Independent input cancellation and ownership are tracked in issue #93.
 *
 * Retained payloads must be self-contained for the required lifetime.
 * Callbacks should decode byte buffers with memcpy to accommodate alignment.
 * The payload and command sink pointers supplied to a callback are valid
 * during that callback.
 * A provider that keeps private mutable state owns its validation and rollback.
 * Read and time queries on the Runtime are allowed from either callback.
 */
typedef int32_t (*HakoRobotRuntimeIoWriteFnV1)(
    void* context, const HakoRobotRuntime* runtime, const void* data,
    size_t data_size, uint64_t accepted_time_usec, HakoRobotRuntimeCommandSink* sink);

/* Optional output sampling runs after each completed physics step. */
typedef int32_t (*HakoRobotRuntimeIoSampleFnV1)(
    void* context, const HakoRobotRuntime* runtime);
typedef int32_t (*HakoRobotRuntimeIoResetFnV1)(
    void* context, uint64_t simulation_time_usec);
typedef void (*HakoRobotRuntimeIoReleaseFnV1)(void* context);

typedef struct HakoRobotRuntimeIoAdapterV1 {
    const char* name;
    HakoRobotRuntimeIoKind kind;
    HakoRobotRuntimeDataType data_type;
    void* context;
    HakoRobotRuntimeIoReadFnV1 read;
    HakoRobotRuntimeIoWriteFnV1 write;
    HakoRobotRuntimeIoWriteFnV1 update; /* optional, write ports only */
    HakoRobotRuntimeIoSampleFnV1 sample; /* optional, read ports only */
    HakoRobotRuntimeIoResetFnV1 reset; /* optional */
    HakoRobotRuntimeIoReleaseFnV1 release; /* optional */
} HakoRobotRuntimeIoAdapterV1;

/*
 * Optional state of an adapter, for hako_robot_runtime_state. Pass &v2.v1 to
 * hako_robot_runtime_register_io with sizeof(HakoRobotRuntimeIoAdapterV2).
 * The payload that the Runtime retains for a write port is saved by the Runtime.
 * An adapter registered as V1, or without state_type or settings, is refused by name when
 * the Runtime is to be saved. state_version 0 says that it has no state; state
 * may then be NULL. state_loaded is optional.
 */
typedef struct HakoRobotRuntimeIoAdapterV2 {
    HakoRobotRuntimeIoAdapterV1 v1;
    const char* state_type; /* copied */
    uint32_t state_version;
    void (*state)(void* context, const HakoRobotRuntimeStateIo* io);
    void (*state_loaded)(void* context);
    void (*settings)(void* context, const HakoRobotRuntimeSettings* out);
} HakoRobotRuntimeIoAdapterV2;

/*
 * Register a port on an existing Runtime. Type registration is independent
 * of port registration. Exactly one of read/write is required according to
 * kind. A name must be unique within its kind on that Runtime.
 * The Runtime copies the descriptor and name; successful registration transfers
 * the optional release callback to the Runtime. On failure the caller still
 * owns the context. Keep the provider code and borrowed context alive until
 * Runtime destruction. Reset keeps all registered handles and discards any
 * retained input before invoking the optional reset callback.
 *
 * Read, write, update and sample callbacks run synchronously and may inspect
 * I/O and read other ports on the same Runtime. Recursive reads of an active
 * port, mutations, recursive stepping/reset and destruction of that Runtime
 * from callbacks are rejected. Reset/release callbacks manage provider state.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_register_io(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeIoAdapterV1* adapter,
    size_t adapter_size, const HakoRobotRuntimeIo** out);

/*
 * A sink is valid only during its write/update callback. A target must be a
 * standard scalar actuator-command handle of this Runtime, with a matching
 * command type and a finite value. Duplicate target submissions within one
 * transaction are rejected. Any submission error invalidates the transaction.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_command_sink_set(
    HakoRobotRuntimeCommandSink* sink, const HakoRobotRuntimeIo* actuator,
    HakoRobotRuntimeCommandType command_type, double value);

#ifdef __cplusplus
}
#endif
#endif
