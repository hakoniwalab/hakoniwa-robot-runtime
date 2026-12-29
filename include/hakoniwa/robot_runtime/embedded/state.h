#ifndef HAKONIWA_ROBOT_RUNTIME_EMBEDDED_STATE_H
#define HAKONIWA_ROBOT_RUNTIME_EMBEDDED_STATE_H

/*
 * Save a running Runtime and restore it in another one, also in another
 * process (docs/state.md). The host decides where the values go. All five
 * modes use one function, so saving and restoring cannot differ in order.
 */

#include "hakoniwa/robot_runtime/embedded/runtime.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HAKO_ROBOT_RUNTIME_STATE_ABI 1U

typedef enum HakoRobotRuntimeStateMode {
    HAKO_ROBOT_RUNTIME_STATE_ASK = 0,   /* can it be saved? */
    HAKO_ROBOT_RUNTIME_STATE_SAVE = 1,
    HAKO_ROBOT_RUNTIME_STATE_CHECK = 2, /* read and compare, change nothing */
    HAKO_ROBOT_RUNTIME_STATE_LOAD = 3,  /* take the values, no effect on others */
    HAKO_ROBOT_RUNTIME_STATE_LOADED = 4 /* every part has its values */
} HakoRobotRuntimeStateMode;

typedef enum HakoRobotRuntimeStateType {
    HAKO_ROBOT_RUNTIME_STATE_U8 = 0,
    HAKO_ROBOT_RUNTIME_STATE_U16 = 1,
    HAKO_ROBOT_RUNTIME_STATE_U32 = 2,
    HAKO_ROBOT_RUNTIME_STATE_U64 = 3,
    HAKO_ROBOT_RUNTIME_STATE_S32 = 4,
    HAKO_ROBOT_RUNTIME_STATE_S64 = 5,
    HAKO_ROBOT_RUNTIME_STATE_F32 = 6,
    HAKO_ROBOT_RUNTIME_STATE_F64 = 7,
    HAKO_ROBOT_RUNTIME_STATE_BOOL = 8 /* field is a uint8_t with 0 or 1 */
} HakoRobotRuntimeStateType;

/* Current inputs in a fixed order. Use unique names. Give a list's count
 * before its members, e.g. "harmonics" then "harmonics.0.order". */
typedef struct HakoRobotRuntimeSettings {
    uint32_t abi;
    uint32_t struct_size;
    void* context;
    void (*integer)(void* context, const char* name, int64_t value);
    void (*real)(void* context, const char* name, double value);
    void (*text)(void* context, const char* name, const char* value, size_t size);
    void (*count)(void* context, const char* name, size_t value);
} HakoRobotRuntimeSettings;

/* The values of one part, in a fixed order. Names are for messages and readable files. */
typedef struct HakoRobotRuntimeStateIo {
    uint32_t abi;
    uint32_t struct_size;
    HakoRobotRuntimeStateMode mode;
    void* context;
    /*
     * ASK, SAVE: gives *field. CHECK: compares the saved value with most and
     * leaves *field as it is. LOAD: writes the saved value to *field.
     * most: the largest valid value of an unsigned integer or BOOL.
     * field is NULL when there is no place for the value now.
     * Returns the bits of the integer (the saved one on CHECK and LOAD),
     * or 0 for a floating-point number and for a refused value.
     */
    uint64_t (*value)(void* context, const char* name, HakoRobotRuntimeStateType type,
        void* field, uint64_t most);
    /*
     * ASK, SAVE: gives the bytes. CHECK: only checks that they are there and
     * leaves data as it is; data is NULL when there is no place for them now.
     * LOAD: writes the saved bytes to data.
     */
    void (*bytes)(void* context, const char* name, void* data, uint64_t size);
    /* The part cannot be saved, or the saved values do not fit. */
    void (*refuse)(void* context, const char* reason);
} HakoRobotRuntimeStateIo;

typedef struct HakoRobotRuntimeStateParts {
    uint32_t abi;
    uint32_t struct_size;
    HakoRobotRuntimeStateMode mode;
    void* context;
    /*
     * The values of a part, until end(). kind and name together are unique.
     * type and version say what the values are; version 0: it has none.
     * NULL: nothing to do for the part (it was refused, or mode is LOADED).
     * For "settings", NULL skips the part. There are no settings in LOADED.
     * A part of kind "noise" is for people to read and change: its values are
     * few and have unique names, first "seed".
     */
    const HakoRobotRuntimeStateIo* (*begin)(void* context, const char* kind, const char* name,
        const char* type, uint32_t version);
    void (*end)(void* context);
    /* The part cannot be saved or restored. */
    void (*refuse)(void* context, const char* kind, const char* name, const char* reason);
} HakoRobotRuntimeStateParts;

/*
 * Give all parts of the Runtime to parts, for parts->mode, always in the same
 * order. Call it between two steps.
 *
 * Save: ASK, and if nothing was refused, SAVE. Neither changes the Runtime.
 * Restore: create a Runtime with the parts as usual, then
 * CHECK, and if nothing was refused, LOAD and LOADED. No step, publication or
 * callback of an I/O adapter other than its state or settings functions happens.
 *
 * Refusals go to parts and io, and are not errors of this function. After a
 * refusal or error in LOAD or LOADED the handle must be destroyed.
 */
HAKO_ROBOT_RUNTIME_API int32_t hako_robot_runtime_state(
    HakoRobotRuntime* runtime, const HakoRobotRuntimeStateParts* parts);

#ifdef __cplusplus
}
#endif
#endif
