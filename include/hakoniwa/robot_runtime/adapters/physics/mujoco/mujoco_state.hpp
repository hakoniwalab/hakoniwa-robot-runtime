#pragma once

#include "hakoniwa/robot_runtime/runtime/state/stateful_part.hpp"

#include <mujoco/mujoco.h>
#include <mujoco/mjxmacro.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

/**
 * Saving and restoring an mjData (docs/state.md).
 *
 * Only headers: a program that runs MuJoCo without the Runtime can use this
 * as well. In the part of its physics it calls, in this order and with every
 * mode, supported(), same_model() and data_state(). If one of the first two
 * returns false, it goes no further.
 *
 * Do not call mj_forward after a restore. The values that it computes are
 * restored too.
 */
namespace hakoniwa::robot_runtime::adapters::mujoco::mujoco_state {

namespace state = runtime::state;

/** Who has set the mjcb_... callbacks of this process. */
enum class Callbacks {
    None,  /**< Nobody should have: an installed one is refused. */
    Caller /**< The caller, who saves what they keep. */
};

class Fingerprint {
public:
    void add(const void* bytes, std::size_t size)
    {
        const auto* p = static_cast<const unsigned char*>(bytes);
        for (std::size_t i = 0; i < size; ++i) {
            hash = (hash ^ p[i]) * 1099511628211ULL;
        }
    }

    template<class T>
    void add(const T& field)
    {
        add(&field, sizeof(field));
    }

    std::uint64_t hash {14695981039346656037ULL};
};

/** Where the files of the model were read from. The physics never uses it, so a model may be moved. */
inline bool is_place(std::string_view name)
{
    return name == "paths" || name == "npaths" || name == "mesh_pathadr" || name == "skin_pathadr"
        || name == "hfield_pathadr" || name == "tex_pathadr"
        || name == "nbuffer"; // The sum of all sizes, those of the paths too
}

/** friction: geom_friction as loaded, when the caller changes it during the run. */
inline std::uint64_t fingerprint(const mjModel& model, const mjtNum* friction = nullptr)
{
    Fingerprint result;
    const std::string_view version(mj_versionString());
    result.add(version.data(), version.size());
#define X(name) if (!is_place(#name)) result.add(model.name);
    MJMODEL_SIZES
    X(flg_gravcomp)
    X(flg_surfacevel)
    X(flg_adhesion)
#undef X
#define X(type, name, count) result.add(model.opt.name);
#define XVEC X
    MJOPTION_FIELDS
#undef X
#define X(name, count) result.add(model.stat.name);
    MJSTATISTIC_FIELDS
#undef X
#undef XVEC

#undef MJ_M
#define MJ_M(name) model.name
#define X(type, name, rows, cols) \
    if (!is_place(#name)) result.add(friction && std::string_view(#name) == "geom_friction" ? static_cast<const void*>(friction) \
        : static_cast<const void*>(model.name), sizeof(type) * model.rows * (cols));
    MJMODEL_POINTERS
#undef X
#undef MJ_M
#define MJ_M(name) name
    return result.hash;
}

/** Refuses with every reason why this simulation cannot be saved. */
inline bool supported(const HakoRobotRuntimeStateIo& io, const mjModel& model, const mjData& data,
    Callbacks callbacks = Callbacks::None)
{
    bool ok = true;
    const auto refuse = [&](const std::string& reason) {
        state::refuse(io, reason);
        ok = false;
    };
#define CALLBACK(name) if (callbacks == Callbacks::None && name) refuse(#name " is installed and its state is unknown")
    CALLBACK(mjcb_passive);
    CALLBACK(mjcb_control);
    CALLBACK(mjcb_contactfilter);
    CALLBACK(mjcb_sensor);
    CALLBACK(mjcb_time);
    CALLBACK(mjcb_act_dyn);
    CALLBACK(mjcb_act_gain);
    CALLBACK(mjcb_act_bias);
#undef CALLBACK
    if (model.nplugin || data.nplugin) {
        for (int i = 0; i < model.nplugin; ++i) {
            const char* name = mj_id2name(&model, mjOBJ_PLUGIN, i);
            refuse("plugin " + std::string(name ? name : std::to_string(i)) + " keeps private state");
        }
        if (!model.nplugin) {
            refuse("the data contains plugins");
        }
    }
    if (data.pstack || data.pbase || data.threadlock) {
        refuse("the physics stack is in use");
    }
    return ok;
}

// The sizes read on CHECK must describe the saved arena, even when the
// current simulation has a different set of contacts.
struct DataSizes {
#define X(type, name) type name {};
    MJDATA_SCALAR
#undef X
};

inline std::uint64_t limit(const mjModel& model, std::string_view name)
{
    const auto arena = static_cast<std::uint64_t>(model.narena);
    if (name == "pstack" || name == "pbase" || name == "nplugin") return 0;
    if (name == "parena" || name == "maxuse_stack" || name == "maxuse_arena") return arena;
    if (name == "ncon" || name == "maxuse_con") return arena / sizeof(mjContact);
    if (name == "ne") return model.nemax;
    if (name == "nf") return model.nv + model.ntendon;
    if (name == "nl") return model.njnt + model.ntendon;
    if (name == "nisland" || name == "ntree_awake") return model.ntree;
    if (name == "nbody_awake" || name == "nparent_awake") return model.nbody;
    if (name == "nidof" || name == "nv_awake") return model.nv;
    if (name == "efm_active") return 2;
    if (name == "nefmT") return model.ntendon;
    if (name == "nefmA") return model.nactuator;
    if (name == "nefmK" || name == "nefmconK" || name == "nefmL" || name == "nefmcon"
        || name == "nJ" || name == "nA" || name == "nY") return arena / sizeof(mjtNum);
    return arena / sizeof(int);
}

template<class T>
void scalar(const HakoRobotRuntimeStateIo& io, const mjModel& model,
    const char* name, T& field, T& saved)
{
    if (std::string_view(name) == "threadpool" || std::string_view(name) == "nbuffer"
        || std::string_view(name) == "narena") {
        return;
    }
    if constexpr (std::is_floating_point_v<T> || std::is_same_v<T, bool>) {
        state::value(io, name, field);
    } else {
        const auto most = std::min<std::uint64_t>(limit(model, name),
            std::numeric_limits<T>::max());
        std::uint64_t number = field;
        saved = static_cast<T>(state::value(io, name, number, most));
        if (io.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
            field = saved;
        }
    }
}

template<class T>
void array_state(const HakoRobotRuntimeStateIo& io, const char* name, T* data, std::size_t count)
{
    if (count) {
        io.bytes(io.context, name, data, count * sizeof(T));
    }
}

inline void array_state(const HakoRobotRuntimeStateIo& io, const char* name, mjTimerStat* data, std::size_t count)
{
    for (std::size_t i = 0; i < count; ++i) {
        state::value(io, name, data[i].duration);
        state::value(io, "number", data[i].number);
    }
}

inline void array_state(const HakoRobotRuntimeStateIo& io, const char*, mjSolverStat* data, std::size_t count)
{
    static_assert(sizeof(mjSolverStat) == 3 * sizeof(mjtNum) + 4 * sizeof(int));
    array_state(io, "solver", reinterpret_cast<unsigned char*>(data), count * sizeof(mjSolverStat));
}

inline void array_state(const HakoRobotRuntimeStateIo& io, const char*, mjWarningStat* data, std::size_t count)
{
    static_assert(sizeof(mjWarningStat) == 2 * sizeof(int));
    array_state(io, "warning", reinterpret_cast<unsigned char*>(data), count * sizeof(mjWarningStat));
}

/**
 * How many of the count elements of an array in the arena MuJoCo writes. It leaves
 * older bytes in the others and never reads them.
 */
inline std::size_t written(const mjModel& model, const DataSizes& sizes, std::string_view name, std::size_t count)
{
    if (!mj_isSparse(&model)) {
        // One block. Rows without any effect have a place in it after the nefc rows.
        if (name == "efc_J_rownnz" || name == "efc_J_rowadr" || name == "efc_J_rowsuper" || name == "efc_J_colind") {
            return 0;
        }
        if (name == "efc_J") {
            return std::min<std::size_t>(count, static_cast<std::size_t>(sizes.nefc) * model.nv);
        }
    }
    if (name == "ifrc_smooth" || name == "ifrc_constraint" || name == "iacc_smooth" || name == "iacc"
        || name == "iefc_force" || name == "iefc_aref" || name == "iefc_state") {
        // Copies for the primal solvers, when they work on one island at a time. With soft bodies the
        // discrete integrator can take all islands at once, which the data do not tell.
        const bool whole = (model.opt.enableflags & mjENBL_IPC)
            || (model.nflex && model.opt.integrator == mjINT_DISCRETE);
        return model.opt.solver == mjSOL_PGS || whole ? 0 : count;
    }
    // Lists with room for all tendons and actuators.
    if (name == "efm_tid" || name == "efm_ts" || name == "efm_tk") {
        return std::min<std::size_t>(count, sizes.nefmT);
    }
    if (name == "efm_aid" || name == "efm_as" || name == "efm_ak") {
        return std::min<std::size_t>(count, sizes.nefmA);
    }
    return count;
}

class Arena {
public:
    Arena(const HakoRobotRuntimeStateIo& io, const mjModel& model, mjData& data, const DataSizes& sizes)
        : io_(io), model_(model), base_(static_cast<unsigned char*>(data.arena)), used_(sizes.parena), sizes_(sizes)
    {
        if (!state::reads(io_)) {
            bytes_.resize(used_);
        }
    }

    template<class T>
    void pointer(const char* name, T*& field, std::size_t count)
    {
        const auto unset = used_ + 1;
        const std::string_view key(name);
        std::uint64_t offset = field
            ? reinterpret_cast<std::uintptr_t>(field) - reinterpret_cast<std::uintptr_t>(base_)
            : unset;
        offset = state::value(io_, name, offset, unset);
        if (offset == unset) {
            if (count && (key == "contact" || key == "efc_type" || key == "efc_id"
                    || key == "efc_J" || key == "efc_force" || key == "efc_state")) {
                state::refuse(io_, std::string(name) + " is missing from the arena");
            }
            if (io_.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
                field = nullptr;
            }
            return;
        }
        const auto contact_bytes = sizes_.ncon * sizeof(mjContact);
        if (offset > used_ || offset % alignof(T) || count > (used_ - offset) / sizeof(T)
            || (key == "contact" ? offset != 0 : count && offset < contact_bytes)) {
            state::refuse(io_, std::string(name) + " is outside the used arena or misaligned");
            return;
        }
        if (io_.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) {
            field = reinterpret_cast<T*>(base_ + offset);
        } else if (!state::reads(io_) && count) {
            // Only what was written has defined contents. The rest, gaps and
            // padding have bytes of an earlier use of the arena: save zeros.
            auto* dest = bytes_.data() + offset;
            std::memcpy(dest, field, written(model_, sizes_, key, count) * sizeof(T));
            if constexpr (std::is_same_v<T, mjContact>) {
                constexpr auto end = offsetof(mjContact, efc_address) + sizeof(int);
                for (std::size_t i = 0; i < count; ++i) {
                    std::memset(dest + i * sizeof(T) + end, 0, sizeof(T) - end);
                }
            }
        }
    }

    void transfer()
    {
        void* data = io_.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD ? base_ : bytes_.data();
        io_.bytes(io_.context, "arena", data, used_);
    }

private:
    const HakoRobotRuntimeStateIo& io_;
    const mjModel& model_;
    unsigned char* base_;
    std::size_t used_;
    const DataSizes& sizes_;
    std::vector<unsigned char> bytes_;
};

/** False: the saved values are of another model, MuJoCo or size of the arena. */
inline bool same_model(const HakoRobotRuntimeStateIo& io, const mjModel& model, const mjData& data,
    const mjtNum* friction = nullptr)
{
    return state::matches(io, "nbuffer", static_cast<std::uint64_t>(data.nbuffer))
        && state::matches(io, "narena", static_cast<std::uint64_t>(data.narena))
        && state::matches(io, "model", fingerprint(model, friction));
}

/** Everything in data, between two steps. */
inline void data_state(const HakoRobotRuntimeStateIo& io, const mjModel& model, mjData& data)
{
    DataSizes sizes;
#define X(type, name) scalar(io, model, #name, data.name, sizes.name);
    MJDATA_SCALAR
#undef X
    // A dense Jacobian also has room for the rows without any effect. The arena limits it.
    const auto rows = std::int64_t(sizes.nefc) * model.nv;
    if (sizes.ne + std::int64_t(sizes.nf) + sizes.nl > sizes.nefc
        || sizes.nisland > sizes.nidof || sizes.nisland > sizes.nefc
        || (mj_isSparse(&model) ? sizes.nJ > rows : sizes.nJ < rows)
        || sizes.nA > std::int64_t(sizes.nefc) * sizes.nefc
        || sizes.nY > rows
        || static_cast<std::size_t>(sizes.ncon) > sizes.parena / sizeof(mjContact)
        || static_cast<std::size_t>(sizes.nefc) > sizes.parena / sizeof(int)) {
        state::refuse(io, "the constraint counts do not fit in the arena");
        return;
    }
#define X(type, name, rows, cols) array_state(io, #name, data.name, (rows) * (cols));
    MJDATA_VECTOR
#undef X
#define X(type, name, rows, cols) array_state(io, #name, data.name, model.rows * (cols));
    MJDATA_POINTERS
#undef X
    Arena arena(io, model, data, sizes);
#undef MJ_M
#undef MJ_D
#define MJ_M(name) model.name
#define MJ_D(name) sizes.name
#define X(type, name, rows, cols) arena.pointer(#name, data.name, (rows) * (cols));
    MJDATA_ARENA_POINTERS
#undef X
#undef MJ_M
#undef MJ_D
#define MJ_M(name) name
#define MJ_D(name) name
    arena.transfer();
}

} // namespace hakoniwa::robot_runtime::adapters::mujoco::mujoco_state
