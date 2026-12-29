#include "hakoniwa/robot_runtime/adapters/physics/mujoco/mujoco_state.hpp"

#include <cstdio>
#include <cstdlib>
#include <memory>

// A program that runs MuJoCo itself and has a callback of its own.
namespace ms = hakoniwa::robot_runtime::adapters::mujoco::mujoco_state;

#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            std::fprintf(stderr, "%d %s\n", __LINE__, #condition); \
            std::exit(1); \
        } \
    } while (false)

namespace {

struct Memory {
    std::vector<unsigned char> bytes;
    std::size_t at {};
    int refused {};

    void move(void* field, std::size_t size, HakoRobotRuntimeStateMode mode)
    {
        if (mode == HAKO_ROBOT_RUNTIME_STATE_SAVE) {
            const auto* p = static_cast<unsigned char*>(field);
            bytes.insert(bytes.end(), p, p + size);
        } else if (mode != HAKO_ROBOT_RUNTIME_STATE_ASK) {
            CHECK(size <= bytes.size() - at);
            if (field) std::memcpy(field, bytes.data() + at, size);
            at += size;
        }
    }
};

int run(Memory& memory, const mjModel& model, mjData& data, HakoRobotRuntimeStateMode mode,
    ms::Callbacks callbacks = ms::Callbacks::Caller)
{
    struct Context {
        Memory& memory;
        HakoRobotRuntimeStateMode mode;
    } context {memory, mode};
    memory.at = 0;
    memory.refused = 0;
    if (mode == HAKO_ROBOT_RUNTIME_STATE_SAVE) memory.bytes.clear();
    const HakoRobotRuntimeStateIo io {HAKO_ROBOT_RUNTIME_STATE_ABI, sizeof(io), mode, &context,
        [](void* p, const char*, HakoRobotRuntimeStateType type, void* field, std::uint64_t most) {
            constexpr std::size_t sizes[] {1, 2, 4, 8, 4, 8, 4, 8, 1};
            auto& c = *static_cast<Context*>(p);
            std::uint64_t bits {};
            std::memcpy(&bits, field, sizes[type]);
            c.memory.move(&bits, sizes[type], c.mode);
            const bool real = type == HAKO_ROBOT_RUNTIME_STATE_F32 || type == HAKO_ROBOT_RUNTIME_STATE_F64;
            if (!real && type != HAKO_ROBOT_RUNTIME_STATE_S32 && type != HAKO_ROBOT_RUNTIME_STATE_S64
                && bits > most) {
                ++c.memory.refused;
                return std::uint64_t {};
            }
            if (c.mode == HAKO_ROBOT_RUNTIME_STATE_LOAD) std::memcpy(field, &bits, sizes[type]);
            return real ? std::uint64_t {} : bits;
        },
        [](void* p, const char*, void* data, std::uint64_t size) {
            auto& c = *static_cast<Context*>(p);
            c.memory.move(c.mode == HAKO_ROBOT_RUNTIME_STATE_CHECK ? nullptr : data, size, c.mode);
        },
        [](void* p, const char*) { ++static_cast<Context*>(p)->memory.refused; }};
    if (ms::supported(io, model, data, callbacks) && ms::same_model(io, model, data)) {
        ms::data_state(io, model, data);
        CHECK(!ms::state::reads(io) || memory.at == memory.bytes.size());
    }
    return memory.refused;
}

using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

Model load(const char* mass)
{
    const auto xml = std::string(R"(<mujoco><option integrator="RK4" timestep="0.001"/><worldbody>
        <geom type="plane" size="5 5 .1"/>
        <body name="craft" pos="0 0 .3"><freejoint/><geom type="box" size=".2 .2 .05" mass=")")
        + mass + R"("/></body>
        <body pos=".1 0 1"><freejoint/><geom type="sphere" size=".05" mass=".1"/></body>
        </worldbody></mujoco>)";
    char error[256] {};
    mjSpec* spec = mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error));
    CHECK(spec);
    Model model(mj_compile(spec, nullptr), mj_deleteModel);
    mj_deleteSpec(spec);
    CHECK(model);
    return model;
}

std::vector<unsigned char> save(const mjModel& model, mjData& data)
{
    Memory memory;
    CHECK(run(memory, model, data, HAKO_ROBOT_RUNTIME_STATE_ASK) == 0);
    CHECK(run(memory, model, data, HAKO_ROBOT_RUNTIME_STATE_SAVE) == 0);
    return memory.bytes;
}

} // namespace

int main()
{
    const auto model = load("1");
    const auto other = load("1.5");
    mjcb_control = [](const mjModel*, mjData* d) {
        // Lifts the craft off the ground, on which it rests at first.
        d->xfrc_applied[6 + 2] = d->time > 0.6 ? 15 - d->qvel[2] : 0;
        d->xfrc_applied[6 + 3] = 0.01 * d->qvel[0];
    };
    const Data data(mj_makeData(model.get()), mj_deleteData);
    const auto step = [&](mjData& d, int count) {
        for (int i = 0; i < count; ++i) mj_step(model.get(), &d);
    };
    bool touched = false;
    bool flew = false;
    for (int part = 0; part < 12; ++part) {
        step(*data, 100);
        (data->ncon ? touched : flew) = true;
        Memory memory;
        memory.bytes = save(*model, *data);
        const auto saved = memory.bytes;

        const Data restored(mj_makeData(model.get()), mj_deleteData);
        step(*restored, 7 * part);
        const auto before = save(*model, *restored);
        CHECK(run(memory, *model, *restored, HAKO_ROBOT_RUNTIME_STATE_CHECK) == 0);
        CHECK(save(*model, *restored) == before);
        CHECK(run(memory, *model, *restored, HAKO_ROBOT_RUNTIME_STATE_LOAD) == 0);
        CHECK(save(*model, *restored) == saved);
        const Data straight(mj_copyData(nullptr, model.get(), data.get()), mj_deleteData);
        step(*straight, 250);
        step(*restored, 250);
        CHECK(save(*model, *restored) == save(*model, *straight));

        const Data wrong(mj_makeData(other.get()), mj_deleteData);
        CHECK(run(memory, *other, *wrong, HAKO_ROBOT_RUNTIME_STATE_CHECK) > 0);
    }
    CHECK(touched && flew);
    Memory memory;
    CHECK(run(memory, *model, *data, HAKO_ROBOT_RUNTIME_STATE_ASK, ms::Callbacks::None) == 1);
    mjcb_control = nullptr;
    CHECK(run(memory, *model, *data, HAKO_ROBOT_RUNTIME_STATE_ASK, ms::Callbacks::None) == 0);
}
