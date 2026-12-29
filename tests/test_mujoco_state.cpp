#include "hakoniwa/robot_runtime/adapters/physics/mujoco/mujoco_state.hpp"

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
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

// The same files in another directory are the same model. Another mesh or height is not.
void moved()
{
    namespace fs = std::filesystem;
    const fs::path base = fs::temp_directory_path() / ("mujoco_state_" + std::to_string(mj_version()) + "_"
        + std::to_string(reinterpret_cast<std::uintptr_t>(&base)));
    const auto print = [&](const char* place, const char* corner, float height) {
        const auto folder = base / place;
        fs::create_directories(folder);
        std::ofstream(folder / "part.obj") << "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 " << corner
            << "\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n";
        const std::int32_t size[] {2, 2};
        const float heights[] {0, 1, 0, height};
        std::ofstream field(folder / "ground.bin", std::ios::binary);
        field.write(reinterpret_cast<const char*>(size), sizeof(size));
        field.write(reinterpret_cast<const char*>(heights), sizeof(heights));
        field.close();
        std::ofstream(folder / "world.xml") << R"(<mujoco><asset><mesh name="part" file="part.obj"/>
            <hfield name="ground" file="ground.bin" size="1 1 1 .1"/></asset>
            <worldbody><geom type="hfield" hfield="ground"/>
            <body pos="0 0 3"><freejoint/><geom type="mesh" mesh="part"/></body></worldbody></mujoco>)";
        char error[1000] {};
        const Model model(mj_loadXML((folder / "world.xml").string().c_str(), nullptr, error, sizeof(error)),
            mj_deleteModel);
        if (!model) std::fprintf(stderr, "%s\n", error);
        CHECK(model);
        CHECK(model->npaths > 1);
        return ms::fingerprint(*model);
    };
    const auto first = print("a", "1", 1);
    CHECK(print("a/longer/place", "1", 1) == first);
    CHECK(print("mesh", "1.5", 1) != first);
    CHECK(print("height", "1", 2) != first);
    fs::remove_all(base);
}

// MuJoCo does not write all of the arena that it takes. What it leaves there must not be saved.
void leftovers()
{
    constexpr auto xml = R"(<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="5 5 .1"/>
        <body name="fixed" pos="3 3 1"><geom size=".1"/></body>
        <body name="box" pos="0 0 .06"><freejoint/><geom type="box" size=".2 .2 .05"/><site name="a"/></body>
        <body pos=".1 0 .3"><freejoint/><geom size=".05"/><site name="b"/></body>
        <body pos="1 0 .5"><joint name="h" axis="0 1 0" frictionloss=".01" range="-5 5" limited="true"/>
        <geom type="capsule" size=".04" fromto="0 0 0 .4 0 0"/></body></worldbody>
        <tendon><spatial range="0 .3" limited="true" frictionloss=".02"><site site="a"/><site site="b"/></spatial></tendon>
        <equality><weld body1="fixed" body2="world"/></equality>
        <actuator><motor joint="h"/><position joint="h" kp="5" kv=".1"/></actuator></mujoco>)";
    char error[256] {};
    mjSpec* spec = mj_parseXMLString(xml, nullptr, error, sizeof(error));
    CHECK(spec);
    const Model model(mj_compile(spec, nullptr), mj_deleteModel);
    mj_deleteSpec(spec);
    CHECK(model);
    const auto step = [&](mjData& data, int fill, int count) {
        for (int i = 0; i < count; ++i) {
            std::memset(static_cast<char*>(data.arena) + data.parena, fill, data.narena - data.parena);
            mj_step(model.get(), &data);
        }
    };
    bool roomy = false;
    for (const int jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
        for (const int solver : {mjSOL_PGS, mjSOL_CG, mjSOL_NEWTON}) {
            for (const int enable : {0, int(mjENBL_DIAGEXACT), int(mjENBL_IPC)}) {
                for (const int noslip : {0, 3}) {
                    if (enable == mjENBL_IPC && solver == mjSOL_PGS) continue;
                    model->opt.jacobian = jacobian;
                    model->opt.solver = solver;
                    model->opt.enableflags = enable;
                    model->opt.integrator = enable == mjENBL_DIAGEXACT ? mjINT_EULER : mjINT_DISCRETE;
                    model->opt.noslip_iterations = noslip;
                    const Data one(mj_makeData(model.get()), mj_deleteData);
                    const Data two(mj_makeData(model.get()), mj_deleteData);
                    for (int part = 0; part < 6; ++part) {
                        step(*one, 0x11, 25);
                        step(*two, 0x77, 25);
                        roomy |= one->nJ > one->nefc * model->nv;
                        CHECK(one->nefc && one->nisland);
                        Memory memory;
                        memory.bytes = save(*model, *one);
                        CHECK(memory.bytes == save(*model, *two));
                        // What is older than a step is then another in the two as well.
                        CHECK(run(memory, *model, *one, HAKO_ROBOT_RUNTIME_STATE_LOAD) == 0);
                    }
                    Memory memory;
                    memory.bytes = save(*model, *one);
                    const Data restored(mj_makeData(model.get()), mj_deleteData);
                    CHECK(run(memory, *model, *restored, HAKO_ROBOT_RUNTIME_STATE_LOAD) == 0);
                    step(*one, 0x11, 50);
                    step(*restored, 0x77, 50);
                    CHECK(save(*model, *one) == save(*model, *restored));
                }
            }
        }
    }
    CHECK(roomy);
}

} // namespace

int main()
{
    moved();
    leftovers();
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
