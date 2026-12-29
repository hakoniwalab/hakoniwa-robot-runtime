# Saving and restoring a Runtime

**The only host that uses this for now is Athrill with the EV3 board. The form of the values can change** without a
way to read older ones.

A host can save a Runtime between two steps and restore it in another process. The restored one goes on as the first
one did: commands, physics, sensors and their noise are the same, bit for bit, on the same system with the same MuJoCo.

## From the command line

With Athrill, two options save and restore the computer and the robot together. This saves at 60 s, and at 70 s to
compare, then goes on from 60 s and saves at 70 s again:

```sh
athrill3 --save 60s:ready --save 70s:first --machine <options>
athrill3 --restore ready --save 70s:second --machine <options>
diff -r first second && echo same
```

[Snapshots](https://github.com/toppers/athrill/blob/master/docs/snapshot.md) has the options, what is in the files and
what to know before giving them away. For an EV3 with a robot, a save takes about 0.1 s, a restore adds about 0.25 s to
the start and a snapshot has about 2 MB (Apple M2 Pro).

## From a host of your own

This is for the embedded Runtime, which its host drives step by step. The Runtime knows no file format: it gives the host
parts with values, and the host stores them. One function does everything:

```c
#include "hakoniwa/robot_runtime/embedded/state.h"

/* parts has your functions begin, end and refuse. refused is set by refuse. */
int32_t run(HakoRobotRuntime *runtime, HakoRobotRuntimeStateParts *parts, HakoRobotRuntimeStateMode mode)
{
    parts->mode = mode;
    return hako_robot_runtime_state(runtime, parts);
}

/* save, between two steps */
run(runtime, &parts, HAKO_ROBOT_RUNTIME_STATE_ASK);
if (!refused) run(runtime, &parts, HAKO_ROBOT_RUNTIME_STATE_SAVE);

/* restore, in a Runtime made with the same parts, ports and typed handles as before */
run(runtime, &parts, HAKO_ROBOT_RUNTIME_STATE_CHECK);
if (!refused) run(runtime, &parts, HAKO_ROBOT_RUNTIME_STATE_LOAD);
if (!refused) run(runtime, &parts, HAKO_ROBOT_RUNTIME_STATE_LOADED);
```

| Mode | Runtime | Host |
|---|---|---|
| `ASK` | says for each part whether it can be saved | collects the reasons |
| `SAVE` | gives the values | stores them |
| `CHECK` | reads the values and compares, changes nothing | collects the reasons |
| `LOAD` | takes the values | |
| `LOADED` | makes what follows from them | |

Look at the returned value of each call as well. A refusal on `CHECK` leaves the Runtime as it was.
After a refusal or an error on `LOAD` or `LOADED`, destroy the handle.

To compare, save both Runtimes at the same later step. All values are equal, byte for byte.

## Parts

| Kind | Name | Has |
|---|---|---|
| `settings` | kind/name of the part that follows | the current inputs of that part, also when there are none |
| `physics` | empty | all arrays and numbers of `mjData`, the friction that the Runtime has set, and a fingerprint of the model |
| `runtime` | empty | retained commands, the selection of the last step, the state that readers see, retained inputs of ports |
| `source`, `controller`, `publisher` | its ID | the values of a part of `RuntimeParts` |
| `port` | kind and name | the values of an I/O adapter of the provider |
| `sensors` | empty | the step count of the sensors and what they share |
| `sensor` | its name | the held reading, and the state of its adapter |
| `noise` | its name | the seed and the present drift, to be read and changed by people |

`mjData` is saved whole, not only `mj_getState`: values computed in the last step can be read before the next one, and
bodies that sleep are not in that state. Arrays of the arena have their place in it. No pointer is saved.
MuJoCo does not write all of the arena that it takes, as the indices of a dense Jacobian. Such parts are saved as 0, so
that equal runs give equal bytes. After a load they are 0 as well. With soft bodies and the `discrete` integrator this
includes the copies by island (`iacc`, `iefc_force` and so on): read `qacc` and `efc_force` instead.

The fingerprint is over all numbers and arrays of the `mjModel`, with the friction as loaded and without the places of its files.
The same model in another directory is accepted. Another model is refused on
`CHECK`, and so is a model that somebody has changed during the run in any other way.

A program that runs MuJoCo without the Runtime can save its `mjData` in the same way, with the header
`hakoniwa/robot_runtime/adapters/physics/mujoco/mujoco_state.hpp`. It needs no library. One that has set an `mjcb_...`
callback itself says so with `Callbacks::Caller`, and saves what the callback keeps.

## Your own parts

A command source, controller or publisher with state also implements `IStatefulPart`:

```cpp
class Loader : public IController, public IStatefulPart {
    void settings(const HakoRobotRuntimeSettings& out) const override
    {
        state::setting(out, "gain", gain_);
    }
    const char* state_type() const noexcept override { return "example,loader"; }
    std::uint32_t state_version() const noexcept override { return 1; }
    void state(const HakoRobotRuntimeStateIo& io) override
    {
        state::value(io, "loaded", loaded_);
        state::value(io, "since_usec", since_usec_);
    }
    ...
};
```

One that keeps nothing derives from `StatelessPart`. It still implements `settings()`. An I/O adapter uses
`HakoRobotRuntimeIoAdapterV2` and supplies its `settings` callback. A sensor
library has an entry point of its own, see `docs/spec/sensor-state.md` of hakoniwa-sensor-adapter.

Increase the version with every change of the values. Parts of RuntimeParts that share an object save it once.

## What is refused

On `ASK`, all reasons together:

- a source, controller, publisher, port, sensor or vibration model without these functions
- a setting name used twice in one part
- people and the vehicles they ride. They keep many values
- MuJoCo plugins and installed `mjcb_...` callbacks, as their state is unknown
- a Runtime whose step has failed

On `CHECK` and `LOAD` also other settings, another model, MuJoCo version, system, part, version of a part, or C++ standard library of the noise.

Connections, log files and windows are not saved. They are made by the normal start.

## Other settings

Each part gives its current inputs in a fixed order. The Runtime compares the values after reading and filling in
defaults. It compares the physics step, actuator limits and bindings, ports, sensor mounts, world and adapter
settings. A change can give a message like `gain was 0.1, now 0.2`. Paths, log and window options, thread counts,
initial poses, seeds and vehicle names may differ. The saved state includes the generators and startup draws.

The `settings` part has type `runtime/settings`, version 1. It comes before its part in every mode except `LOADED`.
All values are U64. First comes `names`, FNV-1a 64 over each name including its terminating zero, then one byte
for its kind (integer 0, real 1, text 2, count 3). Integers use two's complement, reals use double bits with
both zeros saved as zero, and text uses FNV-1a 64 over its bytes. A list starts with its count.

A host can return NULL from `begin()` for `settings` on `CHECK` and `LOAD` to skip that comparison. The host
must still advance past the saved part. The run may then go on differently.

## Another seed

The host may give another `seed` for a part `noise` on `CHECK` and `LOAD`. The world is the same up to that moment, and the
noise is another one from there on. The drift goes on from its present value.

## Forgotten members

`tools/state_fields.py` reads the members of the classes from the compiler. Each has to be used in `state()`
or listed with its reason in `docs/state-not-saved.txt`. The tool also checks `settings()` for members marked
`set up` and fields of the definition read by the embedded parts. A field covered elsewhere or omitted has a
reason after `constant`.
