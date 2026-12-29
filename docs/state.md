# Saving and restoring a Runtime

A host can save a Runtime between two steps and restore it in another process. The restored one goes on as the first
one did: commands, physics, sensors and their noise are the same, bit for bit, on the same system with the same MuJoCo.

```c
#include "hakoniwa/robot_runtime/embedded/state.h"

int32_t hako_robot_runtime_state(HakoRobotRuntime *runtime, const HakoRobotRuntimeStateParts *parts);
```

This is for the embedded Runtime, which its host drives step by step. The Runtime knows no file format: it gives the host
parts with values, and the host stores them.

| Mode | Runtime | Host |
|---|---|---|
| `ASK` | says for each part whether it can be saved | collects the reasons |
| `SAVE` | gives the values | stores them |
| `CHECK` | reads the values and compares, changes nothing | collects the reasons |
| `LOAD` | takes the values | |
| `LOADED` | makes what follows from them | |

To restore, create the Runtime from the same manifest and with the same parts, ports and typed handles as before, then use
`CHECK`, `LOAD` and `LOADED`. If anything is refused, nothing was changed up to then.

## Parts

| Kind | Name | Has |
|---|---|---|
| `physics` | empty | all arrays and numbers of `mjData`, the friction that the Runtime has set, and a fingerprint of the model |
| `runtime` | empty | retained commands, the selection of the last step, the state that readers see, retained inputs of ports |
| `source`, `controller`, `publisher` | its ID | the values of a part of `RuntimeParts` |
| `port` | kind and name | the values of an I/O adapter of the provider |
| `sensors` | empty | the step count of the sensors and what they share |
| `sensor` | its name | the held reading, and the state of its adapter |
| `noise` | its name | the seed and the present drift, to be read and changed by people |

`mjData` is saved whole, not only `mj_getState`: values computed in the last step can be read before the next one, and
bodies that sleep are not in that state. Arrays of the arena have their place in it. No pointer is saved.

The fingerprint is over all numbers and arrays of the `mjModel`, with the friction as loaded. Another model is refused on
`CHECK`, and so is a model that somebody has changed during the run in any other way.

A program that runs MuJoCo without the Runtime can save its `mjData` in the same way, with the header
`hakoniwa/robot_runtime/adapters/physics/mujoco/mujoco_state.hpp`. It needs no library. One that has set an `mjcb_...`
callback itself says so with `Callbacks::Caller`, and saves what the callback keeps.

## Your own parts

A command source, controller or publisher that keeps anything also implements `IStatefulPart`:

```cpp
class Loader : public IController, public IStatefulPart {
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

One that keeps nothing derives from `StatelessPart`. An I/O adapter uses `HakoRobotRuntimeIoAdapterV2`. A sensor
library has an entry point of its own, see `docs/spec/sensor-state.md` of hakoniwa-sensor-adapter.

Increase the version with every change of the values. Parts of RuntimeParts that share an object save it once.

## What is refused

On `ASK`, all reasons together:

- a source, controller, publisher, port, sensor or vibration model without these functions
- people and the vehicles they ride. They keep many values, and come later
- MuJoCo plugins and installed `mjcb_...` callbacks, as their state is unknown
- a Runtime whose step has failed

On `CHECK` also another model, MuJoCo version, system, part, version of a part, or C++ standard library of the noise.

Connections, log files and windows are not saved. They are made by the normal start.

## Another seed

The host may give another `seed` for a part `noise` on `CHECK` and `LOAD`. The world is the same up to that moment, and the
noise is another one from there on. The drift goes on from its present value.

## Forgotten members

`tools/state_fields.py` reads the members of the classes from the compiler. Each has to be used in the state function,
or listed with its reason in `docs/state-not-saved.txt`. A new member in neither place fails the test.
