# State publishers

A C++ host can send joint states and body poses from each Runtime step to PDU
channels. `load_state_publishers` reads one JSON file, starts one shared output
Endpoint and returns a publisher for each channel. The last publisher to be
released stops and closes the Endpoint.

## Build

Use the optional static library in the host that composes the Runtime. Set
`RUNTIME_ROOT` to the Runtime source directory, `HAKONIWA_PDU_TYPES_DIR` to the
generated `pdu/types` directory and `HAKONIWA_MUJOCO_ROBOTS_ROOT` to the MuJoCo
Robots source directory. The writers use its PDU adapters and the SDK headers
from `mujoco::mujoco` or `MUJOCO_ROOT/include`. The Endpoint package provides
the `nlohmann_json::nlohmann_json` target when needed.

```cmake
find_package(hakoniwa_pdu_endpoint CONFIG REQUIRED)
include("${RUNTIME_ROOT}/cmake/HakoniwaRobotRuntimeStatePublishers.cmake")

hakoniwa_robot_runtime_add_state_publishers(state_publishers
    PDU_TYPES_DIR "${HAKONIWA_PDU_TYPES_DIR}"
    DEFINITIONS ${HAKO_RUNTIME_PLANT_DIRECTIVE_DEFINE}=1 ${HAKO_RUNTIME_SENSOR_DEFINE}=1)
target_link_libraries(host PRIVATE state_publishers)
```

Use the same feature definitions as the Runtime sources in your host. The
example enables plant directives and sensors. These features add fields to
`RobotState`, so mismatched definitions change the offsets of its members.
The library passes its definitions to consumers through CMake's public usage
requirements. Omit `DEFINITIONS` when the host uses the default layout.

## Compose the Runtime

```cpp
#include "hakoniwa/robot_runtime/adapters/endpoint/state_publishers.hpp"
#include "hakoniwa/robot_runtime/embedded/runtime_parts.hpp"

#include <utility>

namespace rr = hakoniwa::robot_runtime;

rr::embedded::RuntimeParts parts;
parts.publishers = rr::adapters::hakoniwa::load_state_publishers("config/states.json");
HakoRobotRuntime* runtime = nullptr;
const auto result = rr::embedded::create("manifest.json", std::move(parts), &runtime);
```

To keep publishers already in `parts`, append the returned entries to
`parts.publishers` before calling `create`.

## Configuration

The [schema](../schemas/runtime/state-publishers.schema.json) describes the
file structure. This example sends the tool pose first, followed by two
joint states in wrist, base order.

```json
{
  "endpoint": "link/sender.json",
  "update_rate_hz": 50,
  "body_poses": [
    {"robot": "arm", "pdu": "pose", "frame_id": "world", "bodies": {"tool": "tip"}}
  ],
  "joint_states": [
    {"robot": "arm", "pdu": "joints", "joints": {"wrist": "motor_b", "base": "motor_a"}}
  ]
}
```

| Key | Type | Meaning |
| --- | --- | --- |
| `endpoint` | String | Required path to the output Endpoint configuration. Relative paths start at the directory containing the publishers file. |
| `update_rate_hz` | Number | Required positive frequency in hertz for every output. |
| `joint_states` | Array of objects | Optional outputs of type `sensor_msgs/JointState` with positions, velocities and efforts. |
| `body_poses` | Array of objects | Optional outputs of type `sensor_msgs/MultiDOFJointState` with poses and linear and angular velocities. |

At least one array must contain an output. Publishers follow the order of
the arrays in the file and the order of entries within each array. The
period in microseconds is one million divided by the rate, rounded to the
nearest integer. It must be representable and at least one microsecond.
At 50 Hz, the first output is due at 20 ms of simulation time, then every
20 ms. If a step crosses a scheduled time, the publisher sends the sample
at that step and stamps it with the sample time.

Each output requires the following keys for its type.

| Key | Type | Meaning |
| --- | --- | --- |
| `robot` | String | Robot name in the Endpoint PDU definition. |
| `pdu` | String | Channel name for that robot. The publisher ID is `robot/pdu`. |
| `joints` | Object of strings | For `joint_states`, maps each outgoing joint name to a Runtime actuator ID (`ActuatorState::actuator_id`). |
| `frame_id` | String | For `body_poses`, the reference frame label in the outgoing header. |
| `bodies` | Object of strings | For `body_poses`, maps each outgoing name to a Runtime body state ID (`BodyState::body_id`). |

Strings and mappings must be nonempty. Mapping order determines the order
of values in the message. A state ID may appear once per output and can be
reused in another output. Each robot and PDU pair must be unique across the
whole file. Its channel must have the expected type and a nonzero size.

## Errors

The loader throws `std::invalid_argument` with the file path and reason for
read or JSON errors, duplicate keys anywhere in the file, unknown or
missing keys, invalid values, duplicate channels and Endpoint failures.
Each publisher checks its bindings against the Runtime state when publishing.
A missing state ID on a scheduled step produces a component error. A send
failure produces a degraded status.

## Tests

Configure `tests/state_publishers` as a separate CMake project with the
paths above and the Endpoint installation on `CMAKE_PREFIX_PATH`. The plain
and plant directive tests use a memory cache. The separate
`state-publishers-udp` test uses loopback UDP. Set `Python3_EXECUTABLE` to
an interpreter with `jsonschema` to enable schema validation.
