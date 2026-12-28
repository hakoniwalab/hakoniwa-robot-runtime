# Runtime Schemas

This directory contains JSON Schemas whose configuration semantics are owned by `hakoniwa-robot-runtime`.

Current Runtime-owned schemas:

- `components/joint-trajectory-controller.schema.json`
- `components/joy-manual-controller.schema.json`
- `components/ackermann-controller.schema.json`
- `components/multi-dof-joint-state-output.schema.json`
- `components/mirror-body-controller.schema.json`
- `components/impulse-collision-output.schema.json`
- `components/geom-friction-controller.schema.json`
- `components/sensor-instances.schema.json`
- `components/sensor-output.schema.json`
- `input/logical-joy-layout.schema.json`
- `runtime/asset-manifest.schema.json` for Robot Runtime asset manifests, including the optional `robots` list
- `runtime/embedded-asset-manifest.schema.json` for the physical component subset loaded by the embedded C API
- `runtime/actuator-runtime.schema.json`
- `runtime/state-publishers.schema.json` for joint and body state outputs through an Endpoint

These files are the source of truth for the corresponding Runtime-owned contracts. Consumers should reference the stable `https://hakoniwa.dev/schemas/...` IDs and resolve them to this repository during local validation.

Logical Joy layout instances are owned by the consuming Robot Pack / Application. The Runtime owns the layout format and validation semantics because `JoyManualController` consumes the logical axis/button names.

The duplicate copies formerly kept in `hakoniwa-robot-arm-pack` for migration have been removed.

Some related schemas are still hosted in other repositories. For example, joint actuator / JointState output schemas are currently present in `hakoniwa-mujoco-robots`, while PDU / Endpoint schemas are owned by `hakoniwa-pdu-endpoint`. Their Runtime-side semantics and cross-reference rules are documented in [`../docs/configuration.md`](../docs/configuration.md).
