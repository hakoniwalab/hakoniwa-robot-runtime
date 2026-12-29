#!/usr/bin/env python3
"""Check the fields reachable from the embedded snapshot against the state visitors."""

import argparse
import json
import re
from pathlib import Path
import shlex
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
MUJOCO = "src/adapters/physics/mujoco/"
DEFINITIONS = set(re.findall(r"^struct (\w+) \{",
    (ROOT / "include/hakoniwa/robot_runtime/runtime/runtime_definition.hpp").read_text(), re.M))
DEFINITIONS.add("ActuatorLimits")
# Clang prints one JSON object per matching declaration.
SOURCES = (
    ("src/embedded/state.cpp", "HakoRobotRuntime"),
    ("src/embedded/runtime.cpp", "hakoniwa::robot_runtime::embedded::detail::"),
    ("src/embedded/io.cpp", "hakoniwa::robot_runtime::embedded::detail::"),
    ("src/embedded/state.cpp", "hakoniwa::robot_runtime::"),
    (MUJOCO + "mujoco_sensor_stage.cpp", "hakoniwa::robot_runtime::"),
    (MUJOCO + "mujoco_actuator_plant.cpp", "hakoniwa::robot_runtime::adapters::mujoco::"),
)
VISITORS = {
    "state", "state_loaded", "feedback", "visit", "port_state", "adapter_state",
    "vector_state", "sensor_parts", "reading_state", "camera_state", "scan_state",
    "restore_readings", "fingerprint", "hako_robot_runtime_state", "image_size",
}
RECORDS = {
    "ActuatorRuntime", "DirectController", "DirectController::Binding", "SnapshotPublisher",
    "HakoRobotRuntime", "HakoRobotRuntimeIo", "HakoRobotRuntimeTypedIo",
    "MujocoActuatorPlant", "MujocoActuatorPlant::Impl", "Impl::Binding",
    "Impl::BodyBinding", "Impl::GeomFrictionBinding", "Impl::MirrorBinding",
    "Impl::LocalContactBody", "MujocoSensorStage",
    "MujocoSensorStage::Sensor", "ActuatorCommand", "RobotState", "ActuatorState",
    "BodyState", "Vector3State", "QuaternionState", "SensorReading", "LidarScanReading",
    "LidarPointReading", "RangeReading", "GpsFixReading", "CameraInfoReading",
    "DepthImageReading", "RgbImagesReading", "RgbCameraImageReading",
}


def declarations(compiler, flags, source, pattern):
    command = [compiler, *flags, "-Xclang", "-ast-dump=json",
               "-Xclang", "-ast-dump-filter=" + pattern, "-fsyntax-only", source]
    output = subprocess.check_output(command, cwd=ROOT, text=True)
    decoder = json.JSONDecoder()
    cursor = 0
    while cursor < len(output):
        node, cursor = decoder.raw_decode(output, cursor)
        yield node
        while cursor < len(output) and output[cursor].isspace():
            cursor += 1


def walk(node, records, fields, references, reads, parent="", visiting=None):
    kind = node.get("kind")
    name = node.get("name", "")
    children = node.get("inner", ())
    if kind == "CXXRecordDecl" and node.get("completeDefinition"):
        if not parent and name in ("Sensor", "Impl"):
            parent = "MujocoSensorStage" if name == "Sensor" else "MujocoActuatorPlant"
        parent = (parent + "::" + name) if parent else name
        if parent.startswith("MujocoActuatorPlant::Impl::"):
            parent = parent.removeprefix("MujocoActuatorPlant::")
        if parent in RECORDS:
            records.add(parent)
            for child in children:
                if child.get("kind") == "FieldDecl":
                    fields[child["id"]] = parent + "." + child["name"]
    if kind in ("FunctionDecl", "CXXMethodDecl", "FunctionTemplateDecl"):
        if name == "settings":
            visiting = "settings"
        elif name in VISITORS:
            # The plant also has a state() that samples the current physics.
            if name != "state" or "HakoRobotRuntimeStateIo" in node.get("type", {}).get("qualType", ""):
                visiting = "state"
    if kind == "MemberExpr" and children:
        base = children[0].get("type", {})
        owner = base.get("desugaredQualType", base.get("qualType", "")).strip(" *&")
        owner = owner.removeprefix("const ").rsplit("::", 1)[-1]
        # Definition fields are read when the embedded parts are made.
        definition = owner in DEFINITIONS and node.get("type", {}).get("qualType") != "<bound member function type>"
        if definition:
            reads.add(owner + "." + name)
        if visiting:
            references[visiting].add(node.get("referencedMemberDecl"))
            # The C handles are global declarations, outside the namespace filter.
            if owner in ("HakoRobotRuntime", "HakoRobotRuntimeIo", "HakoRobotRuntimeTypedIo"):
                references[visiting].add(owner + "." + name)
            if definition:
                references[visiting].add(owner + "." + name)
    for child in children:
        walk(child, records, fields, references, reads, parent, visiting)


def exclusions():
    result = {}
    for line in (ROOT / "docs/state-not-saved.txt").read_text().splitlines():
        line = line.partition("#")[0].strip()
        if not line:
            continue
        field, reason = line.split(maxsplit=1)
        if reason not in ("link", "set up", "derived", "outside") and not reason.startswith("constant "):
            raise ValueError("invalid exclusion: " + line)
        if field in result:
            raise ValueError("duplicate exclusion: " + line)
        result[field] = reason
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("compiler")
    parser.add_argument("--compiler-id")
    parser.add_argument("--flags", default="")
    args = parser.parse_args()
    compiler_id = args.compiler_id or subprocess.check_output([args.compiler, "--version"], text=True)
    if "clang" not in compiler_id.lower():
        print("state_fields requires clang++ for the JSON AST, skipping")
        return 77

    records, fields, reads = set(), set(), set()
    used = {"state": set(), "settings": set()}
    for source, pattern in SOURCES:
        ids = {}
        references = {"state": set(), "settings": set()}
        for node in declarations(args.compiler, shlex.split(args.flags), source, pattern):
            walk(node, records, ids, references, reads)
        fields.update(ids.values())
        for mode, refs in references.items():
            used[mode].update(ids.get(ref, ref) for ref in refs)
    omitted = exclusions()
    setup = {field for field, reason in omitted.items() if reason == "set up"}
    constants = {field for field, reason in omitted.items() if reason.startswith("constant ")}
    problems = [
        *(f"missing class {name}" for name in sorted(RECORDS - records)),
        *(f"missing state for {name}" for name in sorted(fields - used["state"] - omitted.keys())),
        *(f"missing settings for {name}" for name in sorted((setup | reads) - used["settings"] - constants)),
        *(f"no such field {name}" for name in sorted(omitted.keys() - fields - reads)),
    ]
    for problem in problems:
        print(problem, file=sys.stderr)
    if problems:
        return 1
    print(f"Checked {len(fields)} fields in {len(records)} classes and {len(reads)} definition fields")
    return 0


if __name__ == "__main__":
    sys.exit(main())
