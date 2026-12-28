#!/usr/bin/env python3
"""Builds, tests and installs the embedded Runtime: what a Recipe of the Hakoniwa
Business Pack calls. It only runs the CMake project of this repository.

    python tools/hako.py doctor|configure|build|test|install [--build-dir DIR] [--install-dir DIR]

    sources  HAKONIWA_SENSOR_ADAPTER_ROOT and HAKONIWA_MUJOCO_ROBOTS_ROOT,
             or the checkouts next to this one
    MuJoCo   MUJOCO_ROOT, or the shared copy of the Business Pack workspace
             (the version is in MUJOCO_VERSION.txt)
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MUJOCO_VERSION = (ROOT / "MUJOCO_VERSION.txt").read_text(encoding="utf-8").strip()
# Environment variable (and CMake variable) of each source, and a file it must have.
SOURCES = {
    "HAKONIWA_SENSOR_ADAPTER_ROOT": ("hakoniwa-sensor-adapter", "include/hakoniwa/sensor_adapter/touch_sensor_adapter.hpp"),
    "HAKONIWA_MUJOCO_ROBOTS_ROOT": ("hakoniwa-mujoco-robots", "thirdparty/nolman/single_include/nlohmann/json.hpp"),
}


class HakoError(RuntimeError):
    pass


def source_root(variable: str) -> Path:
    return Path(os.environ.get(variable) or ROOT.parent / SOURCES[variable][0]).expanduser().resolve()


def mujoco_root() -> Path | None:
    if os.environ.get("MUJOCO_ROOT"):
        return Path(os.environ["MUJOCO_ROOT"]).expanduser().resolve()
    # <work>/foundation/mujoco stands next to <work>/foundation/install.
    if os.environ.get("HAKONIWA_FOUNDATION_INSTALL"):
        foundation = Path(os.environ["HAKONIWA_FOUNDATION_INSTALL"]).parent
    elif os.environ.get("HAKONIWA_WORK_DIR"):
        foundation = Path(os.environ["HAKONIWA_WORK_DIR"]) / "foundation"
    else:
        return None
    return (foundation / "mujoco" / f"mujoco-{MUJOCO_VERSION}").expanduser().resolve()


def missing_inputs() -> list[str]:
    """What the build needs and does not find; prints each check."""
    checks = {"cmake": shutil.which("cmake") is not None}
    for variable, (name, needed) in SOURCES.items():
        path = source_root(variable) / needed
        checks[f"{name}: {path} (set {variable})"] = path.is_file()
    mujoco = mujoco_root()
    checks[f"MuJoCo {MUJOCO_VERSION}: {mujoco or 'no location'} (set MUJOCO_ROOT, or run in a Business Pack workspace)"] = (
        mujoco is not None and (mujoco / "include/mujoco/mujoco.h").is_file())
    for name, found in checks.items():
        print(f"[{'OK' if found else 'NG'}] {name}", flush=True)
    return [name for name, found in checks.items() if not found]


def run(*command: object) -> None:
    text = [str(part) for part in command]
    print(">", subprocess.list2cmdline(text), flush=True)
    subprocess.run(text, cwd=ROOT, check=True)


def configure(build_dir: Path) -> None:
    missing = missing_inputs()
    if missing:
        raise HakoError("missing: " + "; ".join(missing))
    run("cmake", "-S", ROOT, "-B", build_dir, "-DCMAKE_BUILD_TYPE=Release", "-DBUILD_TESTING=ON",
        f"-DMUJOCO_ROOT={mujoco_root()}", *(f"-D{variable}={source_root(variable)}" for variable in SOURCES))


def build(build_dir: Path) -> None:
    configure(build_dir)
    run("cmake", "--build", build_dir, "--config", "Release", "--parallel", os.cpu_count() or 2)


def test(build_dir: Path) -> None:
    run("ctest", "--test-dir", build_dir, "-C", "Release", "--output-on-failure", "--no-tests=error")


def revision(path: Path) -> str | None:
    result = subprocess.run(["git", "-C", str(path), "describe", "--always", "--dirty", "--abbrev=40", "--exclude=*"],
                            capture_output=True, text=True, check=False)
    return result.stdout.strip() or None


def install(build_dir: Path, install_dir: Path) -> None:
    run("cmake", "--install", build_dir, "--config", "Release", "--prefix", install_dir)
    record = {"mujoco": MUJOCO_VERSION, "hakoniwa-robot-runtime": revision(ROOT)}
    record.update({name: revision(source_root(variable)) for variable, (name, _) in SOURCES.items()})
    path = install_dir / "share/hakoniwa-robot-runtime/installed.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    print(f"Installed: {path}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("operation", choices=("doctor", "configure", "build", "test", "install"))
    parser.add_argument("--build-dir", type=Path, default=ROOT / "build/hako")
    parser.add_argument("--install-dir", type=Path, help="install prefix (needed by install)")
    args = parser.parse_args(argv)
    build_dir = args.build_dir.expanduser().resolve()
    try:
        if args.operation == "doctor":
            return 1 if missing_inputs() else 0
        if args.operation == "install":
            if args.install_dir is None:
                raise HakoError("install needs --install-dir")
            install(build_dir, args.install_dir.expanduser().resolve())
        else:
            {"configure": configure, "build": build, "test": test}[args.operation](build_dir)
        return 0
    except (HakoError, OSError, subprocess.CalledProcessError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
