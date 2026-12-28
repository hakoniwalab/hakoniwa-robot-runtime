"""tools/hako.py: where it takes its inputs from, and its answer when one is missing."""

import importlib.util
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("hako", ROOT / "tools/hako.py")
hako = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(hako)


class HakoTest(unittest.TestCase):
    def setUp(self):
        self.dir = Path(self.enterContext(tempfile.TemporaryDirectory())).resolve()
        self.sdk = f"mujoco/mujoco-{hako.MUJOCO_VERSION}"

    def test_sources(self):
        name = "HAKONIWA_SENSOR_ADAPTER_ROOT"
        with mock.patch.dict(os.environ, {name: str(self.dir)}, clear=True):
            self.assertEqual(hako.source_root(name), self.dir)
        with mock.patch.dict(os.environ, {}, clear=True):
            self.assertEqual(hako.source_root(name), ROOT.parent / "hakoniwa-sensor-adapter")

    def test_mujoco(self):
        work = self.dir / "work"
        recipe = {"HAKONIWA_FOUNDATION_INSTALL": str(work / "foundation/install")}
        for env, expected in (
            ({}, None),
            (recipe, work / "foundation" / self.sdk),
            ({"HAKONIWA_WORK_DIR": str(work)}, work / "foundation" / self.sdk),
            ({**recipe, "MUJOCO_ROOT": str(self.dir)}, self.dir),
        ):
            with self.subTest(env=env), mock.patch.dict(os.environ, env, clear=True):
                self.assertEqual(hako.mujoco_root(), expected)

    def test_a_missing_input_stops_before_cmake(self):
        env = {name: str(self.dir) for name in (*hako.SOURCES, "MUJOCO_ROOT")}
        with mock.patch.dict(os.environ, env), mock.patch.object(hako, "run") as run:
            for operation in ("doctor", "configure", "build"):
                self.assertEqual(hako.main([operation, "--build-dir", str(self.dir)]), 1)
            self.assertEqual(hako.main(["install"]), 1)
            run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
