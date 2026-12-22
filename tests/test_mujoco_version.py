"""Every MuJoCo pin of this repository names the version in MUJOCO_VERSION.txt."""

from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
VERSION = (ROOT / "MUJOCO_VERSION.txt").read_text(encoding="utf-8").strip()
FILES = ("ros2/docker/Dockerfile*",)
PINS = (r"\bmujoco(?:-core)?==([\w.]+)",
        r"name: mujoco(?:-core)?,?\s+version: \"?([\w.]+)",
        r"name: MuJoCo,?\s+(?:required: true,?\s+)?version: \"?([\w.]+)")


class MujocoVersionTest(unittest.TestCase):
    def test_pins(self):
        for pattern in FILES:
            paths = sorted(ROOT.glob(pattern))
            self.assertTrue(paths, pattern)
            for path in paths:
                text = path.read_text(encoding="utf-8")
                for pin in PINS:
                    for match in re.finditer(pin, text):
                        with self.subTest(file=path.name, text=match[0]):
                            self.assertEqual(match[1], VERSION)


if __name__ == "__main__":
    unittest.main()
