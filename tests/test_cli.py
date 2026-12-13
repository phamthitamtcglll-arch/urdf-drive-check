import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

MODEL = Path("examples/pair.urdf").read_text()


class Cli(unittest.TestCase):
    def check(self, model, status, *flags):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "wheel pair.urdf"
            path.write_text(model, encoding="utf-8")
            p = subprocess.run([sys.executable, "-m", "drivecheck", "--json", str(path), *flags],
                               capture_output=True, text=True)
            self.assertEqual(p.returncode, status, p.stderr + p.stdout)
            return json.loads(p.stdout)

    def test_pair(self):
        self.assertEqual(self.check(MODEL, 0)["measured"]["track_m"], 0.4)

    def test_geometry(self):
        for before, after, code in [
            ('radius="0.08"', 'radius="0.06"', "RADIUS"),
            ('xyz="0 1 0"', 'xyz="0 -1 0"', "AXIS"),
            ("1.570796327", "0", "CYLINDER"),
            ("0 0.2 0", "0 -0.3 0", "SIDE"),
            ("0 0.2 0", "0 0.2 0.1", "HEIGHT"),
            ("0 0.2 0", "0.2 0.2 0", "STAGGER"),
            ("<origin rpy", '<origin xyz="0.1 0 0" rpy', "ECCENTRIC"),
            ('mass value="1"', 'mass value="0"', "INERTIAL"),
            (">0.4<", ">0.42<", "TRACK")
        ]:
            with self.subTest(code=code):
                result = self.check(MODEL.replace(before, after, 1), 1)
                self.assertIn(code, [i["code"] for i in result["issues"]])

    def test_rotated_joint(self):
        model = MODEL.replace('xyz="0 0.2 0"', 'xyz="0 0.2 0" rpy="-1.570796327 0 0"')
        model = model.replace('axis xyz="0 1 0"', 'axis xyz="0 0 1"', 1).replace("1.570796327", "0", 1)
        self.check(model, 0)

    def test_axial_offset(self):
        model = MODEL.replace("<origin rpy", '<origin xyz="0 0.01 0" rpy', 1)
        self.check(model.replace(">0.4<", ">0.41<"), 0)

    def test_invalid(self):
        for model in ["<robot", MODEL.replace("0.08", "nan"), MODEL.replace('name="left_spin"', 'name="bad"'),
                      MODEL.replace("cylinder", "mesh"), MODEL.replace("0.4", "inf"),
                      MODEL.replace('name="left"', 'name="right"')]:
            with self.subTest(start=model[:15]):
                self.check(model, 2)

    def test_tolerance(self):
        self.check(MODEL.replace(">0.4<", ">0.402<"), 0, "--tol", "0.003")
        self.check(MODEL, 2, "--tol", "nan")

    def test_xacro(self):
        model = Path("examples/pair.urdf.xacro").read_text()
        self.check(model, 2)
        self.check(model, 0, "--xacro")
        self.check(model, 1, "--xacro", "--arg", "track:=0.5")
