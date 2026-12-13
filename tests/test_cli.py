import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

MODEL = Path("examples/pair.urdf").read_text()
ROVER = Path("examples/rover.urdf").read_text()
GAZEBO = Path("examples/rover-gz.urdf").read_text()
YAML = Path("examples/drive.yaml").read_text()


class Cli(unittest.TestCase):
    def check(self, model, status, *flags):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "wheel pair.urdf"
            path.write_text(model, encoding="utf-8")
            p = subprocess.run([sys.executable, "-m", "drivecheck", "--json", str(path), *flags],
                               capture_output=True, text=True)
            self.assertEqual(p.returncode, status, p.stderr + p.stdout)
            return json.loads(p.stdout)

    def control(self, status=0, model=ROVER, config=YAML, *args):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "rover control.yaml"
            path.write_text(config, encoding="utf-8")
            return self.check(model, status, "--controller", str(path), *args)

    def test_multi_axle_profiles(self):
        wheels = self.control()["measured"]["axles"]
        self.assertEqual(self.check(GAZEBO, 0)["measured"]["axles"], wheels)
        self.assertEqual([a["track_m"] for a in wheels], [0.4, 0.4])
        self.assertEqual(wheels[0]["right"]["joint"], "front_right_spin")
        self.assertEqual(wheels[1]["left"]["joint"], "rear_left_spin")

    def test_rear_axle(self):
        for before, after, code in [
                ("-0.25 0.2 0", "-0.25 0.3 0", "ROW"),
                ("-0.25 0.2 0", "-0.25 0.2 0.1", "HEIGHT"),
                ("-0.25 0.2 0", "-0.20 0.2 0", "STAGGER"),
                ("-0.25", "0.25", "OVERLAP")]:
            issues = self.check(GAZEBO.replace(before, after), 1)["issues"]
            self.assertIn(code, [i["code"] for i in issues])
        self.check(GAZEBO.replace("<left_joint>rear_left_spin</left_joint>", ""), 2)

    def test_interfaces(self):
        for before, after, code in [('command_interface name="velocity"', 'command_interface name="effort"', "COMMAND"),
                                    ('state_interface name="position"', 'state_interface name="effort"', "FEEDBACK"),
                                    ('<joint name="rear_left_spin">', '<joint name="other">', "CONTROL")]:
            issues = self.control(1, ROVER.replace(before, after, 1))["issues"]
            self.assertEqual([i["code"] for i in issues], [code])
        cfg = YAML.replace("position_feedback: true", "position_feedback: false")
        self.control(1, ROVER, cfg)
        self.control(0, ROVER.replace('"position"', '"velocity"'), cfg)
        self.control(0, ROVER.replace('<state_interface name="position"/>', ''), cfg.replace("open_loop: false", "open_loop: true"))

    def test_calibration(self):
        cfg = YAML.replace("0.4", "0.2") + "\n    wheel_separation_multiplier: 2.0"
        self.control(0, ROVER, cfg)
        issues = self.control(1, ROVER, cfg + "\n    left_wheel_radius_multiplier: 1.1")["issues"]
        self.assertEqual([i["code"] for i in issues], ["RADIUS", "RADIUS"])
        self.assertTrue(all("left" in i["message"] for i in issues))

    def test_controller_key(self):
        cfg = YAML.replace("diff_drive_controller:", "base_drive:")
        self.control(2, ROVER, cfg)
        self.control(0, ROVER, cfg, "--controller-name", "base_drive")
        self.check(MODEL, 2, "--controller-name", "abc")

    def test_bad_config(self):
        for cfg in ["[", "null", YAML.replace("true", "'false'"), YAML.replace("0.08", ".nan"),
                    YAML.replace("0.08", "true"), YAML.replace("0.08", "0"),
                    YAML.replace("front_right_spin", "rear_left_spin"), YAML.replace(", rear_left_spin", ""),
                    YAML + "\n    wheel_radius: 0.08", YAML.replace("0.08", "!!python/object:example {}")]:
            with self.subTest(cfg=cfg):
                self.control(2, ROVER, cfg)

    def test_swapped_sides_preserve_physical_track(self):
        swapped = MODEL.replace("0 0.2 0", "0 TEMP 0").replace("0 -0.2 0", "0 0.2 0").replace("TEMP", "-0.2")
        result = self.check(swapped, 1)
        self.assertEqual([i["code"] for i in result["issues"]], ["SIDE"])
        self.assertEqual(result["measured"]["track_m"], 0.4)
        self.assertEqual(result["measured"]["signed_y_m"], -0.4)

    def test_speed_limits(self):
        result = self.control(0, ROVER, YAML, "--twist", "0.20", "0.4")
        for axle in result["measured"]["axles"]:
            self.assertAlmostEqual(axle["left"]["required_rad_s"], 1.5)
            self.assertAlmostEqual(axle["right"]["required_rad_s"], 3.5)
        self.check(GAZEBO, 0, "--twist", "-0.32", "0")
        result = self.check(GAZEBO, 1, "--twist", "-0.32", "-0.4")
        self.assertEqual([i["code"] for i in result["issues"]], ["SPEED", "SPEED"])
        self.assertTrue(all("right" in i["message"] for i in result["issues"]))
        self.check(MODEL, 2, "--twist", "0.1", "0")
        self.check(GAZEBO, 2, "--twist", "nan", "0")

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
