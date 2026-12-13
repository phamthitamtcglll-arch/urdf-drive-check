"""Test the installed CLI against a fixed upstream Jazzy demo, without ROS."""
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import urllib.request

REVISION = "a4089b736c756065703333389818d1dba20c555e"
BASE = f"https://raw.githubusercontent.com/ros-controls/ros2_control_demos/{REVISION}/"
FILES = {
    "example_2/bringup/config/diffbot_controllers.yaml": "a226e5a108c3b33a97017a2c267292b3194d1f67324ac9a20ca13e2f3a8a87e0",
    "example_2/description/ros2_control/diffbot.ros2_control.xacro": "bac3c83abc269efc0809b15c1ddd6362e942ef78c9c72812fa3e8fe05879b930",
    "example_2/description/urdf/diffbot.urdf.xacro": "52170f48920a56ce48a1618e6876daa476bc87616fb4908854c9c51d5271007a",
    "ros2_control_demo_description/diffbot/urdf/diffbot.materials.xacro": "0d66fc33381e5b2b020e0b8bd40ba27f98a63f394ea2312e2fe99860598a99b2",
    "ros2_control_demo_description/diffbot/urdf/diffbot_description.urdf.xacro": "314ecff3088f082a6afde678d48b01e64567d65203c699fdfc4767718c266864",
}


def run(folder):
    for name, checksum in FILES.items():
        with urllib.request.urlopen(BASE + name, timeout=30) as r:
            data = r.read()
        if hashlib.sha256(data).hexdigest() != checksum:
            raise ValueError(f"checksum mismatch for {name}")
        (folder / Path(name).name).write_bytes(data)

    # Resolve just the three package lookups in a temporary flat directory.
    top = folder / "diffbot.urdf.xacro"
    xml = top.read_text(encoding="utf-8")
    for prefix in ("$(find ros2_control_demo_description)/diffbot/urdf/",
                   "$(find ros2_control_demo_example_2)/ros2_control/"):
        xml = xml.replace(prefix, "")
    top.write_text(xml, encoding="utf-8")
    args = ["drivecheck", top.name, "--xacro", "--controller", "diffbot_controllers.yaml",
            "--controller-name", "diffbot_base_controller", "--json"]
    p = subprocess.run(args, cwd=folder, text=True, stdout=subprocess.PIPE)
    report = json.loads(p.stdout)
    print(REVISION, report)
    if p.returncode != 1 or [i["code"] for i in report["issues"]] != ["SIDE"]:
        raise AssertionError("expected a side convention mismatch only")
    if abs(report["measured"]["track_m"] - 0.10) > 1e-8:
        raise AssertionError("incorrect wheel separation")
    p = subprocess.run(args + ["--twist", "0.03", "0"], cwd=folder,
                       text=True, stdout=subprocess.PIPE)
    report = json.loads(p.stdout)
    print("Requested 0.03 m/s", report["issues"])
    if p.returncode != 1 or [i["code"] for i in report["issues"]] != ["SIDE", "SPEED", "SPEED"]:
        raise AssertionError("expected two speed violations at 2 rad/s")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        run(Path(tmp))
