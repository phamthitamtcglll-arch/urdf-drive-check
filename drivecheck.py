"""Check URDF wheels against Gazebo DiffDrive or ros2_control parameters."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def number(value):
    x = float(value or "nan")
    if not math.isfinite(x) or abs(x) > 1e9:
        raise ValueError(f"expected finite SI value within +/-1e9, got {value!r}")
    return x


def positive(value):
    x = number(value)
    if x <= 0:
        raise ValueError(f"expected positive dimension, got {x}")
    return x


def vector(node, name, default="0 0 0"):
    raw = node.get(name, default) if node is not None else default
    values = tuple(map(number, raw.split()))
    if len(values) != 3:
        raise ValueError(f"expected three values in {name}")
    return values


def rotate(v, rpy):
    """Fixed axes X, Y, Z. Return v expressed in the parent frame."""
    x, y, z = v
    r, p, a = rpy
    c, s = math.cos, math.sin
    y, z = c(r)*y - s(r)*z, s(r)*y + c(r)*z
    x, z = c(p)*x + s(p)*z, -s(p)*x + c(p)*z
    return c(a)*x - s(a)*y, s(a)*x + c(a)*y, z


def index(root, tag):
    out = {}
    for item in root.findall(tag):
        name = item.get("name")
        if not name or name in out:
            raise ValueError(f"missing or duplicate {tag} name {name!r}")
        out[name] = item
    return out


SIDES = ("left", "right")


def controller_config(path, controller, root, fail):
    """Read one explicit controller block, with no parameter merging."""
    import yaml

    class UniqueLoader(yaml.SafeLoader):
        def construct_mapping(self, node, deep=False):
            result = super().construct_mapping(node, deep)
            if len(result) != len(node.value):
                raise ValueError("duplicate YAML keys")
            return result

        def compose_node(self, parent, index):
            if self.check_event(yaml.AliasEvent):
                raise ValueError("YAML aliases are unsupported")
            return super().compose_node(parent, index)

    try:
        doc = yaml.load(path.read_text(encoding="utf-8-sig"), Loader=UniqueLoader)
    except (yaml.YAMLError, RecursionError) as exc:
        raise ValueError(f"invalid controller YAML: {exc}") from exc
    block = doc.get(controller) if isinstance(doc, dict) else None
    cfg = block.get("ros__parameters") if isinstance(block, dict) else None
    if not isinstance(cfg, dict):
        raise ValueError(f"expected {controller} with ros__parameters")

    def dimension(key, default=None):
        value = cfg.get(key, default)
        if type(value) not in (int, float):
            raise ValueError(f"{key} requires a number")
        return positive(value)

    def flag(key, default):
        value = cfg.get(key, default)
        if type(value) is not bool:
            raise ValueError(f"{key} requires a boolean")
        return value

    names = {s: cfg.get(s + "_wheel_names") for s in SIDES}
    validate_names(names)
    radius = dimension("wheel_radius")
    radii = {s: radius * dimension(s + "_wheel_radius_multiplier", 1) for s in SIDES}
    track = dimension("wheel_separation") * dimension("wheel_separation_multiplier", 1)
    state = "position" if flag("position_feedback", True) else "velocity"
    feedback = not flag("open_loop", False)
    for name in names["left"] + names["right"]:
        nodes = [j for j in root.findall("ros2_control/joint") if j.get("name") == name]
        if len(nodes) != 1:
            fail("CONTROL", f"{name}: expected one ros2_control joint declaration")
            continue
        joint = nodes[0]
        if joint.find("command_interface[@name='velocity']") is None:
            fail("COMMAND", f"{name}: missing velocity command interface")
        if feedback and joint.find(f"state_interface[@name='{state}']") is None:
            fail("FEEDBACK", f"{name}: missing {state} state interface")
    return names, radii, track


def validate_names(names):
    for side, values in names.items():
        if not isinstance(values, list) or not values or not all(
                isinstance(v, str) and v.strip() for v in values):
            raise ValueError(f"expected a nonempty list of {side} joints")
    all_names = names["left"] + names["right"]
    if len(set(all_names)) != len(all_names) or len(names["left"]) != len(names["right"]):
        raise ValueError("expected equal wheel counts and distinct joint names")


def gazebo_config(root, fail):
    drives = [p for p in root.findall("./gazebo/plugin")
              if p.get("name") == "gz::sim::systems::DiffDrive"]
    if len(drives) != 1:
        raise ValueError("expected one robot-level gz::sim::systems::DiffDrive")
    drive = drives[0]
    if not drive.get("filename"):
        fail("PLUGIN", "missing DiffDrive filename")
    names = {s: [(n.text or "").strip() for n in drive.findall(s + "_joint")] for s in SIDES}
    validate_names(names)

    def field(tag):
        nodes = drive.findall(tag)
        if len(nodes) != 1:
            raise ValueError(f"specify exactly one explicit {tag}")
        return positive(nodes[0].text)

    return names, dict.fromkeys(SIDES, field("wheel_radius")), field("wheel_separation")


def inspect(root, tol, controller=None, controller_name="diff_drive_controller", twist=None):
    issues, measured = [], {}

    def fail(code, message):
        issues.append(dict(code=code, message=message))

    def compare(code, name, actual, expected):
        if abs(actual - expected) > tol:
            fail(code, f"{name}: {actual:.8g} m, expected {expected:.8g} m")

    if root.tag != "robot" or not root.get("name"):
        raise ValueError("expected named URDF robot")
    links, joints = index(root, "link"), index(root, "joint")
    if controller is None:
        names, radii, separation = gazebo_config(root, fail)
    else:
        names, radii, separation = controller_config(controller, controller_name, root, fail)
    parents, children = [], []

    def measure(name, radius):
        joint = joints.get(name)
        if joint is None:
            raise ValueError(f"unknown joint {name}")
        if joint.get("type") != "continuous":
            fail("TYPE", f"{name}: expected continuous joint")
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None or parent.get("link") not in links or child.get("link") not in links:
            raise ValueError(f"{name}: missing parent or child link")
        parents.append(parent.get("link"))
        children.append(child.get("link"))
        wheel = links[children[-1]]
        mass = wheel.find("inertial/mass")
        if mass is None or number(mass.get("value")) <= 0 or wheel.find("inertial/inertia") is None:
            fail("INERTIAL", f"{name}: supply positive mass and inertia")
        collisions = wheel.findall("collision")
        if len(collisions) != 1 or len(collisions[0].findall("geometry/cylinder")) != 1:
            raise ValueError(f"{name}: expected one cylindrical collision")
        cylinder = collisions[0].find("geometry/cylinder")
        positive(cylinder.get("length"))
        r = positive(cylinder.get("radius"))
        compare("RADIUS", name, r, radius)
        origin = joint.find("origin")
        angles = vector(origin, "rpy")
        axis = rotate(vector(joint.find("axis"), "xyz", "1 0 0"), angles)
        if math.dist(axis, (0, 1, 0)) > 1e-4:
            fail("AXIS", f"{name}: expected unit +Y in parent, got {axis}")
        shape = collisions[0].find("origin")
        direction = rotate(rotate((0, 0, 1), vector(shape, "rpy")), angles)
        if math.hypot(direction[0], direction[2]) > 1e-4:
            fail("CYLINDER", f"{name}: align collision cylinder Z with parent Y")
        offset = rotate(vector(shape, "xyz"), angles)
        if math.hypot(offset[0], offset[2]) > tol:
            fail("ECCENTRIC", f"{name}: collision center off axle")
        center = tuple(a+b for a, b in zip(vector(origin, "xyz"), offset))
        return dict(joint=name, center_m=center, radius_m=r)

    wheels = {s: sorted((measure(n, radii[s]) for n in names[s]),
                        key=lambda w: -w["center_m"][0]) for s in SIDES}
    if len(set(parents)) != 1 or len(set(children)) != len(children) or set(parents) & set(children):
        raise ValueError("require distinct wheels directly attached to a common parent")
    axles = []
    for i, (a, b) in enumerate(zip(wheels["left"], wheels["right"]), 1):
        left, right = a["center_m"], b["center_m"]
        signed_y = left[1] - right[1]
        track = abs(signed_y)
        label = f"axle {i} ({a['joint']}, {b['joint']})"
        if signed_y <= 0:
            fail("SIDE", f"{label}: left wheel must have greater Y than right")
        compare("TRACK", label, track, separation)
        compare("STAGGER", label + " X difference", left[0]-right[0], 0)
        compare("HEIGHT", label + " Z difference", left[2]-right[2], 0)
        if i > 1:
            for side, wheel in zip(SIDES, (a, b)):
                first = wheels[side][0]["center_m"]
                y, z = wheel["center_m"][1:]
                compare("ROW", wheel["joint"] + " Y", y, first[1])
                compare("HEIGHT", wheel["joint"] + " Z", z, first[2])
                if abs(wheel["center_m"][0] - wheels[side][i-2]["center_m"][0]) <= tol:
                    fail("OVERLAP", f"{label}: indistinguishable {side} axle X positions")
        axles.append(dict(left=a, right=b, track_m=track, signed_y_m=signed_y))
    if twist is not None:
        v, w = map(number, twist)
        for side, sign in zip(SIDES, (-1, 1)):
            if radii[side] <= 0:
                raise ValueError("invalid effective radius")
            speed = (v + sign*w*separation/2) / radii[side]
            if not math.isfinite(speed):
                raise ValueError("invalid wheel speed")
            for wheel in wheels[side]:
                name = wheel["joint"]
                limits = joints[name].findall("limit")
                if len(limits) != 1 or limits[0].get("velocity") is None:
                    raise ValueError(f"{name}: --twist requires a URDF velocity limit")
                cap = positive(limits[0].get("velocity"))
                wheel.update(required_rad_s=speed, limit_rad_s=cap)
                if abs(speed) > cap and not math.isclose(abs(speed), cap, rel_tol=1e-12):
                    fail("SPEED", f"{name}: required {speed:.6g} rad/s, limit +/-{cap:.6g} rad/s")
    measured["axles"] = axles
    if len(axles) == 1:
        measured.update(axles[0])
    return measured, issues


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("--xacro", action="store_true", help="expand trusted Xacro input")
    parser.add_argument("--arg", action="append", default=[], metavar="KEY:=VALUE")
    parser.add_argument("--tol", default="0.001", help="absolute tolerance in metres")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--twist", nargs=2, metavar=("V", "W"),
                        help="compare nominal wheel speeds with URDF limits (m/s, rad/s)")
    parser.add_argument("--controller", type=Path, help="ros2_control parameter YAML instead of Gazebo plugin")
    parser.add_argument("--controller-name", help="top-level YAML key (default diff_drive_controller)")
    args = parser.parse_args(argv)
    measured = {}
    try:
        tol = number(args.tol)
        if tol < 0:
            raise ValueError("negative tolerance")
        if args.xacro:
            import xacro
            mappings = dict(pair.split(":=", 1) for pair in args.arg)
            try:
                root = ET.fromstring(xacro.process_file(str(args.model), mappings=mappings).toxml())
            except Exception as exc:
                raise ValueError(f"Xacro: {exc}") from exc
        else:
            if args.arg or args.model.suffix == ".xacro":
                raise ValueError("use --xacro only with trusted files")
            raw = args.model.read_text(encoding="utf-8-sig")
            if "<!DOCTYPE" in raw or "xacro:" in raw:
                raise ValueError("expected expanded XML without DTD")
            root = ET.fromstring(raw)
        if args.controller_name is not None and not args.controller:
            raise ValueError("--controller-name requires --controller")
        measured, issues = inspect(root, tol, args.controller, args.controller_name or "diff_drive_controller",
                                   args.twist)
        status = int(bool(issues))
    except (OSError, ValueError, OverflowError, ET.ParseError, ImportError) as exc:
        issues = [dict(code="INPUT", message=str(exc))]
        status = 2
    if args.json:
        print(json.dumps(dict(exit_code=status, measured=measured, issues=issues), allow_nan=False))
    else:
        for issue in issues:
            print(issue["code"], ascii(issue["message"]))
        if measured:
            tracks = ", ".join(f"{a['track_m']:.6g}" for a in measured["axles"])
            print(f"track={tracks} m, issues={len(issues)}")
    return status


if __name__ == "__main__":
    raise SystemExit(main())
