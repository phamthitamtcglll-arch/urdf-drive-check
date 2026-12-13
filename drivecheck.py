"""Static checks for a two-wheel Gazebo Sim DiffDrive in URDF."""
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


def inspect(root, tol):
    issues, measured = [], {}

    def fail(code, message):
        issues.append(dict(code=code, message=message))

    def compare(code, name, actual, expected):
        if abs(actual - expected) > tol:
            fail(code, f"{name}: {actual:.8g} m, expected {expected:.8g} m")

    if root.tag != "robot" or not root.get("name"):
        raise ValueError("expected named URDF robot")
    links, joints = index(root, "link"), index(root, "joint")
    drives = [p for p in root.findall("./gazebo/plugin")
              if p.get("name") == "gz::sim::systems::DiffDrive"]
    if len(drives) != 1:
        raise ValueError("expected one robot-level gz::sim::systems::DiffDrive")
    drive = drives[0]
    if not drive.get("filename"):
        fail("PLUGIN", "missing DiffDrive filename")

    def field(tag):
        nodes = drive.findall(tag)
        if len(nodes) != 1 or not (nodes[0].text or "").strip():
            raise ValueError(f"specify exactly one explicit {tag}")
        return nodes[0].text.strip()

    radius = positive(field("wheel_radius"))
    separation = positive(field("wheel_separation"))
    parents, centers, children = [], [], []
    for side in ("left", "right"):
        name = field(side + "_joint")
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
        centers.append(center)
        measured[side] = dict(joint=name, center_m=center, radius_m=r)

    if parents[0] != parents[1] or children[0] == children[1] or set(parents) & set(children):
        raise ValueError("require two distinct wheels directly attached to a common parent")
    left, right = centers
    track = left[1] - right[1]
    measured["track_m"] = track
    if track <= 0:
        fail("SIDE", "left wheel must have greater Y than right")
    compare("TRACK", "left Y minus right Y", track, separation)
    compare("STAGGER", "left X minus right X", left[0]-right[0], 0)
    compare("HEIGHT", "left Z minus right Z", left[2]-right[2], 0)
    return measured, issues


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("--xacro", action="store_true", help="expand trusted Xacro input")
    parser.add_argument("--arg", action="append", default=[], metavar="KEY:=VALUE")
    parser.add_argument("--tol", default="0.001", help="absolute tolerance in metres")
    parser.add_argument("--json", action="store_true")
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
        measured, issues = inspect(root, tol)
        status = int(bool(issues))
    except (OSError, ValueError, ET.ParseError, ImportError) as exc:
        issues = [dict(code="INPUT", message=str(exc))]
        status = 2
    if args.json:
        print(json.dumps(dict(exit_code=status, measured=measured, issues=issues), allow_nan=False))
    else:
        for issue in issues:
            print(issue["code"], ascii(issue["message"]))
        if measured:
            print(f"track={measured['track_m']:.6g} m, issues={len(issues)}")
    return status


if __name__ == "__main__":
    raise SystemExit(main())
