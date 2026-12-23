"""Move every joint of the robot in PyBullet.
"""
#full robot loads in PyBullet; 21 movable joints, sensor gears hidden.

import json
import math
import struct
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pybullet as p

HERE = Path(__file__).resolve().parent
URDF = HERE / "maitreyi.urdf"      # used if present, else the first .urdf found
CONFIG = HERE / "joints.json"      # joint limits, edit this after the first run
CELL = 0.001                       # mesh detail in metres; delete _light after changing it
SKIP_WORDS = ["gear", "revolute"]            # joints with these words in the name are hidden

joints = {}  # name -> {"id": int, "lower": float, "upper": float}


def find_urdf():
    if URDF.exists():
        return URDF
    found = [f for f in HERE.rglob("*.urdf") if f.name != "_fixed.urdf"]
    if not found:
        raise SystemExit("No .urdf file found next to this script.")
    return found[0]


def lighten(source, cell):
    """Save a lower-detail copy of a binary STL by merging points closer than about `cell`."""
    target = HERE / "_light" / source.name
    if target.exists():
        return target
    data = source.read_bytes()
    count = struct.unpack("<I", data[80:84])[0] if len(data) >= 84 else 0
    if len(data) != 84 + 50 * count:
        return source                      # not a binary STL, use it as it is
    seen, out = set(), []
    for tri in struct.iter_unpack("<12fH", data[84:]):
        keys = [tuple(round(v / cell) for v in tri[i:i + 3]) for i in (3, 6, 9)]
        shape = frozenset(keys)
        if len(shape) < 3 or shape in seen:
            continue                       # triangle collapsed or repeated
        seen.add(shape)
        points = [k * cell for key in keys for k in key]
        out.append(struct.pack("<12fH", *tri[:3], *points, 0))
    target.parent.mkdir(exist_ok=True)
    target.write_bytes(bytes(80) + struct.pack("<I", len(out)) + b"".join(out))
    return target


def fix_mesh_paths(urdf):
    """Point the URDF at lighter meshes and leave out the screws.

    The full model is too detailed for the PyBullet window to draw every part.
    """
    files = {f.name: f for f in HERE.rglob("*.stl") if f.parent.name != "_light"}
    tree = ET.parse(urdf)
    for link in tree.getroot().findall("link"):
        for tag in ("visual", "collision"):
            for part in link.findall(tag):
                mesh = part.find("geometry/mesh")
                if mesh is None:
                    continue
                name = mesh.get("filename").replace("\\", "/").split("/")[-1]
                if "screw" in name.lower():
                    link.remove(part)
                elif name not in files:
                    print("Missing mesh:", name)
                else:
                    mesh.set("filename", lighten(files[name], CELL).as_posix())
    fixed = urdf.parent / "_fixed.urdf"
    tree.write(fixed, encoding="utf-8")
    return fixed


def read_joints(robot):
    saved = json.loads(CONFIG.read_text()) if CONFIG.exists() else {}
    for i in range(p.getNumJoints(robot)):
        info = p.getJointInfo(robot, i)
        name, kind = info[1].decode(), info[2]
        if kind not in (p.JOINT_REVOLUTE, p.JOINT_PRISMATIC):
            continue
        if any(word in name.lower() for word in SKIP_WORDS):
            print("Hidden:", name)
            continue
        lower, upper = info[8], info[9]
        if lower >= upper:                 # no limit in the URDF
            lower, upper = -1.57, 1.57     # temporary guess, NOT a safe servo limit
        lower, upper = saved.get(name, [lower, upper])
        joints[name] = {"id": i, "lower": lower, "upper": upper}
    if not CONFIG.exists():
        CONFIG.write_text(json.dumps(
            {n: [j["lower"], j["upper"]] for n, j in joints.items()}, indent=2))


def send_to_esp32(name, angle):
    """Fake ESP32: only prints. Replace with serial code later."""
    print(f"ESP32 <- {name}: {math.degrees(angle):.1f} deg")


def set_joint(robot, name, angle, log=True):
    """Turn one joint to an angle in radians, kept within its limits."""
    joint = joints[name]
    angle = max(joint["lower"], min(joint["upper"], angle))
    p.resetJointState(robot, joint["id"], angle)
    if log:
        send_to_esp32(name, angle)


def test_all(robot):
    """Wiggle each joint in turn so you can see which is which."""
    for name, joint in joints.items():
        print("Testing:", name)
        start = p.getJointState(robot, joint["id"])[0]
        for step in range(61):
            offset = 0.5 * math.sin(math.pi * step / 30)
            set_joint(robot, name, start + offset, log=False)
            time.sleep(1 / 60)
        set_joint(robot, name, start, log=False)


def main():
    p.connect(p.GUI)
    robot = p.loadURDF(str(fix_mesh_paths(find_urdf())), useFixedBase=True)
    read_joints(robot)
    print(f"{len(joints)} movable joints:", *joints, sep="\n  ")

    test_button = p.addUserDebugParameter("Test all joints", 1, 0, 0)
    sliders = {n: p.addUserDebugParameter(n, j["lower"], j["upper"], 0)
               for n, j in joints.items()}
    last = {n: p.readUserDebugParameter(s) for n, s in sliders.items()}
    clicks = p.readUserDebugParameter(test_button)

    while p.isConnected():
        try:
            if p.readUserDebugParameter(test_button) > clicks:
                test_all(robot)
                clicks = p.readUserDebugParameter(test_button)
            for name, slider in sliders.items():
                value = p.readUserDebugParameter(slider)
                if value != last[name]:
                    set_joint(robot, name, value)
                    last[name] = value
            time.sleep(1 / 60)
        except p.error:
            break   # window was closed


if __name__ == "__main__":
    main()
