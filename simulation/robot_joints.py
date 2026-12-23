import json
import math
import re
import time
from pathlib import Path

import pybullet as p

HERE = Path(__file__).resolve().parent
URDF = HERE / "maitreyi.urdf"      # used if present, else the first .urdf found
CONFIG = HERE / "joints.json"      # joint limits, edit this after the first run
SKIP_WORDS = ["gear"]              # joints with these words in the name are hidden

joints = {}  # name -> {"id": int, "lower": float, "upper": float}


def find_urdf():
    if URDF.exists():
        return URDF
    found = [f for f in HERE.rglob("*.urdf") if f.name != "_fixed.urdf"]
    if not found:
        raise SystemExit("No .urdf file found next to this script.")
    return found[0]


def fix_mesh_paths(urdf):
    """Replace package:// mesh paths with the real file locations."""
    files = {f.name: f for f in HERE.rglob("*") if f.is_file()}

    def swap(match):
        name = match.group(1).replace("\\", "/").split("/")[-1]
        if name not in files:
            print("Missing mesh:", name)
            return match.group(0)
        return f'filename="{files[name].as_posix()}"'

    text = urdf.read_text(encoding="utf-8")
    fixed = urdf.parent / "_fixed.urdf"
    fixed.write_text(re.sub(r'filename="([^"]+)"', swap, text), encoding="utf-8")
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
