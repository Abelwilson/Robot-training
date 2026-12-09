"""
Measure the robot in the virtual controller and save its facts
==============================================================

    python -m robot_api.describe

setup runs this by itself. Run it again only if you change the robot.

The robot does not move. Everything is measured with forward kinematics:
    model, joint limits    read from the controller
    wrist offset           the wrist center is the point that stays still when axis 5 turns
    shoulder (axis 2)      the elbow (axis 3) goes round the shoulder when axis 2 turns
    wrist range            distance shoulder - wrist center over the whole range of axis 3
    pose box               the box random_poses() draws positions from, scaled to the robot

The result is written to robot_api/robot.yaml. random_joints() and random_poses()
use it, so the random samples fit the robot.
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from robot_api import CONFIG, Robot, RobotError
from robot_api._rws import RWSError

ROBOT_FILE = Path(__file__).resolve().parent / "robot.yaml"


def _flange(robot: Robot, q: list[float]) -> tuple[np.ndarray, np.ndarray]:
    """Flange position [mm] and flange z axis at joints q."""
    pose = robot.forward(q, tool="tool0")
    qw, qx, qy, qz = pose.quaternion
    return np.array(pose.position), Rotation.from_quat([qx, qy, qz, qw]).apply([0, 0, 1])


def _circle_center(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> np.ndarray:
    """Center of the circle through three points in a plane (2-D)."""
    m = 2 * np.array([b - a, c - a])
    return np.linalg.solve(m, [b @ b - a @ a, c @ c - a @ a])


def _inside(value: float, lo: float, hi: float) -> float:
    return float(np.clip(value, lo + 1, hi - 1))


def measure(robot: Robot) -> dict:
    rws = robot._rws
    model = rws.get_robot_type() or "unknown"
    try:
        limits = rws.get_joint_limits()
        limits_from = "controller"
    except RWSError as e:
        if "6-axis" in str(e):
            raise RobotError(f"{model}: {e}") from None
        limits = CONFIG["robot"]["joint_limits_deg"]
        limits_from = f"config.yaml (could not read the controller: {e})"
    except Exception as e:  # noqa: BLE001 - fall back to config.yaml, but say so loudly
        limits = CONFIG["robot"]["joint_limits_deg"]
        limits_from = f"config.yaml (could not read the controller: {e})"
    lim = np.array(limits)
    # positions are given relative to the robot base only if the controller's base frame is at the origin
    try:
        bf = rws._state(rws._get(f"/rw/motionsystem/mechunits/{rws.mechunit}/baseframe"))[0]
        base_moved = any(abs(float(bf[k])) > 0.01 for k in ("x", "y", "z")) or abs(float(bf["q1"]) - 1) > 1e-4
    except Exception:  # noqa: BLE001 - not important enough to stop for
        base_moved = False
    j5 = _inside(30, *lim[4])

    # wrist offset d: flange - d * z is the same point for two different axis-5 angles
    p1, z1 = _flange(robot, [0, 0, 0, 0, j5, 0])
    p2, z2 = _flange(robot, [0, 0, 0, 0, _inside(-30, *lim[4]), 0])
    d = float((p1 - p2) @ (z1 - z2) / ((z1 - z2) @ (z1 - z2)))

    def wrist(q):
        p, z = _flange(robot, q)
        return p - d * z

    def xz(p):
        return np.array([p[0], p[2]])

    def elbow(j2):
        """Axis 3 (x, z): center of the circle the wrist center draws when only axis 3 turns."""
        return _circle_center(*(xz(wrist([0, j2, _inside(a, *lim[2]), 0, j5, 0])) for a in (-20, 0, 20)))

    # shoulder (axis 2): center of the circle the elbow draws when only axis 2 turns (x-z plane, axis 1 = 0)
    j2s = [_inside(a, *lim[1]) for a in (-20, 0, 20)]
    sx, sz = _circle_center(*(elbow(a) for a in j2s))
    shoulder = np.array([sx, 0.0, sz])
    # On a normal arm the wrist center also goes round the shoulder when axis 2 turns. On a parallel arm
    # (IRB 2400, 4400, ...) it does not: axis 3 is measured from the horizontal, not from the upper arm,
    # and the controller limits axes 2 and 3 together.
    wx, wz = _circle_center(*(xz(wrist([0, a, 0, 0, j5, 0])) for a in j2s))
    parallel_arm = bool(np.hypot(wx - sx, wz - sz) > 5)

    # wrist range: distance shoulder - wrist center over the range of axis 3 (it only depends on axis 3)
    j3 = np.arange(lim[2][0] + 1, lim[2][1], 2.0)
    dist = [float(np.linalg.norm(wrist([0, 0, a, 0, j5, 0]) - shoulder)) for a in j3]
    r_min, r_max = min(dist), max(dist)

    # pose box: for the IRB 1200-5/0.9 (wrist range ~900 mm) this gives the box of the provided data
    r = round((abs(sx) + r_max + 100) / 100) * 100
    box = {"x": [-r, r], "y": [-r, r], "z": [round((sz - 0.8 * r) / 100) * 100, round((sz + 0.9 * r) / 100) * 100]}

    return {
        "model": model,
        "joint_limits_deg": [[float(a), float(b)] for a, b in limits],
        "joint_limits_from": limits_from,
        "wrist_offset_mm": round(d, 1),
        "shoulder_mm": {"x": round(float(sx), 1), "z": round(float(sz), 1)},
        "wrist_range_mm": [round(r_min), round(r_max)],
        "pose_box_mm": box,
        "parallel_arm": parallel_arm,
        "base_frame_moved": base_moved,
    }


def print_facts(f: dict) -> None:
    s = f["shoulder_mm"]
    print(f"\nRobot: {f['model']}")
    print(f"  joint limits [deg] ({f['joint_limits_from']}):")
    for i, (lo, hi) in enumerate(f["joint_limits_deg"], 1):
        print(f"    axis {i}: {lo:8.1f} .. {hi:7.1f}")
    if abs(s["x"]) < 1:
        print(f"  shoulder (axis 2):       x = 0, y = 0, z = {s['z']:.0f} mm")
    else:
        print(f"  shoulder (axis 2):       {s['x']:.0f} mm out from axis 1, z = {s['z']:.0f} mm "
              "(it turns with axis 1: at angle a it is at x = {:.0f}*cos(a), y = {:.0f}*sin(a))".format(s["x"], s["x"]))
    print(f"  wrist center to flange:  {f['wrist_offset_mm']:.0f} mm along the flange z axis")
    print(f"  range of the wrist:      {f['wrist_range_mm'][0]} to {f['wrist_range_mm'][1]} mm from the shoulder")
    b = f["pose_box_mm"]
    print(f"  random_poses() box [mm]: x {b['x']}, y {b['y']}, z {b['z']}")
    if f.get("parallel_arm"):
        print("  NOTE: parallel arm. Axes 2 and 3 limit each other, so many random joint combinations cannot be")
        print("        reached (controller error 50181). The lower end of the wrist range is approximate.")
    if f.get("base_frame_moved"):
        print("  WARNING: the controller's base frame is not at the origin, so positions are not relative to")
        print("           the robot base. In RobotStudio, do not update the controller base frame for this robot.")


def save(facts: dict) -> None:
    """Write the facts to robot_api/robot.yaml, which random_joints() and random_poses() read."""
    ROBOT_FILE.write_text("# Measured on the controller by robot_api (setup or describe). Do not edit.\n"
                          + yaml.safe_dump(facts, sort_keys=False, allow_unicode=True), encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=None, help="controller address if not the one in config.yaml")
    args = ap.parse_args()
    with Robot(host=args.host) as robot:
        facts = measure(robot)
    save(facts)
    print_facts(facts)
    print(f"\nSaved to {ROBOT_FILE}")


if __name__ == "__main__":
    main()
