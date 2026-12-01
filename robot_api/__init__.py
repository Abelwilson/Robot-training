"""
robot_api: get data from the robot with a few Python calls
==========================================================

    from robot_api import Robot

    with Robot() as robot:
        result = robot.move_and_time([0, -30, 30, 0, 30, 0], [60, 40, -20, 0, 40, 0], speed="v1000")
    print(result.t_meas, result.d_tcp)

Before the first use, once per controller:  python -m robot_api.setup
To test the connection:                     python -m robot_api.check

Units everywhere: angles in degrees, lengths in mm, quaternions as [qw, qx, qy, qz].

What happens inside (for the curious): every call writes a few variables of the
RAPID program robot_api/RobotApi.mod over HTTP (Robot Web Services), tells the
program to run a command, waits for its answer and reads the results back.
Robot(verbose=True) prints every HTTP request.
"""
from __future__ import annotations

import re
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd
import yaml
from scipy.spatial.transform import Rotation

from robot_api._rws import RWS, RWSError, jointtarget, parse_numbers, robtarget

_HERE = Path(__file__).resolve().parent
CONFIG = yaml.safe_load((_HERE / "config.yaml").read_text(encoding="utf-8"))
# robot.yaml is written by  python -m robot_api.describe  (setup runs it): the facts of the robot in the
# controller. Without it, the IRB 1200 values of config.yaml are used.
ROBOT = {**CONFIG["robot"], "pose_box_mm": CONFIG["pose_box_mm"]}
if (_HERE / "robot.yaml").exists():
    ROBOT.update(yaml.safe_load((_HERE / "robot.yaml").read_text(encoding="utf-8")))
MODULE = "RobotApi"
CMD_NOTHING, CMD_MOVE, CMD_FORWARD, CMD_REACH = 0, 1, 2, 3
LOAD_COG_MM = 50   # centre of gravity of the load: 50 mm out from the flange (fixed)
REASONS = {0: "reachable", 1145: "out of reach", 1075: "a joint would pass its limit"}

__all__ = ["Robot", "RobotError", "MoveResult", "Pose", "ReachResult", "joint_limits", "random_joints", "random_poses"]


class RobotError(RuntimeError):
    """The controller cannot be used; the message says what to do."""


# ---------------------------------------------------------------------------
# What the calls return
# ---------------------------------------------------------------------------
@dataclass
class MoveResult:
    """Result of move_and_time()."""
    ok: bool          # False if the move failed
    t_meas: float     # measured time of the move [s] (-1 if it failed)
    d_tcp: float      # straight-line distance of the TCP from start to end [mm]
    error: int = 0    # 0, or the controller's error number if the move failed


@dataclass
class Pose:
    """Result of forward(): where the TCP is."""
    position: list[float]     # x, y, z [mm]
    quaternion: list[float]   # qw, qx, qy, qz


@dataclass
class ReachResult:
    """Result of reachable()."""
    reachable: bool            # can the robot reach the pose?
    n_configs: int             # in how many of the 8 arm configurations
    reason: str                # "reachable", "out of reach" or "a joint would pass its limit"
    joints: list[float] | None  # one joint solution [deg], None if not reachable


# ---------------------------------------------------------------------------
# The robot
# ---------------------------------------------------------------------------
class Robot:
    """Connection to the virtual controller. Use it in a `with` block so it is closed at the end."""

    def __init__(self, host: str | None = None, verbose: bool = False):
        c = CONFIG["controller"]
        self._rws = RWS(host or c["host"], c["user"], c["password"], c["task"], c["mechunit"])
        self._n_requests, self._http_seconds = 0, 0.0
        self._rws.session.hooks["response"].append(self._count)
        self.verbose = verbose
        self._tool: str | None = None
        self._limits: list[list[float]] | None = None
        self._max_load: float | None = None
        self._load: tuple | None = None      # the load last written to the controller
        try:
            modules = [m["name"] for m in self._rws.list_modules()]
        except Exception as e:  # noqa: BLE001 - any failure here means: no controller
            raise RobotError(f"cannot reach the controller at {self._rws.host} ({e}). "
                             "Is the virtual controller running? Try  python -m robot_api.check") from None
        if MODULE not in modules:
            raise RobotError(f"the {MODULE} program is not loaded. Run  python -m robot_api.setup")
        if self._rws.get_execution_state() != "running":
            raise RobotError("the program is not running. Run  python -m robot_api.setup")
        self._req = int(float(self._get("req_id")))
        model = self._rws.get_robot_type()
        if model and ROBOT.get("model") not in (None, model) and (_HERE / "robot.yaml").exists():
            print(f"WARNING: the robot in the controller is {model}, but robot.yaml describes {ROBOT['model']}. "
                  "Run  python -m robot_api.describe  so the random samples fit this robot.")

    def __enter__(self) -> "Robot":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def close(self) -> None:
        """Log out, so the controller frees the connection."""
        self._rws.close()

    # ---- the calls ---------------------------------------------------------
    def info(self) -> dict:
        """Robot, RobotWare version, operating mode, motors, program state."""
        system = self._rws._state(self._rws._get("/rw/system"))[0]
        return {"system": system.get("name"), "robotware": system.get("rwversionname"),
                "mode": self._rws.get_opmode(), "motors": self._rws.get_controller_state(),
                "program": self._rws.get_execution_state()}

    def joints(self) -> list[float]:
        """The 6 joint angles the robot is at now [deg]."""
        return self._rws.get_jointtarget()

    def joint_limits(self) -> list[list[float]]:
        """[[low, high], ...] of the 6 axes [deg], read from the controller.
        Every joint angle you give to move_and_time() or forward() must lie inside these ranges."""
        if self._limits is None:
            try:
                self._limits = self._rws.get_joint_limits()
            except Exception:  # noqa: BLE001 - fall back to what setup measured
                self._limits = joint_limits()
        return self._limits

    def max_load_kg(self) -> float | None:
        """The heaviest load move_and_time() accepts [kg]: 85 % of the robot's rated payload
        (read from the model name, e.g. IRB 140-6/0.8 -> 6 kg -> 5.1 kg). None if unknown."""
        if self._max_load is None:
            m = re.search(r"-(\d+(?:\.\d+)?)/", self._rws.get_robot_type() or "")
            self._max_load = round(0.85 * float(m.group(1)), 2) if m else -1.0
        return None if self._max_load < 0 else self._max_load

    def move_and_time(self, start: list[float], end: list[float], speed: str | float = "v1000",
                      load_kg: float = 0.0) -> MoveResult:
        """Move to `start`, then time the move from `start` to `end` (MoveAbsJ, stops at both ends).

        start, end: 6 joint angles [deg], inside joint_limits().
        speed: a name from config.yaml (e.g. "v1000", "vmax") or a TCP speed in mm/s.
        load_kg: the mass the robot carries [kg], 0 .. max_load_kg().
        The load's centre of gravity is always LOAD_COG_MM = 50 mm out from the flange, along the tool axis.
        The robot really moves, in real time: a move takes 0.2 to 20 seconds.
        """
        _check_joints(start, self.joint_limits(), "start")
        _check_joints(end, self.joint_limits(), "end")
        self._set_load(load_kg)
        v = CONFIG["speeds"][speed] if isinstance(speed, str) else float(speed)
        status = self._command(CMD_MOVE, {"jt_start": jointtarget(start), "jt_end": jointtarget(end),
                                          "move_speed": f"[{v},{CONFIG['orientation_speed_deg_s']},5000,1000]"},
                               timeout_s=120)
        if status != 0:
            return MoveResult(False, -1.0, float("nan"), status)
        p0 = parse_numbers(self._get("p_start"))[:3]
        p1 = parse_numbers(self._get("p_end"))[:3]
        return MoveResult(True, float(self._get("t_move")), round(float(np.linalg.norm(np.subtract(p1, p0))), 3))

    def move_to(self, joints: list[float], speed: str | float = "v1000") -> MoveResult:
        """Move the robot from where it is now to `joints` [deg] (MoveAbsJ, no load).

        For example to show a pose: robot.move_to(robot.reachable(position, quaternion).joints).
        The result is the same as from move_and_time(), with the time of this move.
        """
        return self.move_and_time(self.joints(), joints, speed=speed)

    def forward(self, joints: list[float], tool: str = "tool0") -> Pose:
        """Where the TCP of `tool` is when the robot stands at `joints` [deg]. The robot does not move."""
        _check_joints(joints, self.joint_limits(), "joints")
        self._set_tool(tool)
        status = self._command(CMD_FORWARD, {"jt_query": jointtarget(joints)})
        if status != 0:
            raise RobotError(f"forward kinematics failed with controller error {status}")
        v = parse_numbers(self._get("rt_result"))
        return Pose(v[0:3], v[3:7])

    def reachable(self, position: list[float], quaternion: list[float], tool: str = "bent") -> ReachResult:
        """Can the robot bring the TCP of `tool` to this position [mm] and orientation [qw, qx, qy, qz]?

        All 8 arm configurations are tried. The robot does not move. About 55 ms per call.
        """
        self._set_tool(tool)
        status = self._command(CMD_REACH, {"rt_query": robtarget(position, quaternion)})
        mask = int(float(self._get("reach_mask")))
        joints = parse_numbers(self._get("jt_result"))[:6] if mask else None
        return ReachResult(mask > 0, bin(mask).count("1"), REASONS.get(status, f"controller error {status}"), joints)

    def stats(self) -> dict:
        """How many HTTP requests this connection has sent, and their mean time."""
        return {"http_requests": self._n_requests,
                "mean_ms": round(1000 * self._http_seconds / max(self._n_requests, 1), 1)}

    # ---- inside: the handshake with RobotApi.mod ---------------------------
    def _get(self, name: str) -> str:
        return self._rws.get_rapid_var(MODULE, name)

    def _set(self, name: str, value: str) -> None:
        self._rws.set_rapid_var(MODULE, name, value)

    def _set_tool(self, tool: str) -> None:
        """Write the tool to the controller, only when it changes."""
        if tool != self._tool:
            t = CONFIG["tools"][tool]
            frame = ",".join(f"{x:.3f}" for x in t["trans"]) + "],[" + ",".join(f"{x:.7f}" for x in t["rot"])
            self._set("api_tool", f"[TRUE,[[{frame}]],[1,[0,0,1],[1,0,0,0],0,0,0]]")
            self._tool = tool

    def _set_load(self, load_kg: float) -> None:
        """Write the load of the move tool to the controller, only when it changes.
        The limits keep the load inside every tested robot's load diagram: beyond it the controller
        stops (50411 "TCP load exceeded", or 50140 "Payload too large", which switches the motors off)."""
        top = self.max_load_kg()
        if load_kg < 0 or (top is not None and load_kg > top):
            raise ValueError(f"load_kg = {load_kg} is outside 0 .. {top} kg for this robot (85 % of its rated payload)")
        key = round(load_kg, 3)
        if key != self._load:
            mass = max(load_kg, 0.001)                  # RAPID needs a mass > 0
            self._set("move_tool", f"[TRUE,[[0,0,0],[1,0,0,0]],[{mass:.3f},[0,0,{LOAD_COG_MM}],"
                                   "[1,0,0,0],0,0,0]]")
            self._load = key

    def _command(self, cmd: int, params: dict[str, str], timeout_s: float = 30.0) -> int:
        """Write the parameters, run one command, wait for the answer. Returns the RAPID status (0 = ok)."""
        for name, value in params.items():
            self._set(name, value)
        self._set("cmd", str(cmd))
        self._req += 1
        self._set("req_id", str(self._req))
        t0 = last_check = time.perf_counter()
        while int(float(self._get("ack_id"))) != self._req:
            now = time.perf_counter()
            if now - last_check > 1.0:   # about once a second: did the program stop?
                last_check = now
                if self._rws.get_execution_state() != "running":
                    return self._recover()
            if now - t0 > timeout_s:
                raise RobotError(f"no answer from the controller after {timeout_s} s")
            time.sleep(0.01)
        return int(float(self._get("status")))

    def _recover(self) -> int:
        """Some errors stop the RAPID program and cannot be caught in RAPID: read the error
        from the event log, then restart the program. Returns the error number."""
        code = -1
        for ev in self._rws._state(self._rws._get("/rw/elog/0", lang="en"))[:10]:
            if int(ev["code"]) not in (10002, 10020, 10125):   # skip plain "program stopped" messages
                code = int(ev["code"])
                break
        self._set("ack_id", str(self._req))
        for attempt in range(10):   # right after an error the controller refuses a restart for a moment
            try:
                with self._rws.mastership():
                    self._rws.reset_pp()
                    self._rws.start()
                return code
            except RWSError:
                time.sleep(0.5)
        raise RobotError("the program stopped and could not be restarted. Run  python -m robot_api.setup")

    def _count(self, response, *args, **kwargs) -> None:
        """Called after every HTTP response: count it, and print it if verbose."""
        if response.status_code == 401:   # the first try of every login: not a real request
            return
        self._n_requests += 1
        self._http_seconds += response.elapsed.total_seconds()
        if self.verbose:
            path = response.request.path_url.split("?")[0]
            print(f"    HTTP {response.request.method:4s} {path}  -> {response.status_code}  "
                  f"{response.elapsed.total_seconds() * 1000:.0f} ms")


# ---------------------------------------------------------------------------
# Random samples (no controller needed)
# ---------------------------------------------------------------------------
def joint_limits() -> list[list[float]]:
    """[[low, high], ...] of the 6 axes [deg], as measured by setup (robot.yaml). No connection needed.
    Robot.joint_limits() reads the same from the controller itself."""
    return [list(map(float, ab)) for ab in ROBOT["joint_limits_deg"]]


def random_joints(n: int, low: list[float] | None = None, high: list[float] | None = None,
                  seed: int = 42) -> np.ndarray:
    """n random joint positions [deg], shape (n, 6), each axis uniform between low and high.

    low, high: 6 angles [deg], your choice, inside the robot's range (see joint_limits()).
    Leave them out to use 90 % of each axis' range (centered in the range).
    The same seed gives the same positions, and position i does not depend on n.
    """
    lim = np.array(joint_limits())
    mid, half = lim.mean(axis=1), (lim[:, 1] - lim[:, 0]) / 2 * CONFIG["robot"]["sample_fraction"]
    lo = mid - half if low is None else np.asarray(low, dtype=float)
    hi = mid + half if high is None else np.asarray(high, dtype=float)
    # only the form is checked here; move_and_time() and forward() check the angles against the
    # ranges read from the controller, which are right even if robot.yaml is from another robot
    for name, q in (("low", lo), ("high", hi)):
        _check_joints(q, [(-np.inf, np.inf)] * 6, name)
    if np.any(lo > hi):
        raise ValueError(f"low must be <= high on every axis: low={lo.tolist()}, high={hi.tolist()}")
    return np.random.default_rng(seed).uniform(lo, hi, size=(n, 6))


def _check_joints(q, lim, name: str = "joints") -> None:
    """Raise a clear error if q is not 6 angles inside the limits."""
    q = np.asarray(q, dtype=float)
    if q.shape != (6,):
        raise ValueError(f"{name} must be 6 joint angles [deg], got {q.tolist()}")
    for i, (v, (a, b)) in enumerate(zip(q, lim), 1):
        if not a <= v <= b:
            raise ValueError(f"{name}: axis {i} = {v:g} deg is outside its range {a:g} .. {b:g} deg "
                             f"({ROBOT.get('model', 'robot')}). See joint_limits().")


def random_poses(n: int, orient: str = "down_cone", seed: int = 42, box: dict | None = None) -> pd.DataFrame:
    """n random TCP poses: columns x, y, z [mm] and qw, qx, qy, qz.

    Positions: uniform in box = {"x": [low, high], "y": [low, high], "z": [low, high]} [mm], your choice.
    Leave it out to use the pose box of robot.yaml (scaled to the robot by setup). Orientation:
      down_cone  the tool points roughly down (within cone_deg of straight down)
      uniform    any orientation
    The same seed gives the same poses, and pose i does not depend on n.
    """
    orients = ["down_cone", "uniform"]
    u = np.random.default_rng([seed, 500 + orients.index(orient)]).random((n, 6))
    box = box or ROBOT["pose_box_mm"]
    lo = np.array([box[a][0] for a in "xyz"])
    hi = np.array([box[a][1] for a in "xyz"])
    pos = lo + (hi - lo) * u[:, :3]
    if orient == "down_cone":
        cos_min = np.cos(np.radians(CONFIG["cone_deg"]))
        tilt = np.arccos(cos_min + (1 - cos_min) * u[:, 3])          # angle away from straight down
        azimuth, spin = 2 * np.pi * u[:, 4], 2 * np.pi * u[:, 5]     # direction of the tilt, turn about the tool axis
        down = Rotation.from_euler("x", 180, degrees=True)
        axis = np.stack([-np.sin(azimuth), np.cos(azimuth), np.zeros(n)], axis=1)
        rot = Rotation.from_rotvec(axis * tilt[:, None]) * down * Rotation.from_euler("z", spin[:, None])
    else:   # uniform random rotation (Shoemake's method)
        a, b = np.sqrt(1 - u[:, 3]), np.sqrt(u[:, 3])
        t1, t2 = 2 * np.pi * u[:, 4], 2 * np.pi * u[:, 5]
        rot = Rotation.from_quat(np.column_stack([a * np.sin(t1), a * np.cos(t1), b * np.sin(t2), b * np.cos(t2)]))
    xyzw = rot.as_quat()
    quat = np.column_stack([xyzw[:, 3], xyzw[:, :3]])   # scipy (x, y, z, w) -> ABB (w, x, y, z)
    quat[quat[:, 0] < 0] *= -1                           # q and -q are the same orientation: keep qw >= 0
    return pd.DataFrame(np.column_stack([pos, quat]), columns=["x", "y", "z", "qw", "qx", "qy", "qz"])
