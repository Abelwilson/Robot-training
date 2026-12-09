"""Minimal Robot Web Services 1.0 client (IRC5 / RobotWare 6), used by robot_api.

Only the calls the lab needs. One RWS object = one HTTP session: the
controller limits the number of sessions, so create the client once and
reuse it for the whole program (and call close() at the end).
"""
from __future__ import annotations

import math
import re
from contextlib import contextmanager
from pathlib import Path

import requests
import yaml
from requests.auth import HTTPDigestAuth

CONFIG_PATH = Path(__file__).resolve().parent / "config.yaml"


class RWSError(RuntimeError):
    pass


def parse_numbers(rapid_value: str) -> list[float]:
    """'[[1,2,3],[1,0,0,0],...]' -> [1.0, 2.0, 3.0, 1.0, 0.0, ...]"""
    return [float(x) for x in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", rapid_value)]


def jointtarget(q: list[float]) -> str:
    """6 joint angles [deg] -> RAPID jointtarget text (no external axes)."""
    return "[[" + ",".join(f"{x:.4f}" for x in q) + "],[9E9,9E9,9E9,9E9,9E9,9E9]]"


def robtarget(pos: list[float], quat: list[float], conf: tuple[int, int, int, int] = (0, 0, 0, 0)) -> str:
    """Position [mm] + quaternion [qw, qx, qy, qz] -> RAPID robtarget text (no external axes)."""
    return ("[[" + ",".join(f"{x:.3f}" for x in pos) + "],[" + ",".join(f"{x:.7f}" for x in quat)
            + "],[" + ",".join(str(c) for c in conf) + "],[9E9,9E9,9E9,9E9,9E9,9E9]]")


class RWS:
    def __init__(self, host: str = "http://localhost", user: str = "Default User",
                 password: str = "robotics", task: str = "T_ROB1", mechunit: str = "ROB_1"):
        self.host = host.rstrip("/")
        self.task = task
        self.mechunit = mechunit
        self.session = requests.Session()
        self.session.auth = HTTPDigestAuth(user, password)

    @classmethod
    def from_config(cls, path: Path = CONFIG_PATH) -> "RWS":
        c = yaml.safe_load(path.read_text(encoding="utf-8"))["controller"]
        return cls(c["host"], c["user"], c["password"], c["task"], c["mechunit"])

    # ---- low level -------------------------------------------------------
    def _get(self, path: str, **params) -> dict:
        r = self.session.get(self.host + path, params={"json": 1, **params}, timeout=10)
        self._check(r)
        return r.json()

    def _post(self, path: str, data: dict | None = None, **params) -> requests.Response:
        # RWS rejects a POST without this header (415), even when the body is empty
        headers = {"Content-Type": "application/x-www-form-urlencoded"}
        r = self.session.post(self.host + path, params={"json": 1, **params}, data=data or {},
                              headers=headers, timeout=10)
        self._check(r)
        return r

    @staticmethod
    def _check(r: requests.Response) -> None:
        if r.status_code >= 300:
            raise RWSError(f"{r.request.method} {r.url} -> {r.status_code}: {r.text[:300]}")

    @staticmethod
    def _state(js: dict) -> list[dict]:
        return js["_embedded"]["_state"]

    # ---- RAPID variables -------------------------------------------------
    def _symbol_path(self, module: str, name: str, task: str | None) -> str:
        return f"/rw/rapid/symbol/data/RAPID/{task or self.task}/{module}/{name}"

    def get_rapid_var(self, module: str, name: str, task: str | None = None) -> str:
        """Value as RAPID text, e.g. '3' or '[[0,0,0,0,30,0],[9E+09,...]]'."""
        return self._state(self._get(self._symbol_path(module, name, task)))[0]["value"]

    def set_rapid_var(self, module: str, name: str, value: str, task: str | None = None) -> None:
        """value is RAPID text, e.g. '5' or '[1000,500,5000,1000]'."""
        self._post(self._symbol_path(module, name, task), {"value": value}, action="set")

    # ---- motion / state --------------------------------------------------
    def get_jointtarget(self) -> list[float]:
        s = self._state(self._get(f"/rw/motionsystem/mechunits/{self.mechunit}/jointtarget"))[0]
        return [float(s[f"rax_{i}"]) for i in range(1, 7)]

    def get_execution_state(self) -> str:
        """'running' or 'stopped'."""
        return self._state(self._get("/rw/rapid/execution"))[0]["ctrlexecstate"]

    def get_controller_state(self) -> str:
        """'motoron', 'motoroff', 'guardstop', 'emergencystop', ..."""
        return self._state(self._get("/rw/panel/ctrlstate"))[0]["ctrlstate"]

    def get_opmode(self) -> str:
        return self._state(self._get("/rw/panel/opmode"))[0]["opmode"]

    # ---- configuration (read only) ------------------------------------------
    def get_cfg_instances(self, domain: str, type_: str) -> dict[str, dict[str, str]]:
        """Instances of one configuration type, e.g. ("MOC", "ARM") -> {"rob1_1": {"upper_joint_bound": "2.96", ...}}."""
        out = {}
        for s in self._state(self._get(f"/rw/cfg/{domain}/{type_}/instances")):
            attrs = {a.get("_title"): a.get("value") for a in s.get("attrib", []) if isinstance(a, dict)}
            attrs.update({k: v for k, v in s.items() if isinstance(v, str) and not k.startswith("_")})
            out[attrs.get("name") or s.get("_title")] = attrs
        return out

    def get_joint_limits(self) -> list[list[float]]:
        """[[lower, upper], ...] for the 6 axes [deg], from the motion configuration (MOC / ARM)."""
        arms = self.get_cfg_instances("MOC", "ARM")
        limits = []
        for axis in range(1, 7):
            a = next((v for k, v in arms.items() if k and k.lower() == f"rob1_{axis}"), None)
            if a is None:
                raise RWSError(f"the robot has no axis {axis}: robot_api works with 6-axis robots only")
            limits.append([round(math.degrees(float(a["lower_joint_bound"])), 2),
                           round(math.degrees(float(a["upper_joint_bound"])), 2)])
        return limits

    def get_robot_type(self) -> str:
        """Robot model, e.g. 'IRB 1200-5/0.9'. Tries two places; '' if neither works."""
        try:
            s = self._state(self._get("/rw/system/robottype"))[0]
            value = s.get("robot-type") or next((v for k, v in s.items() if not k.startswith("_")), "")
            if value:
                return str(value)
        except (RWSError, KeyError, IndexError, StopIteration, ValueError):
            pass
        try:
            robots = self.get_cfg_instances("MOC", "ROBOT")
            return next(v.get("use_robot_type", "") for k, v in robots.items() if k and k.lower() == "rob_1")
        except (RWSError, KeyError, IndexError, StopIteration, ValueError):
            return ""

    # ---- program control (needs rapid mastership) -------------------------
    def reset_pp(self) -> None:
        self._post("/rw/rapid/execution", action="resetpp")

    def start(self) -> None:
        self._post("/rw/rapid/execution", {
            "regain": "continue", "execmode": "continue", "cycle": "forever",
            "condition": "none", "stopatbp": "disabled", "alltaskbytsp": "false",
        }, action="start")

    def stop(self) -> None:
        self._post("/rw/rapid/execution", {"stopmode": "stop", "usetsp": "normal"}, action="stop")

    def load_module(self, remote_path: str, replace: bool = True) -> None:
        self._post(f"/rw/rapid/tasks/{self.task}", {
            "modulepath": remote_path, "replace": str(replace).lower()}, action="loadmod")

    def unload_module(self, module: str) -> None:
        self._post(f"/rw/rapid/tasks/{self.task}", {"module": module}, action="unloadmod")

    def list_modules(self) -> list[dict]:
        return self._state(self._get("/rw/rapid/modules", task=self.task))

    # ---- files -------------------------------------------------------------
    def download_file(self, remote_path: str) -> bytes:
        r = self.session.get(f"{self.host}/fileservice/{remote_path}", timeout=30)
        self._check(r)
        return r.content

    def upload_file(self, remote_path: str, content: bytes) -> None:
        r = self.session.put(f"{self.host}/fileservice/{remote_path}", data=content,
                             headers={"Content-Type": "text/plain;v=2.0"}, timeout=30)
        self._check(r)

    def make_dir(self, remote_parent: str, name: str) -> None:
        r = self.session.post(f"{self.host}/fileservice/{remote_parent}",
                              data={"fs-newname": name, "fs-action": "create"}, timeout=10)
        if r.status_code >= 300 and "exist" not in r.text.lower():
            self._check(r)

    # ---- mastership ----------------------------------------------------------
    def request_mastership(self, domain: str = "rapid") -> None:
        self._post(f"/rw/mastership/{domain}", action="request")

    def release_mastership(self, domain: str = "rapid") -> None:
        self._post(f"/rw/mastership/{domain}", action="release")

    @contextmanager
    def mastership(self, domain: str = "rapid"):
        self.request_mastership(domain)
        try:
            yield
        finally:
            self.release_mastership(domain)

    def close(self) -> None:
        """Log out so the controller frees the session slot."""
        try:
            self.session.get(self.host + "/logout", timeout=5)
        finally:
            self.session.close()
