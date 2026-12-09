"""
Connection check: can this PC talk to the RobotStudio virtual controller?
=========================================================================

This file works on its own: copy it to any PC with Python and the
`requests` package, open RobotStudio with an IRC5 virtual controller, and run

    python check.py
    python check.py --host http://localhost:8080      # if the controller uses another port
    python check.py --find                            # list all virtual controllers and their ports

or, inside the student package:

    python -m robot_api.check

It goes through the connection step by step and stops at the first step that
fails, with a hint what to do:

    1. Is anything listening on the port?        (TCP connection)
    2. Does the controller answer HTTP, and are user name and password right?
    3. System information: robot, RobotWare, operating mode, motors, program
    4. Is the RobotApi program loaded? If yes: read a variable and time 20 round trips.

Steps 1-3 need nothing but a running virtual controller, so they test the
port before anything else is installed. If step 1 or 2 fails, it lists the
virtual controllers it can find on this PC and their ports.
"""
from __future__ import annotations

import argparse
import socket
import statistics
import sys
import time
from urllib.parse import urlparse

import requests
from requests.auth import HTTPDigestAuth

TASK = "T_ROB1"
MODULE = "RobotApi"   # the RAPID module the student library loads (robot_api/RobotApi.mod)


def ok(text: str) -> None:
    print(f"  OK    {text}")


FIND = None   # set in __main__: (user, password) to look for controllers on other ports after a failure


def fail(text: str, hint: str, find: bool = False) -> None:
    print(f"  FAIL  {text}")
    print(f"        -> {hint}")
    if find and FIND:
        print()
        print_controllers(*FIND)
    sys.exit(1)


def get(session: requests.Session, host: str, path: str) -> dict:
    """GET an RWS resource as JSON, raise for HTTP errors."""
    r = session.get(host + path, params={"json": 1}, timeout=5)
    r.raise_for_status()
    return r.json()["_embedded"]["_state"]


def find_controllers(user: str, password: str) -> list[tuple[int, str, str]]:
    """All RobotStudio virtual controllers on this PC: [(port, system name, robot), ...].

    Every virtual controller is a RobVC.exe process with its own web service port (port 80 only
    for the first one, if 80 is free). Asks Windows which ports these processes listen on and
    tries each one.
    """
    import re
    import subprocess
    try:
        tasks = subprocess.run(["tasklist", "/FI", "IMAGENAME eq RobVC.exe", "/FO", "CSV", "/NH"],
                               capture_output=True, text=True, timeout=10).stdout
        pids = set(re.findall(r'"RobVC\.exe","(\d+)"', tasks))
        net = subprocess.run(["netstat", "-ano", "-p", "TCP"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return []   # not Windows, or the commands are not allowed
    ports = sorted({int(m.group(1)) for m in re.finditer(r"TCP\s+\S+:(\d+)\s+\S+\s+LISTENING\s+(\d+)", net)
                    if m.group(2) in pids})
    found = []
    for port in ports:
        session = requests.Session()
        session.auth = HTTPDigestAuth(user, password)
        try:
            host = f"http://localhost:{port}"
            name = get(session, host, "/rw/system")[0].get("name", "?")
            try:
                robot = get(session, host, "/rw/system/robottype")[0].get("robot-type", "?")
            except (requests.RequestException, KeyError, IndexError, ValueError):
                robot = "?"
            found.append((port, name, robot))
            session.get(host + "/logout", timeout=3)
        except (requests.RequestException, KeyError, IndexError, ValueError):
            pass   # another service of the controller, not the web service
        finally:
            session.close()
    return found


def print_controllers(user: str, password: str) -> None:
    print("Looking for virtual controllers on this PC ...")
    found = find_controllers(user, password)
    if not found:
        print("  none found: is a virtual controller running in RobotStudio?")
        return
    for port, name, robot in found:
        print(f"  port {port:5d}  {name:20s}  {robot}")
    port = found[0][0]
    print(f"\nUse one of them, e.g.  python -m robot_api.check --host http://localhost:{port}")
    print(f"and put that address in robot_api/config.yaml:   host: http://localhost:{port}")


def main(host: str, user: str, password: str) -> None:
    url = urlparse(host)
    port = url.port or (443 if url.scheme == "https" else 80)
    print(f"Checking the controller at {host} (port {port})\n")

    # ------------------------------------------------------------------
    # 1. TCP: is anything listening on the port?
    # ------------------------------------------------------------------
    print("1. TCP connection")
    try:
        with socket.create_connection((url.hostname, port), timeout=3):
            ok(f"something is listening on {url.hostname}:{port}")
    except ConnectionRefusedError:
        fail("connection refused: nothing is listening on this port",
             "start the virtual controller in RobotStudio (Controller tab), wait until it is ready, "
             "and check the port: another program may use port 80", find=True)
    except (socket.timeout, OSError) as e:
        fail(f"no answer ({type(e).__name__}): the connection is blocked or the host is wrong",
             "a firewall or security program may block the port; ask IT to allow local connections to it",
             find=True)

    # ------------------------------------------------------------------
    # 2. HTTP + login
    # ------------------------------------------------------------------
    print("2. HTTP and login")
    session = requests.Session()
    session.auth = HTTPDigestAuth(user, password)
    try:
        r = session.get(host + "/rw/system", params={"json": 1}, timeout=5)
    except requests.RequestException as e:
        fail(f"HTTP request failed: {e}", "something answers on the port, but it is not an HTTP server")
    if r.status_code == 401:
        fail("401: user name or password rejected", f"the default is user 'Default User', password 'robotics'")
    if r.status_code >= 300 or "_embedded" not in r.text:
        fail(f"HTTP {r.status_code}, but not a robot controller answer",
             "another program (for example a web server) uses this port; find the controller's port and use --host",
             find=True)
    ok("the controller answers and accepts the login")

    try:
        # ------------------------------------------------------------------
        # 3. System information
        # ------------------------------------------------------------------
        print("3. System information")
        system = get(session, host, "/rw/system")[0]
        opmode = get(session, host, "/rw/panel/opmode")[0]["opmode"]
        motors = get(session, host, "/rw/panel/ctrlstate")[0]["ctrlstate"]
        program = get(session, host, "/rw/rapid/execution")[0]["ctrlexecstate"]
        ok(f"system {system.get('name')}, RobotWare {system.get('rwversionname')}")
        ok(f"operating mode {opmode}, motors {motors}, program {program}")
        if opmode != "AUTO":
            print("  WARN  the controller should be in AUTO mode (Controller tab > Operating mode)")
        if motors != "motoron":
            print("  WARN  the motors should be on (Controller tab > Motors on)")

        # ------------------------------------------------------------------
        # 4. The RobotApi program
        # ------------------------------------------------------------------
        print("4. RobotApi program")
        modules = [m["name"] for m in get(session, host, f"/rw/rapid/modules?task={TASK}")]
        if MODULE not in modules:
            print(f"  --    the {MODULE} program is not loaded yet (normal on a new controller)")
            print("        -> run  python -m robot_api.setup  to load it, then run this check again")
            print("\nThe connection works.")
            return
        if program != "running":
            fail(f"{MODULE} is loaded but the program is not running", "run  python -m robot_api.setup")
        base = f"{host}/rw/rapid/symbol/data/RAPID/{TASK}/{MODULE}"
        read = lambda name: session.get(f"{base}/{name}", params={"json": 1}, timeout=5).json()["_embedded"]["_state"][0]["value"]
        write = lambda name, value: session.post(
            f"{base}/{name}", params={"json": 1, "action": "set"}, data={"value": value},
            headers={"Content-Type": "application/x-www-form-urlencoded"}, timeout=5).raise_for_status()
        req = int(float(read("req_id")))
        ok(f"read the variable req_id = {req}")
        # 20 round trips with command 0 (does nothing): measures the communication delay
        write("cmd", "0")
        times = []
        for _ in range(20):
            t0 = time.perf_counter()
            req += 1
            write("req_id", str(req))
            while int(float(read("ack_id"))) != req:
                if time.perf_counter() - t0 > 5:
                    fail("the program did not answer within 5 s", "run  python -m robot_api.setup  again")
                time.sleep(0.005)
            times.append((time.perf_counter() - t0) * 1000)
        ok(f"20 round trips, mean {statistics.mean(times):.0f} ms, max {max(times):.0f} ms")
        print("\nEverything works: the student library can be used.")
    finally:
        session.get(host + "/logout", timeout=5)   # free the session slot on the controller
        session.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="http://localhost", help="controller address, e.g. http://localhost:8080")
    ap.add_argument("--user", default="Default User")
    ap.add_argument("--password", default="robotics")
    ap.add_argument("--find", action="store_true", help="only list the virtual controllers on this PC and their ports")
    args = ap.parse_args()
    if args.find:
        print_controllers(args.user, args.password)
    else:
        FIND = (args.user, args.password)
        main(args.host, args.user, args.password)
