"""
Load the RobotApi program into the virtual controller and start it
==================================================================

Run once per controller (and again if the program has stopped):

    python -m robot_api.setup

Before: RobotStudio is open, the IRC5 virtual controller is running, in AUTO
mode with the motors on.

What it does:
    1. uploads robot_api/RobotApi.mod to the controller
    2. stops the program and unloads every other program module
       (each one is first saved as a copy on the controller)
    3. loads RobotApi, sets the program pointer to main and starts it
    4. tests the program with one command
    5. measures the robot and saves robot_api/robot.yaml (see describe.py)
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path

from robot_api import CONFIG, MODULE, Robot, describe
from robot_api._rws import RWS, RWSError

MOD_FILE = Path(__file__).resolve().parent / f"{MODULE}.mod"


def setup(rws: RWS, remote_dir: str) -> None:
    # 0. the library only works with 6-axis robots: stop before changing anything
    try:
        rws.get_joint_limits()
    except RWSError as e:
        if "6-axis" in str(e):
            raise RWSError(f"{rws.get_robot_type() or 'this robot'}: {e}") from None
    # 1. upload the module file
    parent, name = remote_dir.rsplit("/", 1)
    rws.make_dir(parent, name)
    rws.upload_file(f"{remote_dir}/{MODULE}.mod", MOD_FILE.read_bytes())
    print(f"Uploaded {MOD_FILE.name}")

    with rws.mastership():   # program control needs "mastership" of RAPID
        # 2. stop, then unload all program modules
        if rws.get_execution_state() == "running":
            rws.stop()
            for _ in range(50):
                if rws.get_execution_state() != "running":
                    break
                time.sleep(0.1)
            time.sleep(1.0)   # unloading is refused for a moment even after the state says 'stopped'
        for mod in rws.list_modules():
            if mod["type"] != "ProgMod":
                continue
            if mod["name"] != MODULE:
                rws._post(f"/rw/rapid/modules/{mod['name']}", {"name": mod["name"], "path": remote_dir + "/"},
                          task=rws.task, action="save")
                print(f"Saved a copy of {mod['name']} to {remote_dir}/{mod['name']}.mod on the controller")
            rws.unload_module(mod["name"])
            print(f"Unloaded {mod['name']}")
        # 3. load and start
        rws.load_module(f"{remote_dir}/{MODULE}.mod")
        print(f"Loaded {MODULE}")
        rws.reset_pp()
        rws.start()
        print("Program started:", rws.get_execution_state())


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=None, help="controller address if not the one in config.yaml")
    args = ap.parse_args()
    c = CONFIG["controller"]
    rws = RWS(args.host or c["host"], c["user"], c["password"], c["task"], c["mechunit"])
    try:
        setup(rws, c["remote_dir"])
    except RWSError as e:
        print("Setup failed:", e)
        print("Check: virtual controller running, AUTO mode, motors on; then try again.")
        raise SystemExit(1)
    finally:
        rws.close()
    # 4. test, 5. measure the robot (joint limits, shoulder, wrist) and save robot_api/robot.yaml
    with Robot(host=args.host) as robot:
        robot._command(0, {})
        print("Test command answered:", robot.info())
        print("Measuring the robot (about 10 s, it does not move) ...")
        facts = describe.measure(robot)
    describe.save(facts)
    describe.print_facts(facts)
    print()
    print("The library is ready.")
