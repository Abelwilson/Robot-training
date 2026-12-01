# Student package B: collect the data yourself

You use a Python library, `robot_api`, to collect data from the virtual robot in RobotStudio, then do the machine learning. You decide how much data to collect.

You do not need to know robotics or write robot programs.

## What is in this folder

```
example_1_one_move.py     the simplest example: two joint positions -> TCP distance and move time
example_2_one_pose.py     the simplest example: one pose -> reachable or not (if yes, the robot goes there)
robot_api/                the library that gets data from the robot (use it, no need to change it)
                          after setup it also holds robot.yaml: the facts of your robot
```

## The first time

1. **Open RobotStudio**, open the station your teacher gave you, and wait until the virtual controller has started. The controller must be in **AUTO mode** with the **motors on**.
2. **Install the Python packages** (Python 3.11 or newer):
   ```bash
   pip install -r requirements.txt
   ```
3. **Check the connection:**
   ```bash
   python -m robot_api.check
   ```
   It checks step by step whether it can reach the controller, and stops at the first step that fails, saying why.
4. **Load the robot program** (once per controller):
   ```bash
   python -m robot_api.setup
   ```
5. **Run the first example:**
   ```bash
   python example_1_one_move.py
   ```
   The robot moves in RobotStudio and the time of the move is printed.

## The simplest example

```python
import math

from robot_api import Robot

start = [0, -30, 30, 0, 30, 0]     # where the move starts: 6 joint angles (degrees)
end = [60, 40, -20, 0, 40, 0]      # where the move ends: 6 joint angles (degrees)

with Robot() as robot:
    # TCP distance: where is the tool end (TCP) at the start and at the end? (the robot does not move)
    p_start = robot.forward(start, tool="tool0").position     # [x, y, z] in mm
    p_end = robot.forward(end, tool="tool0").position
    d_tcp = math.dist(p_start, p_end)                        # straight-line distance [mm]

    # the move itself: the robot really moves, and the controller measures the time
    result = robot.move_and_time(start, end, speed="v1000", load_kg=0.0)   # load_kg: 0 .. robot.max_load_kg()

print("TCP distance [mm]:", round(d_tcp, 3))
print("move time    [s]: ", result.t_meas)
```

(The full code is in `example_1_one_move.py`.)

**The programs that collect many moves and many poses are yours to write:** put a loop around `move_and_time()` or `reachable()`, decide how many samples and from which range, and save the results, for example as a CSV. `random_joints(n, low, high)` (joint positions) and `random_poses(n, orient, box=...)` (poses) can make random samples for you, see the function table below.

**Every joint angle must lie inside the range of its axis**, and each robot model has its own ranges. Example 1 prints them first, and `robot.joint_limits()` reads them. If an angle is outside, the library tells you which axis and what its range is.

**The load works the same way:** `load_kg` must lie between 0 and `robot.max_load_kg()`, which is different for every robot model (for example 2.55 kg for an IRB 120, 10.2 kg for an IRB 2600). Example 1 prints it too. If the load is too heavy, the library says so and the robot does not move.

## Functions of the library

| Function | Input | Returns | Robot moves? | Time |
|---|---|---|---|---|
| `robot.move_and_time(start, end, speed, load_kg)` | start and end, 6 joint angles each (degrees); speed such as `"v1000"`; `load_kg` the mass the robot carries (kg), 0 to `robot.max_load_kg()`, can be left out (no load) | `t_meas` move time (s), `d_tcp` straight-line TCP distance (mm), `ok` success | yes | 0.2–20 s |
| `robot.max_load_kg()` | nothing | the heaviest `load_kg` this robot accepts (85% of its rated payload) | no | a few ms |
| `robot.reachable(position, quaternion, tool)` | position `[x, y, z]` (mm), orientation `[qw, qx, qy, qz]`, tool `"bent"` or `"tool0"` | `reachable`, `reason`, `n_configs` (how many arm postures work), `joints` (one joint solution, None if not reachable) | no | about 55 ms |
| `robot.move_to(joints, speed)` | 6 joint angles (degrees), e.g. `result.joints` from `reachable()`; speed can be left out (`"v1000"`) | the same as `move_and_time()` | yes | 0.2–20 s |
| `robot.forward(joints, tool)` | 6 joint angles (degrees) | position and orientation of the tool end | no | about 50 ms |
| `robot.joint_limits()` | nothing | the range of the 6 axes `[[low, high], ...]` (degrees), read from the controller | no | a few ms |
| `robot.joints()` | nothing | the robot's current 6 joint angles | no | a few ms |
| `robot.info()` | nothing | controller info: version, mode, motors, program state | no | a few ms |
| `robot.stats()` | nothing | how many HTTP requests were sent so far, and their mean time | no | |

**Functions that create random samples** (no robot connection needed):

| Function | Returns |
|---|---|
| `joint_limits()` | the range of the 6 axes (as measured and saved by setup) |
| `random_joints(n, low, high, seed)` | n random joint positions, each axis between `low` and `high` (6 angles, your choice, inside the robot's range). Leave them out to use 90% of each axis' range |
| `random_poses(n, orient, seed, box)` | n random poses: `orient="down_cone"` tool roughly pointing down, `"uniform"` any direction. Positions inside `box = {"x": [low, high], "y": [...], "z": [...]}` (mm); leave it out for a box that fits the robot |

The same `seed` gives the same samples.

**Speeds:** `"v100"`, `"v200"`, `"v500"`, `"v1000"`, `"v2000"`, `"v3000"`, `"v5000"`, `"v7000"` (= `"vmax"`), TCP speed in mm/s.

**Load:** the controller plans each move with the load you give, like a real robot carrying a part: a heavier load means slower acceleration. For example `robot.move_and_time(start, end, speed="vmax", load_kg=2.0)`. The load's centre of gravity is always 50 mm out from the flange. The library refuses loads above `robot.max_load_kg()`, because the controller would stop.

**Time budget:** the virtual controller runs in real time. A long move takes about 2 s at v1000 and 17 s at v100; a short, fast move (joints turning 5–40 degrees, v3000 or faster) about 0.4 s, plus about 0.5 s for going to the start; a reachability query about 55 ms, so 10,000 poses take about 10 minutes.

## See what happens behind a call

`Robot(verbose=True)` prints every HTTP request:

```python
with Robot(verbose=True) as robot:
    robot.reachable([500, 0, 400], [0, 0, 1, 0])
```

You will see what one call does:
1. Python writes the parameters into controller variables;
2. it sends a request number;
3. it asks the controller again and again whether it has answered;
4. it reads the results back.

This is how Python and the robot controller talk. The program running on the controller is `robot_api/RobotApi.mod`, about 130 lines. You can read it if you are curious, but you do not need to change it.

## Different robots

Your teacher may give different groups different robot models. At the end, `python -m robot_api.setup` measures the robot in the controller (the robot does not move, about 10 s), prints the result and saves it in `robot_api/robot.yaml`:

- the model and the range of the 6 joints (read from the controller)
- where the shoulder (axis 2) is, the distance from the wrist center to the flange, and how far the wrist can reach (measured with forward kinematics)
- the box `random_poses()` draws from (scaled to the robot)

`random_joints()` and `random_poses()` use these values by themselves, so the random samples always fit your robot.

**Robot data (ranges, shoulder, wrist):** use the values setup prints for your robot (also in `robot_api/robot.yaml`). On some robots the shoulder is not on axis 1 but some distance out from it, and turns with axis 1; setup says so, and then the "distance to the shoulder" must be computed from the axis-1 angle.

After changing the robot, run `python -m robot_api.setup` again. The library reminds you if you forget.

- Only 6-axis robots work. For a 4-axis robot (such as the IRB 460), setup says so and stops.
- On parallel-arm robots (such as the IRB 4400), axes 2 and 3 limit each other, and about half of the random joint combinations cannot be reached. Those moves fail (`result.ok` is False, controller error 50181): your program should skip them and collect more.
- If a station has several robots, each one has its own controller and port. Put the address of the one you use in `host` in `robot_api/config.yaml`.

## Troubleshooting

- **`python -m robot_api.check` says the connection was refused:** the virtual controller has not started, or it does not use port 80. check then lists every virtual controller on this PC with its port (or run `python -m robot_api.check --find`). If the controller does not use port 80, put its address in `host` in `robot_api/config.yaml`, for example `http://localhost:8080`.
- **It says the program is not loaded or not running:** run `python -m robot_api.setup`.
- **A move failed (`result.ok` is False):** `result.error` is the controller's error number. The library restarts the controller program by itself, so your script can go on.
- **Error 50411 or 50140 (load too large):** the load is outside what the robot may carry. The library's limits normally prevent this. After 50140 the motors are off: switch them on again in RobotStudio (Controller tab), then run `python -m robot_api.setup`.
- **While collecting:** do not let the PC sleep or close RobotStudio, and run only one script at a time.
