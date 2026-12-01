"""
Example 1: the simplest call. Two joint positions in, the data of one move out.

Collecting many moves is up to you: write a loop around move_and_time(), choose the
joint positions (random_joints() can help) and save the results, e.g. as a CSV.
"""
import math

from robot_api import Robot

start = [0, -30, 30, 0, 30, 0]     # the 6 joint angles [deg] where the move starts
end = [60, 40, -20, 0, 40, 0]      # the 6 joint angles [deg] where the move ends

with Robot() as robot:
    # each angle must lie inside the range of its axis; every robot model has its own ranges
    for axis, (low, high) in enumerate(robot.joint_limits(), start=1):
        print(f"axis {axis}: {low:7.1f} .. {high:6.1f} deg")
    # the load (load_kg) must lie between 0 and this; it is different for every robot model
    print(f"load: 0 .. {robot.max_load_kg()} kg")

    # TCP distance: where is the tool end (TCP) at the start and at the end? (the robot does not move)
    p_start = robot.forward(start, tool="tool0").position     # [x, y, z] in mm
    p_end = robot.forward(end, tool="tool0").position
    d_tcp = math.dist(p_start, p_end)                        # straight-line distance [mm]

    # the move itself: the robot really moves, and the controller measures the time
    # optional: load_kg = the mass the robot carries [kg], 0 .. robot.max_load_kg()
    result = robot.move_and_time(start, end, speed="v1000", load_kg=0.0)

print("TCP at start [mm]:", [round(v, 1) for v in p_start])
print("TCP at end   [mm]:", [round(v, 1) for v in p_end])
print("TCP distance [mm]:", round(d_tcp, 3))
print("move time    [s]: ", result.t_meas)
