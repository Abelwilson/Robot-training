"""
Example 2: the simplest reachability call. One pose of the tool in, reachable or not out.
The question itself does not move the robot. If the pose is reachable, the robot then
moves there, so you can see it in RobotStudio.
"""
from robot_api import Robot

position = [500, 0, 400]          # where the tool end (TCP) should be: x, y, z [mm]
quaternion = [0, 0, 1, 0]         # which way it should point: qw, qx, qy, qz (this one = straight down)

with Robot() as robot:
    result = robot.reachable(position, quaternion, tool="bent")     # the robot does not move

    print("reachable:", result.reachable)
    print("reason:   ", result.reason)

    if result.reachable:
        # result.joints = the 6 joint angles [deg] that bring the TCP to the pose
        print("joints [deg]:", [round(q, 1) for q in result.joints])
        robot.move_to(result.joints)                                   # the robot moves there
        print("the robot is now at the pose. The bent tool is not drawn in RobotStudio:")
        print("you see the flange, and the tool end would be at", position)
