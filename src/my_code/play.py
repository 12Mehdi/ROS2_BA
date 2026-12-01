"""Show an exported B-spline trajectory on the robot.

Usage (start ./run.sh first):
    python3 play_trajectory.py <trajectory.json>            # RViz preview only
    python3 play_trajectory.py <trajectory.json> --gazebo   # move the SIMULATED robot

SIMULATION ONLY. Never use --gazebo while connected to the real robot:
these trajectories are not collision-checked.
"""

import argparse
import sys

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from my_code.b_splines.bspline_traj import load_trajectory
from my_code.OMPL_planning.plan_joint_space import get_current_joints

ACTION = "/joint_trajectory_controller/follow_joint_trajectory"
START_TOLERANCE = 0.01  # rad


def to_message(s, every=0.02):
    """JSON trajectory -> ROS JointTrajectory with one point about every 0.02 s."""
    step = max(1, int(round(every / s["meta"]["sample_dt"])))
    last = len(s["t"]) - 1
    indices = list(range(0, last, step)) + [last]  # always keep the end point
    msg = JointTrajectory()
    msg.joint_names = list(s["meta"]["joint_names"])
    for k in indices:
        p = JointTrajectoryPoint()
        p.positions = s["q"][k].tolist()
        p.velocities = s["qd"][k].tolist()
        p.accelerations = s["qdd"][k].tolist()
        ns = int(round(float(s["t"][k]) * 1e9))
        p.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
        msg.points.append(p)
    return msg


def preview(node, traj):
    """Animate in RViz. The robot itself does not move."""
    pub = node.create_publisher(DisplayTrajectory, "/display_planned_path", 10)
    for _ in range(50):  # wait up to 5 s for RViz
        if pub.get_subscription_count() > 0:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        sys.exit("Nothing is listening on /display_planned_path. Is RViz running?")

    msg = DisplayTrajectory()
    msg.trajectory_start.joint_state = JointState(
        name=traj.joint_names, position=traj.points[0].positions
    )
    msg.trajectory_start.is_diff = True
    msg.trajectory.append(RobotTrajectory(joint_trajectory=traj))
    pub.publish(msg)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    print("Sent to RViz.")


def execute(node, traj):
    """Send the trajectory to the controller of the simulated robot."""
    # Safety check: Gazebo publishes /clock. This is a help, not a guarantee.
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.count_publishers("/clock") == 0:
        sys.exit("No /clock found, so the simulation seems not to run. Stopped.")

    current = get_current_joints(traj.joint_names)
    if current is None:
        sys.exit("Could not read the current joint angles.")
    error = np.abs(np.array(current) - np.array(traj.points[0].positions))
    if error.max() > START_TOLERANCE:
        print("The robot is not at the start of the trajectory.")
        print("Start  [deg]:", np.round(np.degrees(traj.points[0].positions), 2))
        print("Robot  [deg]:", np.round(np.degrees(current), 2))
        sys.exit("Move it to the start first (or restart the simulation).")

    client = ActionClient(node, FollowJointTrajectory, ACTION)
    if not client.wait_for_server(timeout_sec=5.0):
        sys.exit(f"Controller not found: {ACTION}")

    goal = FollowJointTrajectory.Goal(trajectory=traj)
    sending = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sending)
    handle = sending.result()
    if not handle.accepted:
        sys.exit("The controller rejected the trajectory.")
    print("Moving...")
    result = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result)
    r = result.result().result
    if r.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
        print("Done.")
    else:
        print("Failed:", r.error_code, r.error_string)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("file", help="exported B-spline trajectory (.json)")
    parser.add_argument(
        "--gazebo", action="store_true", help="move the simulated robot"
    )
    args = parser.parse_args()

    traj = to_message(load_trajectory(args.file))
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("trajectory_player")
    (execute if args.gazebo else preview)(node, traj)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
