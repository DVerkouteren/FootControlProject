#!/Team18/bin/env python

import rospy
import intera_interface
import intera_motion_interface
from intera_motion_msgs.msg import TrajectoryOptions
from intera_motion_interface import MotionWaypoint, MotionTrajectory, MotionWaypointOptions

# Initialize the robot and its interfaces
rospy.init_node('move_sawyer_to_cartesian_point')
limb = intera_interface.Limb('right')

# Define the goal point as a list of x, y, and z coordinates
goal_point = [0.5, 0.0, 0.2]

# Define the MotionWaypoint object for the goal point
waypoint = MotionWaypoint(
    limb=limb,
    pose=limb.endpoint_pose(),
    joint_names=limb.joint_names(),
    joint_angles=limb.joint_angles(),
    options=MotionWaypointOptions(max_joint_speed_ratio=0.5),
)
waypoint.pose = waypoint.pose.copy()
waypoint.pose.position.x = goal_point[0]
waypoint.pose.position.y = goal_point[1]
waypoint.pose.position.z = goal_point[2]

# Define the MotionTrajectory object
trajectory = MotionTrajectory(waypoints=[waypoint], limb=limb)

# Set the trajectory options
trajectory_options = TrajectoryOptions()
trajectory_options.interpolation_type = TrajectoryOptions.CARTESIAN
trajectory_options.action = TrajectoryOptions.START
trajectory_options.max_joint_speed_ratio = 0.5
trajectory_options.pose_only = True

# Execute the trajectory
result = trajectory.execute(trajectory_options)
