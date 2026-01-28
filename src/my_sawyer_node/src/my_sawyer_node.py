#!/Team18/bin/env python

import rospy
import intera_interface

# Initialize ROS node
rospy.init_node('sawyer_movement')

# Get the robot's limb interface
limb = intera_interface.Limb('right')

# Set joint positions
joint_angles = {
    'right_j0': -0.05,
    'right_j1': -1,
    'right_j2': -0.1,
    'right_j3': 1.97,
    'right_j4': 0.08,
    'right_j5': 1.56,
    'right_j6': 0.07,
}

limb.move_to_joint_positions(joint_angles)
