#!/Team18/bin/env python

import rospy
import intera_interface
import intera_interface.head_display as head
from intera_interface import Limb

def main():
    rospy.init_node('sawyer_point_up')

    # Set up the interface to the robot
    limb = intera_interface.Limb('right')

    # Set the arm to its default position
    limb.move_to_neutral()

    # Get the current joint angles
    joint_angles = limb.joint_angles()

    # Set the joint angles to make the arm point straight up
    joint_angles['right_j4'] = 0

    # Move the arm to the new joint angles
    limb.move_to_joint_positions(joint_angles)

if __name__ == '__main__':
    main()
