#!/Team18/bin/env python

import rospy
import intera_interface
import intera_motion_interface
import pygame

def main():
    rospy.init_node('sawyer_mouse_control')

    # Set up the interface to the robot
    limb = intera_interface.Limb('right')

    # Set the arm to its default position
    limb.move_to_neutral()

    # Initialize pygame for mouse control
    pygame.init()
    pygame.mouse.set_visible(True)
    screen = pygame.display.set_mode((628, 628))
    click = 0

    # Control the arm with the mouse
    while not rospy.is_shutdown():
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                return

        # Get the current joint angles
        joint_angles = limb.joint_angles()

        # Get the mouse position
        x, y = pygame.mouse.get_pos()
        print(x)

        # Calculate the joint angles based on the mouse position
        # joint_angles['right_j5'] = -0.1 * y
        joint_angles['right_j6'] = 0.01 * x -3.14

        # Move the arm to the new joint angles
        limb.move_to_joint_positions(joint_angles)

if __name__ == '__main__':
    main()
