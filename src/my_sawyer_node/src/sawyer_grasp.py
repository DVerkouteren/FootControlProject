#!/Team18/bin/env python

import rospy
import intera_interface
import pygame

def main():
    rospy.init_node('sawyer_mouse_control')

    # Set up the interface to the robot
    limb = intera_interface.Limb('right')
    gripper = intera_interface.Gripper('right_gripper')

    # Set the arm to its default position
    limb.move_to_neutral()

    # Initialize pygame for mouse control
    pygame.init()
    pygame.mouse.set_visible(True)
    screen = pygame.display.set_mode((640, 480))
    click = 0

    # Control the arm with the mouse
    while not rospy.is_shutdown():
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                return

        # Get the current joint angles
        joint_angles = limb.joint_angles()

        if pygame.mouse.get_pressed()[0] and not pygame.mouse.get_pressed()[2]:
            click = click + 1
        
        if pygame.mouse.get_pressed()[2] and  not pygame.mouse.get_pressed()[0]:
            click = click - 1

        if pygame.mouse.get_pressed()[2] and pygame.mouse.get_pressed()[0]:
            gripper.close()

        if pygame.mouse.get_pressed()[1]:
            gripper.open()


        print(click)

        joint_angles['right_j6'] = 0.1 * click

        # Move the arm to the new joint angles
        limb.move_to_joint_positions(joint_angles)

if __name__ == '__main__':
    main()
