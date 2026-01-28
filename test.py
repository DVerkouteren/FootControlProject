#Begin by importing the proper libraries/classes.
import rospy
import pyautogui, sys
import intera_interface
import numpy as np
import time
import pylab as plb
import csv

#Initialize the connection, then define the name of the limb class

rospy.init_node('SawyerFwdKinTester')

limb = intera_interface.Limb('right')

angles = limb.joint_angles()
efforts = limb.joint_efforts()

#This is used if you want to have a different zero location for the robot base joint.
zer = 0
angles['right_j0'] = np.pi / 4


angles['right_j1'] = -0.5
angles['right_j2'] = -np.pi / 2
angles['right_j3'] = 0
angles['right_j4'] = 0
angles['right_j5'] = 0
angles['right_j6'] = 0

#Defining the move function and angle torque functions for the robot.
def moveIt():
	limb.move_to_joint_positions(angles)
	return
def torqueIt():
	limb.set_joint_torques(efforts)
	return

#Moving to the zero position then waiting for motion to cease.
moveIt()
rospy.sleep(5)


#Defines PD gains to hold arm joints not being controlled steady.
kp_mult = 1
kd_mult = 1
kp1=200.0*kp_mult
kd1=20.0*kd_mult
kp2=80.0*kp_mult
kd2=20.0*kd_mult
kp4=0.8*kp_mult
kd4=0.3*kd_mult
kp5=0.5*kp_mult
kd5=0.3*kd_mult
kp6=0.5*kp_mult
kd6=0.3*kd_mult




set6 = 0
set5 = 0
set4 =0
set2 =0
set1 =0

print('Press Ctrl-Z to quit.')

alpha = 0.1  # smoothing factor
prev5 = limb.joint_angle('right_j5')
prev6 = limb.joint_angle('right_j6')

while not rospy.is_shutdown():
    x, y = pyautogui.position()

    target5 = (y / 1079.0) * np.pi - np.pi / 2.0
    target6 = (x / 1919.0) * np.pi - np.pi / 2.0

    # Exponential smoothing
    prev5 = (1 - alpha) * prev5 + alpha * target5
    prev6 = (1 - alpha) * prev6 + alpha * target6

    angles['right_j5'] = prev5
    angles['right_j6'] = prev6

    limb.move_to_joint_positions(angles, timeout=0.016)
	