# main.py
# Author: Dane Verkouteren
# Run 'sudo chmod a+r /dev/input/event*' if having trouble with permissions

import rospy
import pyautogui, sys
import intera_interface
import numpy as np
import time
import os
import struct
from select import select
from collections import deque

# --------------------
# Configuration
# --------------------
mouse1_path = '/dev/input/event16'  # Nuvoton HID Mouse (mouse1)
mouse2_path = '/dev/input/event15'  # second Nuvoton HID mouse (mouse2)

print("Reading raw data from:\n  {}\n  {}".format(mouse1_path, mouse2_path))

# smoothing
N = 3  # moving average window
vel_scale = 4.0  # tuning factor (you can reduce if motion is too fast)
dt = 0.016666667  # integration timestep (s) ~ 60 Hz
baseToggled = False

# joint mapping:
# mouse1 Y -> right_j5, mouse1 X -> right_j6
# mouse2 Y -> right_j3, mouse2 X -> right_j4

# position limits (as requested: -pi/2 .. +pi/2)
LIMIT_MIN = -np.pi / 2.0
LIMIT_MAX =  np.pi / 2.0

# --------------------
# Helper functions
# --------------------
def clamp(x, lo, hi): #saturation function
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x

# --------------------
# Init ROS and Limb
# --------------------
rospy.init_node('SawyerFwdKinTester')
limb = intera_interface.Limb('right')

rs = intera_interface.RobotEnable()
rs.enable()

# Initialize gripper
gripper = intera_interface.Gripper('right_gripper')
gripper.calibrate()  # Only needed once after startu
gripperClosed = False

# initial joint angles (use current as baseline)
angles = limb.joint_angles()

# set a desired base pose (your previous values kept)
angles['right_j0'] = np.pi / 4
angles['right_j1'] = -0.5
angles['right_j2'] = -np.pi / 2
# ensure j3..j6 exist in angles dict
for j in ['right_j3', 'right_j4', 'right_j5', 'right_j6']:
    if j not in angles:
        angles[j] = 0.0


# Move to initial pose
limb.move_to_joint_positions(angles)
gripper.open()
rospy.sleep(5.0)
print('Initial pose reached starting control loop. Ctrl-C to quit.')

# --------------------
# Open mice devices
# --------------------
mouse1_fd = os.open(mouse1_path, os.O_RDONLY)
mouse2_fd = os.open(mouse2_path, os.O_RDONLY)
devices = {mouse1_fd: 'mouse1', mouse2_fd: 'mouse2'}

# Linux input_event struct: timeval (two longs) + type (unsigned short) + code (unsigned short) + value (unsigned int)
FORMAT = 'llHHI'
EVENT_SIZE = struct.calcsize(FORMAT)

# --------------------
# Moving-average buffers for each mouse and axis
# --------------------
dx1_buf = deque([0] * N, maxlen=N)
dy1_buf = deque([0] * N, maxlen=N)
dx2_buf = deque([0] * N, maxlen=N)
dy2_buf = deque([0] * N, maxlen=N)

def smooth(buf, new_val):
    buf.append(new_val)
    return float(sum(buf)) / float(len(buf))

# --------------------
# Main loop
# --------------------
print("Press ctrl-c to exit or ctrl-z to fore quit")
while not rospy.is_shutdown():
    # defaults for this cycle (no motion)
    dx1 = 0
    dy1 = 0
    dx2 = 0
    dy2 = 0

    # wait for events on either mouse (timeout allows periodic integration even if no events)
    r, w, x = select(devices.keys(), [], [], dt)
    for fd in r:
        data = os.read(fd, EVENT_SIZE)
        if not data or len(data) < EVENT_SIZE:
            continue
        tv_sec, tv_usec, ev_type, code, value = struct.unpack(FORMAT, data)
        # only handle relative motion events
        if ev_type == 2:  # EV_REL
            signed_val = -4294967296 + value if (value > 4294967296/2) else value
            which = devices.get(fd, None)
            if code == 0:  # REL_X
                print("{}: Move X: {}".format(devices[fd], value))
                if which == 'mouse1':
                    dx1 += signed_val
                elif which == 'mouse2':
                    dx2 += signed_val
            elif code == 1:  # REL_Y
                if which == 'mouse1':
                    dy1 += signed_val
                elif which == 'mouse2':
                    dy2 += signed_val
                print("{}: Move Y: {}".format(devices[fd], value))
        elif ev_type == 1:  # EV_KEY (button event)
        # Left click detection
            if code == 272 and value == 1:  # 272 is BTN_LEFT
                print("LEFT CLICK detected from:", devices[fd])
                if(devices[fd] == 'mouse1'):
                    if gripperClosed: 
                        gripper.open() 
                    else: 
                        gripper.close()
                    gripperClosed = not gripperClosed
                elif(devices[fd] == 'mouse2'):
                    baseToggled = not baseToggled
            
            
    # Smooth the raw deltas with moving-average
    dx1_s = smooth(dx1_buf, dx1)
    dy1_s = smooth(dy1_buf, dy1)
    dx2_s = smooth(dx2_buf, dx2)
    dy2_s = smooth(dy2_buf, dy2)

    # Map smoothed deltas to velocities (rad/s). Tweak scale/denominator as needed.
    # Here we make a reasonably small mapping: large mouse delta -> moderate rad/s
    v5 = dy1_s * vel_scale / 10.0   # mouse1 Y -> right_j5
    v6 = dx1_s * vel_scale / 10.0   # mouse1 X -> right_j6
    v3 = dy2_s * vel_scale / 10.0   # mouse2 Y -> right_j3
    v4 = dx2_s * vel_scale / 10.0   # mouse2 X -> right_j4

    # Integrate velocities to get new target positions
    current = limb.joint_angles()
    # ensure keys exist
    for j in ('right_j3', 'right_j4', 'right_j5', 'right_j6'):
        if j not in current:
            current[j] = angles.get(j, 0.0)

    p3 = current['right_j3'] + v3 * dt
    p4 = current['right_j4'] + v4 * dt
    p5 = current['right_j5'] + v5 * dt
    p6 = current['right_j6'] + v6 * dt

    # Clamp to pi/2 (user requested limits)
    p3 = clamp(p3, LIMIT_MIN, LIMIT_MAX)
    p4 = clamp(p4, LIMIT_MIN, LIMIT_MAX)
    p5 = clamp(p5, LIMIT_MIN, LIMIT_MAX)
    p6 = clamp(p6, LIMIT_MIN, LIMIT_MAX)

    # Update angles dict for motion command (keep other joints unchanged)
    if baseToggled:
        angles['right_j3'] = p3
        angles['right_j4'] = p4
    else:
        angles['right_j3'] = p3
        angles['right_j4'] = p4
    angles['right_j5'] = p5
    angles['right_j6'] = p6

    # Send position command with a short timeout (will behave like velocity-integrated control)
    limb.move_to_joint_positions(angles, timeout=dt)

    # small sleep to maintain loop timing if select timed out early
    # rospy.sleep(dt)  # select already waited up to dt; extra sleep not necessary
    