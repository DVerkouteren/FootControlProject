#!/usr/bin/env python
# IKmove_streamed_debug_modes_PY27.py
# Author: Dane Verkouteren
# Smooth streaming Cartesian <-> Orientation mode toggle (Python 2.7 compatible)

#Do on start up:
#New terminal - > xinput list
#find the two IDs for the Nuvoton HID Mouse
#In terminal - > ctrl+C
#In terminal - > xinput disable <ID1>
#In terminal - > xinput disable <ID2>
#In terminal - > sudo evtest
#find the event numbers for each Nuvoton HID Mouse
#replace mouse1_path and mouse2_path with the event numbers
#In terminal - > sudo chmod a+r /dev/input/event*
#this will grant permissions to read files


#DO after estop
#In terminal - > rosrun intera_interface enable_robot.py -e

#DO to run simulations
#In terminal - > roslaunch sawyer_gazebo sawyer_world.launch

import rospy
import intera_interface
import numpy as np
import os, struct
from select import select
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from intera_core_msgs.srv import SolvePositionIK, SolvePositionIKRequest
from sensor_msgs.msg import JointState
from tf.transformations import euler_from_quaternion, quaternion_from_euler

# --------------------
# Configuration
# --------------------
mouse1_path = '/dev/input/event16' #replcae this with event number1
mouse2_path = '/dev/input/event15' #replace this with event number2

CONTROL_RATE = 100.0  # Hz

cartesian_scale_xy = 0.0008
cartesian_scale_z  = 0.0008
angular_scale = 0.002  # radians per mouse count for orientation

X_MIN, X_MAX = 0.2, 1.2
Y_MIN, Y_MAX = -0.6, 0.8
Z_MIN, Z_MAX = -0.05, 0.9

ROLL_MIN, ROLL_MAX   = -5, 0
PITCH_MIN, PITCH_MAX = -1.2, 1.2
YAW_MIN, YAW_MAX     = -3.14, 3.14

MAX_DPOS   = 0.003
MAX_DANGLE = 0.01

DEADBAND = 2
ALPHA = 0.2

# --------------------
# Helpers
# --------------------
def clamp(x, lo, hi):
    return max(lo, min(x, hi))

def deadband(v, th=DEADBAND):
    if abs(v) < th:
        return 0
    return v

def solve_ik_for_pose(pose_stamped, limb_name='right', timeout=2.0, limb_obj=None):
    ns = "ExternalTools/{}/PositionKinematicsNode/IKService".format(limb_name)
    rospy.wait_for_service(ns, timeout=timeout)
    ik_service = rospy.ServiceProxy(ns, SolvePositionIK)
    req = SolvePositionIKRequest()
    req.pose_stamp.append(pose_stamped)
    req.tip_names.append('right_gripper_tip')

    if limb_obj is not None:
        seed = JointState()
        seed.name = limb_obj.joint_names()
        seed.position = [limb_obj.joint_angle(n) for n in seed.name]
        if hasattr(req, 'seed_angles'):
            req.seed_angles.append(seed)
        elif hasattr(req, 'seeds'):
            req.seeds.append(seed)

    resp = ik_service(req)
    success = False
    if hasattr(resp, 'isValid'):
        success = bool(resp.isValid[0])
    elif hasattr(resp, 'result_type'):
        success = (resp.result_type[0] != 0)
    if success:
        js = resp.joints[0]
        return dict(zip(js.name, js.position))
    return None

# --------------------
# Main
# --------------------
def main():
    rospy.init_node('IKmove_streamed_modes_py27')

    limb = intera_interface.Limb('right')
    rs = intera_interface.RobotEnable()
    rs.enable()

    gripper = intera_interface.Gripper('right_gripper')
    try:
        gripper.calibrate()
    except:
        pass
    gripperClosed = False

    limb.move_to_neutral()
    rospy.sleep(2.0)
    ep = limb.endpoint_pose()
    cur_x = ep['position'].x
    cur_y = ep['position'].y
    cur_z = ep['position'].z

    cur_qx = ep['orientation'].x
    cur_qy = ep['orientation'].y
    cur_qz = ep['orientation'].z
    cur_qw = ep['orientation'].w
    cur_roll, cur_pitch, cur_yaw = euler_from_quaternion([cur_qx, cur_qy, cur_qz, cur_qw])

    # Store separate last known values
    saved_xyz = [cur_x, cur_y, cur_z]
    saved_rpy = [cur_roll, cur_pitch, cur_yaw]

    control_mode = 'cartesian'  # start in XYZ mode

    rospy.loginfo("Starting in CARTESIAN mode")

    mouse1_fd = os.open(mouse1_path, os.O_RDONLY)
    mouse2_fd = os.open(mouse2_path, os.O_RDONLY)
    devices = {mouse1_fd: 'mouse1', mouse2_fd: 'mouse2'}
    FORMAT = 'llHHI'
    EVENT_SIZE = struct.calcsize(FORMAT)

    ema_dx = ema_dy = ema_dz = 0.0
    ema_dr = ema_dp = ema_dyaw = 0.0

    last_joints = None
    rate = rospy.Rate(CONTROL_RATE)
    print("Press ctrl-c to exit")

    while not rospy.is_shutdown():
        dx1 = dy1 = dx2 = dy2 = 0
        r, _, _ = select(devices.keys(), [], [], 0)
        toggle_pressed = False

        for fd in r:
            data = os.read(fd, EVENT_SIZE)
            if not data or len(data) < EVENT_SIZE:
                continue
            _, _, ev_type, code, value = struct.unpack(FORMAT, data)
            signed_val = value
            if signed_val > 0x7FFFFFFF:
                signed_val -= 0x100000000
            which = devices.get(fd)

            if ev_type == 2:
                if code == 0:
                    if which == 'mouse1':
                        dx1 += signed_val
                    elif which == 'mouse2':
                        dx2 += signed_val
                elif code == 1:
                    if which == 'mouse1':
                        dy1 += signed_val
                    elif which == 'mouse2':
                        dy2 += signed_val

            elif ev_type == 1:
                # left button toggles gripper
                if code == 272 and value == 1 and which == 'mouse1':
                    if gripperClosed:
                        gripper.open()
                    else:
                        gripper.close()
                    gripperClosed = not gripperClosed

                # right button on mouse2 toggles mode
                elif code == 273 and value == 1 and which == 'mouse2':
                    toggle_pressed = True

        if toggle_pressed:
            if control_mode == 'cartesian':
                saved_xyz = [cur_x, cur_y, cur_z]
                cur_roll, cur_pitch, cur_yaw = saved_rpy
                control_mode = 'orientation'
                rospy.loginfo("Switched to ORIENTATION mode (roll/pitch/yaw)")
            else:
                saved_rpy = [cur_roll, cur_pitch, cur_yaw]
                cur_x, cur_y, cur_z = saved_xyz
                control_mode = 'cartesian'
                rospy.loginfo("Switched to CARTESIAN mode (x/y/z)")
            rospy.sleep(0.3)  # debounce

        # Deadband & filter
        dx1 = deadband(dx1)
        dy1 = deadband(dy1)
        dx2 = deadband(dx2)
        dy2 = deadband(dy2)

        if control_mode == 'cartesian':
            raw_dx = dy1 * cartesian_scale_xy
            raw_dy = dx1 * cartesian_scale_xy
            raw_dz = -dy2 * cartesian_scale_z

            ema_dx = (1 - ALPHA) * ema_dx + ALPHA * raw_dx
            ema_dy = (1 - ALPHA) * ema_dy + ALPHA * raw_dy
            ema_dz = (1 - ALPHA) * ema_dz + ALPHA * raw_dz

            delta_x = clamp(ema_dx, -MAX_DPOS, MAX_DPOS)
            delta_y = clamp(ema_dy, -MAX_DPOS, MAX_DPOS)
            delta_z = clamp(ema_dz, -MAX_DPOS, MAX_DPOS)

            target_x = clamp(cur_x + delta_x, X_MIN, X_MAX)
            target_y = clamp(cur_y + delta_y, Y_MIN, Y_MAX)
            target_z = clamp(cur_z + delta_z, Z_MIN, Z_MAX)
            target_roll, target_pitch, target_yaw = cur_roll, cur_pitch, cur_yaw

        else:  # orientation mode
            raw_dr   = dy1 * angular_scale
            raw_dp   = dx1 * angular_scale
            raw_dyaw = -dy2 * angular_scale

            ema_dr   = (1 - ALPHA) * ema_dr + ALPHA * raw_dr
            ema_dp   = (1 - ALPHA) * ema_dp + ALPHA * raw_dp
            ema_dyaw = (1 - ALPHA) * ema_dyaw + ALPHA * raw_dyaw

            delta_r   = clamp(ema_dr, -MAX_DANGLE, MAX_DANGLE)
            delta_p   = clamp(ema_dp, -MAX_DANGLE, MAX_DANGLE)
            delta_yaw = clamp(ema_dyaw, -MAX_DANGLE, MAX_DANGLE)

            target_roll  = clamp(cur_roll + delta_r,   ROLL_MIN,  ROLL_MAX)
            target_pitch = clamp(cur_pitch + delta_p,  PITCH_MIN, PITCH_MAX)
            target_yaw   = clamp(cur_yaw + delta_yaw,  YAW_MIN,   YAW_MAX)

            target_x, target_y, target_z = cur_x, cur_y, cur_z

        if control_mode == 'cartesian':
            if delta_x or delta_y or delta_z:
                print("[XYZ] dX=%.4f dY=%.4f dZ=%.4f" % (delta_x, delta_y, delta_z))
        else:
            if delta_r or delta_p or delta_yaw:
                print("[RPY] dR=%.4f dP=%.4f dY=%.4f" % (delta_r, delta_p, delta_yaw))

        # skip if no change
        if control_mode == 'cartesian' and (delta_x == 0 and delta_y == 0 and delta_z == 0):
            rate.sleep(); continue
        if control_mode == 'orientation' and (delta_r == 0 and delta_p == 0 and delta_yaw == 0):
            rate.sleep(); continue

        tgt_qx, tgt_qy, tgt_qz, tgt_qw = quaternion_from_euler(target_roll, target_pitch, target_yaw)

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "base"
        pose.pose.position = Point(target_x, target_y, target_z)
        pose.pose.orientation = Quaternion(tgt_qx, tgt_qy, tgt_qz, tgt_qw)

        joints = solve_ik_for_pose(pose, limb_name='right', limb_obj=limb)
        if joints:
            limb.set_joint_positions(joints)
            last_joints = joints
            cur_x, cur_y, cur_z = target_x, target_y, target_z
            cur_roll, cur_pitch, cur_yaw = target_roll, target_pitch, target_yaw

        rate.sleep()

if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except OSError as e:
        if 'No such file or directory' in str(e):
            rospy.logerr("OSError: Check mouse paths or run 'sudo chmod a+r /dev/input/event*'")
        else:
            raise
