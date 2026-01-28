#!/usr/bin/env python
# IKmove_streamed_debug_pitch_PY27.py
# Author: Dane Verkouteren
# Smooth streaming Cartesian + Pitch control for Sawyer via dual mice (Python 2.7 compatible)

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
mouse1_path = '/dev/input/event16'
mouse2_path = '/dev/input/event15'

CONTROL_RATE = 100.0  # Hz

cartesian_scale_xy = 0.0008
cartesian_scale_z  = 0.0008
angular_scale_pitch = 0.002  # radians per mouse count

X_MIN, X_MAX = 0.2, 0.85
Y_MIN, Y_MAX = -0.6, 0.8
Z_MIN, Z_MAX = -0.05, 0.9
PITCH_MIN, PITCH_MAX = -1.2, 1.2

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
    rospy.init_node('IKmove_streamed_debug_py27')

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

    rospy.loginfo("Starting pose: X=%.3f, Y=%.3f, Z=%.3f | RPY=[%.3f, %.3f, %.3f]" %
                  (cur_x, cur_y, cur_z, cur_roll, cur_pitch, cur_yaw))

    mouse1_fd = os.open(mouse1_path, os.O_RDONLY)
    mouse2_fd = os.open(mouse2_path, os.O_RDONLY)
    devices = {mouse1_fd: 'mouse1', mouse2_fd: 'mouse2'}
    FORMAT = 'llHHI'
    EVENT_SIZE = struct.calcsize(FORMAT)

    ema_dx = 0.0
    ema_dy = 0.0
    ema_dz = 0.0
    ema_dp = 0.0

    last_joints = None
    rate = rospy.Rate(CONTROL_RATE)
    print("Press ctrl-c to exit")

    while not rospy.is_shutdown():
        dx1 = dy1 = dx2 = dy2 = 0
        r, _, _ = select(devices.keys(), [], [], 0)
        for fd in r:
            data = os.read(fd, EVENT_SIZE)
            if not data or len(data) < EVENT_SIZE:
                continue
            _, _, ev_type, code, value = struct.unpack(FORMAT, data)
            signed_val = value
            if signed_val > 0x7FFFFFFF:
                signed_val = signed_val - 0x100000000
            which = devices.get(fd)

            if ev_type == 2:  # relative motion
                if code == 0:
                    if which == 'mouse1':
                        dx1 += signed_val
                    elif which == 'mouse2':
                        dx2 += signed_val   # pitch
                elif code == 1:
                    if which == 'mouse1':
                        dy1 += signed_val
                    elif which == 'mouse2':
                        dy2 += signed_val
            elif ev_type == 1 and code == 272 and value == 1:
                if which == 'mouse1':
                    if gripperClosed:
                        gripper.open()
                    else:
                        gripper.close()
                    gripperClosed = not gripperClosed
                elif which == 'mouse2':
                    rospy.loginfo("Base toggle pressed (unused).")

        if dx1 or dy1 or dx2 or dy2:
            print("[RAW] dx1=%d dy1=%d | dx2=%d dy2=%d" % (dx1, dy1, dx2, dy2))

        dx1 = deadband(dx1)
        dy1 = deadband(dy1)
        dx2 = deadband(dx2)
        dy2 = deadband(dy2)

        raw_dx = dy1 * cartesian_scale_xy
        raw_dy = dx1 * cartesian_scale_xy
        raw_dz = -dy2 * cartesian_scale_z
        raw_dp = dx2 * angular_scale_pitch  # pitch

        ema_dx = (1 - ALPHA) * ema_dx + ALPHA * raw_dx
        ema_dy = (1 - ALPHA) * ema_dy + ALPHA * raw_dy
        ema_dz = (1 - ALPHA) * ema_dz + ALPHA * raw_dz
        ema_dp = (1 - ALPHA) * ema_dp + ALPHA * raw_dp

        delta_x = clamp(ema_dx, -MAX_DPOS, MAX_DPOS)
        delta_y = clamp(ema_dy, -MAX_DPOS, MAX_DPOS)
        delta_z = clamp(ema_dz, -MAX_DPOS, MAX_DPOS)
        delta_p = clamp(ema_dp, -MAX_DANGLE, MAX_DANGLE)

        target_x = clamp(cur_x + delta_x, X_MIN, X_MAX)
        target_y = clamp(cur_y + delta_y, Y_MIN, Y_MAX)
        target_z = clamp(cur_z + delta_z, Z_MIN, Z_MAX)
        target_pitch = clamp(cur_pitch + delta_p, PITCH_MIN, PITCH_MAX)

        if delta_x or delta_y or delta_z or delta_p:
            print("[DELTA] dX=%.5f dY=%.5f dZ=%.5f dPitch=%.4f" %
                  (delta_x, delta_y, delta_z, delta_p))
            print("[TARGET] X=%.3f Y=%.3f Z=%.3f | Pitch=%.3f" %
                  (target_x, target_y, target_z, target_pitch))
            print("-" * 50)

        if delta_x == 0 and delta_y == 0 and delta_z == 0 and delta_p == 0:
            if last_joints:
                limb.set_joint_positions(last_joints)
            rate.sleep()
            continue

        tgt_qx, tgt_qy, tgt_qz, tgt_qw = quaternion_from_euler(cur_roll, target_pitch, cur_yaw)

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "base"
        pose.pose.position = Point(target_x, target_y, target_z)
        pose.pose.orientation = Quaternion(tgt_qx, tgt_qy, tgt_qz, tgt_qw)

        joints = solve_ik_for_pose(pose, limb_name='right', limb_obj=limb)
        if joints:
            limb.set_joint_positions(joints)
            last_joints = joints
            cur_x = target_x
            cur_y = target_y
            cur_z = target_z
            cur_pitch = target_pitch
            cur_qx, cur_qy, cur_qz, cur_qw = tgt_qx, tgt_qy, tgt_qz, tgt_qw
        elif last_joints:
            limb.set_joint_positions(last_joints)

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
