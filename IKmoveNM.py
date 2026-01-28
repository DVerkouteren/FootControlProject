#!/usr/bin/env python
# IKmove_direct.py
# Author: Dane Verkouteren

import rospy
import intera_interface
import numpy as np
import os, struct
from select import select
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from intera_core_msgs.srv import SolvePositionIK, SolvePositionIKRequest
from sensor_msgs.msg import JointState
from tf.transformations import quaternion_from_euler

# --------------------
# Configuration
# --------------------
mouse1_path = '/dev/input/event16'
mouse2_path = '/dev/input/event11'

dt = 0.016666667  # 60 Hz
cartesian_scale_xy = 0.0008
cartesian_scale_z = 0.0008

X_MIN, X_MAX = 0.45, 0.75
Y_MIN, Y_MAX = -0.25, 0.25
Z_MIN, Z_MAX = 0.15, 0.35

move_timeout = 0.2
baseToggled = False

# --------------------
# Helpers
# --------------------
def clamp(x, lo, hi):
    return max(lo, min(x, hi))

def solve_ik_for_pose(pose_stamped, limb_name='right', timeout=5.0, limb_obj=None):
    ns = "ExternalTools/{}/PositionKinematicsNode/IKService".format(limb_name)
    try:
        rospy.wait_for_service(ns, timeout)
    except rospy.ROSException:
        rospy.logerr("IK service not available at: {}".format(ns))
        return None

    ik_service = rospy.ServiceProxy(ns, SolvePositionIK)
    ik_request = SolvePositionIKRequest()
    ik_request.pose_stamp.append(pose_stamped)
    ik_request.tip_names.append('right_gripper_tip')

    if limb_obj is not None:
        try:
            seed = JointState()
            seed.name = limb_obj.joint_names()
            seed.position = [limb_obj.joint_angle(n) for n in seed.name]
            if hasattr(ik_request, 'seed_angles'):
                ik_request.seed_angles.append(seed)
            elif hasattr(ik_request, 'seeds'):
                ik_request.seeds.append(seed)
        except Exception as e:
            rospy.logwarn("Unable to seed IK: {}".format(e))

    try:
        resp = ik_service(ik_request)
    except rospy.ServiceException as e:
        rospy.logerr("IK service call failed: {}".format(e))
        return None

    success = False
    try:
        if hasattr(resp, "isValid"):
            success = bool(resp.isValid[0])
        elif hasattr(resp, "result_type"):
            success = (resp.result_type[0] != 0)
    except Exception:
        pass

    if success:
        js = resp.joints[0]
        return dict(zip(js.name, js.position))
    else:
        return None

# --------------------
# Main
# --------------------
def main():
    rospy.init_node('IKmove_direct')

    limb = intera_interface.Limb('right')
    rs = intera_interface.RobotEnable()
    rs.enable()

    gripper = intera_interface.Gripper('right_gripper')
    try:
        gripper.calibrate()
    except Exception:
        pass
    gripperClosed = False

    # Move to neutral and capture starting pose
    limb.move_to_neutral()
    rospy.sleep(2.0)
    ep = limb.endpoint_pose()

    # Use robots current orientation (dont force a new quaternion)
    cur_x, cur_y, cur_z = ep['position'].x, ep['position'].y, ep['position'].z
    cur_qx, cur_qy, cur_qz, cur_qw = ep['orientation'].x, ep['orientation'].y, ep['orientation'].z, ep['orientation'].w
    rospy.loginfo("Starting pose: X={:.3f}, Y={:.3f}, Z={:.3f}".format(cur_x, cur_y, cur_z))

    # Open mouse devices
    mouse1_fd = os.open(mouse1_path, os.O_RDONLY)
    mouse2_fd = os.open(mouse2_path, os.O_RDONLY)
    devices = {mouse1_fd: 'mouse1', mouse2_fd: 'mouse2'}

    FORMAT = 'llHHI'
    EVENT_SIZE = struct.calcsize(FORMAT)
    print("Press ctrl-c to exit")

    moved_once = False  # flag to skip first IK call until movement

    while not rospy.is_shutdown():
        dx1 = dy1 = dx2 = dy2 = 0
        r, _, _ = select(devices.keys(), [], [], dt)
        for fd in r:
            data = os.read(fd, EVENT_SIZE)
            if not data or len(data) < EVENT_SIZE:
                continue
            _, _, ev_type, code, value = struct.unpack(FORMAT, data)
            signed_val = value - 2**32 if value >= 2**31 else value
            which = devices.get(fd)

            if ev_type == 2:
                if code == 0:
                    if which == 'mouse1': dx1 += signed_val
                    elif which == 'mouse2': dx2 += signed_val
                elif code == 1:
                    if which == 'mouse1': dy1 += signed_val
                    elif which == 'mouse2': dy2 += signed_val
            elif ev_type == 1 and code == 272 and value == 1:
                if which == 'mouse1':
                    if gripperClosed: gripper.open()
                    else: gripper.close()
                    gripperClosed = not gripperClosed
                    rospy.loginfo("Gripper toggled.")
                elif which == 'mouse2':
                    baseToggled = not baseToggled
                    rospy.loginfo("Base toggled: {}".format("ON" if baseToggled else "OFF"))

        # Only move robot when at least one delta is nonzero
        if dx1 != 0 or dy1 != 0 or dy2 != 0:
            moved_once = True

        if not moved_once:
            # Skip IK until first actual mouse movement
            rospy.sleep(dt)
            continue

        delta_x = clamp(dx1 * cartesian_scale_xy, -0.005, 0.005)
        delta_y = clamp(-dy1 * cartesian_scale_xy, -0.005, 0.005)
        delta_z = clamp(-dy2 * cartesian_scale_z, -0.005, 0.005)

        # if delta_x == 0 and delta_y == 0 and delta_z == 0:
        #     rospy.sleep(dt)
        #     continue

        target_x = clamp(cur_x + delta_x, X_MIN, X_MAX)
        target_y = clamp(cur_y + delta_y, Y_MIN, Y_MAX)
        target_z = clamp(cur_z + delta_z, Z_MIN, Z_MAX)
        rospy.loginfo("dX={:+.4f}, dY={:+.4f}, dZ={:+.4f} Target X={:.3f} Y={:.3f} Z={:.3f}".format(
            delta_x, delta_y, delta_z, target_x, target_y, target_z))

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "base"
        pose.pose.position = Point(target_x, target_y, target_z)
        pose.pose.orientation = Quaternion(cur_qx, cur_qy, cur_qz, cur_qw)

        joint_solution = solve_ik_for_pose(pose, limb_name='right', limb_obj=limb)
        if joint_solution:
            limb.move_to_joint_positions(joint_solution, timeout=move_timeout)
            ep_new = limb.endpoint_pose()
            cur_x = ep_new['position'].x
            cur_y = ep_new['position'].y
            cur_z = ep_new['position'].z

if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except OSError as e:
        if 'No such file or directory' in str(e):
            rospy.logerr("OSError: Check your mouse paths ({}) or run 'sudo chmod a+r /dev/input/event*' for permissions.".format(e))
        else:
            raise
