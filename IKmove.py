# IKmove_revised.py
# Author: Dane Verkouteren
# Run 'sudo chmod a+r /dev/input/event*' if having trouble with permissions

import rospy
import intera_interface
import numpy as np
import os, struct
from select import select
from collections import deque
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from intera_core_msgs.srv import SolvePositionIK, SolvePositionIKRequest
from tf.transformations import quaternion_from_euler
from sensor_msgs.msg import JointState

# --------------------
# Configuration
# --------------------
mouse1_path = '/dev/input/event16'
mouse2_path = '/dev/input/event11'

N = 3  # smoothing window
dt = 0.016666667  # 60 Hz

cartesian_scale_xy = 0.0008
cartesian_scale_z = 0.0008

baseToggled = False

# Workspace limits
X_MIN, X_MAX = 0.45, 0.75
Y_MIN, Y_MAX = -0.25, 0.25
Z_MIN, Z_MAX = 0.15, 0.35

# IK update frequency
ik_update_interval = 0.1 # Reduced frequency for stability (~10 Hz)
move_timeout = 0.2       # Increased timeout for limb.move_to_joint_positions

# --------------------
# Helpers
# --------------------
def clamp(x, lo, hi):
    return max(lo, min(x, hi))


def solve_ik_for_pose(pose_stamped, limb_name='right', timeout=5.0, limb_obj=None):
    """
    Robust Sawyer IK wrapper for all Intera SDK variants.
    - Waits for IK service to be ready
    - Seeds the IK solver with current joint angles
    - Targets the correct end-effector link ('right_gripper_tip')
    - Supports both isValid[] and result_type[] response formats
    Returns: dict(name -> position) on success, or None on failure.
    """

    # Service namespace (case-sensitive)
    ns = "ExternalTools/{}/PositionKinematicsNode/IKService".format(limb_name)

    try:
        rospy.wait_for_service(ns, timeout)
    except rospy.ROSException:
        rospy.logerr("IK service not available at: {}".format(ns))
        return None

    ik_service = rospy.ServiceProxy(ns, SolvePositionIK)

    # Prepare IK request
    ik_request = SolvePositionIKRequest()
    ik_request.pose_stamp.append(pose_stamped)
    ik_request.tip_names.append('right_gripper_tip')  # confirmed from TF

    # Seed the IK solver with current joint state if provided
    if limb_obj is not None:
        try:
            seed_state = JointState()
            seed_state.name = limb_obj.joint_names()
            seed_state.position = [limb_obj.joint_angle(n) for n in seed_state.name]
            # Depending on Intera version, use seed_angles[] or seeds[]
            if hasattr(ik_request, 'seed_angles'):
                ik_request.seed_angles.append(seed_state)
            elif hasattr(ik_request, 'seeds'):
                ik_request.seeds.append(seed_state)
            else:
                rospy.logwarn("No seed field found in IK request message type.")
        except Exception as e:
            rospy.logwarn("Unable to build IK seed: {}".format(e))

    # --- Call the IK service ---
    try:
        resp = ik_service(ik_request)
    except rospy.ServiceException as e:
        rospy.logerr("IK service call failed: {}".format(e))
        return None

    # --- Interpret response depending on SDK version ---
    success = False
    try:
        if hasattr(resp, "isValid"):  # legacy Intera builds
            success = bool(resp.isValid[0])
        elif hasattr(resp, "result_type"):  # newer Intera SDKs
            # Typically, 1 = SUCCESS, 0 = INVALID
            success = (resp.result_type[0] != 0)
        else:
            rospy.logwarn("Unknown IK response structure: {}".format(dir(resp)))
            success = False
    except Exception as e:
        rospy.logerr("Error reading IK response: {}".format(e))
        success = False

    # --- Return result if valid ---
    if success:
        js = resp.joints[0]
        joint_dict = dict(zip(js.name, js.position))
        rospy.loginfo("IK solution found for X={:.3f}, Y={:.3f}, Z={:.3f}".format(
            pose_stamped.pose.position.x,
            pose_stamped.pose.position.y,
            pose_stamped.pose.position.z))
        return joint_dict
    else:
        rospy.logwarn("No valid IK solution for pose X={:.3f}, Y={:.3f}, Z={:.3f}".format(
            pose_stamped.pose.position.x,
            pose_stamped.pose.position.y,
            pose_stamped.pose.position.z))
        return None



# --------------------
# Main
# --------------------
def main():
    rospy.init_node('SawyerFwdKinTester')

    limb = intera_interface.Limb('right')
    rs = intera_interface.RobotEnable()
    rs.enable()

    # Gripper
    gripper = intera_interface.Gripper('right_gripper')
    try:
        gripper.calibrate()
    except Exception:
        pass
    gripperClosed = False

    # Move to neutral and get current pose
    limb.move_to_neutral()
    rospy.sleep(2.0)
    ep = limb.endpoint_pose()
    
    # --------------------
    # Define Fixed Orientation (Euler 0, pi/2, 0 is straight down)
    # The arm will always try to maintain this orientation.
    # --------------------
    qx, qy, qz, qw = quaternion_from_euler(0, np.pi/2, 0)
    rospy.loginfo("Using fixed end-effector orientation (straight down).")
    
    # Use the endpoint's current position, but the fixed orientation
    cur_x = ep['position'].x
    cur_y = ep['position'].y
    cur_z = ep['position'].z
    cur_qx, cur_qy, cur_qz, cur_qw = qx, qy, qz, qw 
    
    rospy.loginfo("Starting position: X={:.3f}, Y={:.3f}, Z={:.3f}".format(cur_x, cur_y, cur_z))

    # --------------------
    # Open mice
    # --------------------
    mouse1_fd = os.open(mouse1_path, os.O_RDONLY)
    mouse2_fd = os.open(mouse2_path, os.O_RDONLY)
    devices = {mouse1_fd:'mouse1', mouse2_fd:'mouse2'}

    FORMAT = 'llHHI'
    EVENT_SIZE = struct.calcsize(FORMAT)

    dx1_buf = deque([0]*N, maxlen=N)
    dy1_buf = deque([0]*N, maxlen=N)
    dx2_buf = deque([0]*N, maxlen=N)
    dy2_buf = deque([0]*N, maxlen=N)

    def smooth(buf, val):
        buf.append(val)
        return float(sum(buf))/len(buf)

    accum_dx = accum_dy = accum_dz = 0.0
    last_ik_time = rospy.Time.now()

    target_x = cur_x
    target_y = cur_y
    target_z = cur_z

    print("Press ctrl-c to exit")

    # --------------------
    # Control loop
    # --------------------
    while not rospy.is_shutdown():
        dx1=dy1=dx2=dy2=0
        r, _, _ = select(devices.keys(), [], [], dt)
        for fd in r:
            data = os.read(fd, EVENT_SIZE)
            if not data or len(data)<EVENT_SIZE: continue
            tv_sec, tv_usec, ev_type, code, value = struct.unpack(FORMAT, data)

            # NOTE: signed_val logic has been fixed for Python 2.7 interpretation of unsigned values
            if value >= 2**31: # Check if the unsigned value is actually negative
                signed_val = -(2**32 - value)
            else:
                signed_val = value
            
            which = devices.get(fd)

            if ev_type==2:  # EV_REL (Relative movement)
                if code==0:
                    if which=='mouse1': dx1+=signed_val
                    elif which=='mouse2': dx2+=signed_val
                elif code==1:
                    if which=='mouse1': dy1+=signed_val
                    elif which=='mouse2': dy2+=signed_val
            elif ev_type==1 and code==272 and value==1: # BTN_LEFT press
                if which=='mouse1':
                    if gripperClosed: gripper.open()
                    else: gripper.close()
                    gripperClosed = not gripperClosed
                    rospy.loginfo("Gripper toggled: {}".format("Closed" if gripperClosed else "Open"))
                elif which=='mouse2':
                    baseToggled = not baseToggled
                    rospy.loginfo("Base Toggled: {}".format("ON" if baseToggled else "OFF"))


        # Smooth
        dx1_s = smooth(dx1_buf, dx1)
        dy1_s = smooth(dy1_buf, dy1)
        dx2_s = smooth(dx2_buf, dx2)
        dy2_s = smooth(dy2_buf, dy2)

        # Map to deltas
        # Clamp movement deltas to prevent large jumps and smooth motion
        delta_x = clamp(dx1_s*cartesian_scale_xy, -0.005, 0.005) 
        delta_y = clamp(-dy1_s*cartesian_scale_xy, -0.005, 0.005)
        delta_z = clamp(-dy2_s*cartesian_scale_z, -0.005, 0.005)

        # Accumulate for slower IK updates
        accum_dx += delta_x
        accum_dy += delta_y
        accum_dz += delta_z

        cur_time = rospy.Time.now()
        if (cur_time - last_ik_time).to_sec() >= ik_update_interval:
            target_x = clamp(cur_x + accum_dx, X_MIN, X_MAX)
            target_y = clamp(cur_y + accum_dy, Y_MIN, Y_MAX)
            target_z = clamp(cur_z + accum_dz, Z_MIN, Z_MAX)
            accum_dx = accum_dy = accum_dz = 0.0 # Reset accumulation

            pose = PoseStamped()
            pose.header.stamp = rospy.Time.now()
            pose.header.frame_id = "base"
            pose.pose.position = Point(target_x, target_y, target_z)
            
            # Use the FIXED orientation
            pose.pose.orientation = Quaternion(cur_qx, cur_qy, cur_qz, cur_qw)

            # Try IK
            joint_solution = solve_ik_for_pose(pose, limb_name='right', limb_obj=limb)

            if joint_solution is not None:
                limb.move_to_joint_positions(joint_solution, timeout=move_timeout)
                
                # UPDATE POSITION based on actual arm location after movement
                ep_new = limb.endpoint_pose()
                cur_x = ep_new['position'].x
                cur_y = ep_new['position'].y
                cur_z = ep_new['position'].z
                # DO NOT update orientation variables: cur_qx, etc. remain the fixed orientation
            else:
                rospy.logwarn("IK failed for X:{:.3f}, Y:{:.3f}, Z:{:.3f}. Skipping step.".format(target_x, target_y, target_z))
                # If IK fails, we keep the old position, but reset accumulated deltas to zero
                # This ensures the next step starts from the last known good location.
                
            last_ik_time = cur_time

if __name__=="__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except OSError as e:
        if 'No such file or directory' in str(e):
            rospy.logerr("OSError: Check your mouse paths ({}) or run 'sudo chmod a+r /dev/input/event*' for permissions.".format(e))
        else:
            raise