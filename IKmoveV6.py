#!/usr/bin/env python
# IKmove_streamed_debug_pitch_PY27.py
# Author: Dane Verkouteren
# Smooth streaming Cartesian + Pitch control for Sawyer via dual mice (Python 2.7 compatible)

import rospy
import intera_interface
import numpy as np
import os, struct, sys, termios, tty, fcntl
from select import select
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from intera_core_msgs.srv import SolvePositionIK, SolvePositionIKRequest
from sensor_msgs.msg import JointState
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from visualization_msgs.msg import Marker  # <-- RViz marker for target viz
import tf  # <-- added: to detect the available tool frame in sim vs real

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

# --------------------
# Configuration
# --------------------
mouse1_path = '/dev/input/event16'
mouse2_path = '/dev/input/event14'

CONTROL_RATE = 100.0  # Hz

cartesian_scale_xy = 0.0008
cartesian_scale_z  = 0.0008
angular_scale = 0.002  # radians per mouse count (used for orientation mode)

X_MIN, X_MAX = 0.2, 1.2
Y_MIN, Y_MAX = -0.6, 0.8
Z_MIN, Z_MAX = -0.05, 0.9

ROLL_MIN, ROLL_MAX   = -5, 0
PITCH_MIN, PITCH_MAX = -1.2, 1.2
YAW_MIN, YAW_MAX     = -3.14, 3

# Per-cycle clamps
MAX_DPOS   = 0.003
MAX_DANGLE = 0.01

# Filters
DEADBAND = 2
ALPHA = 0.2   # smoothing coefficient (smaller = smoother)

# Safety: simple table plane to prevent dips (software clamp)
TABLE_Z = 0.10      # table height (m)
SAFE_MARGIN = 0.02  # extra safety margin above the table

# --------------------
# Helpers
# --------------------
def clamp(x, lo, hi):
    return max(lo, min(x, hi))

def deadband(v, th=DEADBAND):
    if abs(v) < th:
        return 0
    return v

def detect_tip_frame(base_frame):
    """
    Detect an available tool frame so IK can build the chain in both Gazebo and on hardware.
    Tries common Sawyer end-effector frames in order.
    """
    listener = tf.TransformListener()
    candidates = ['right_gripper_tip', 'right_hand', 'right_l6']
    start = rospy.Time.now()
    # give TF a brief chance to populate
    while (rospy.Time.now() - start).to_sec() < 2.0 and not rospy.is_shutdown():
        try:
            for tip in candidates:
                try:
                    listener.waitForTransform(base_frame, tip, rospy.Time(0), rospy.Duration(0.3))
                    # got it
                    return tip
                except (tf.Exception, tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                    pass
        except Exception:
            pass
        rospy.sleep(0.05)
    # default to right_hand if nothing is found
    rospy.logwarn("Could not detect a valid tool frame; defaulting to 'right_hand'")
    return 'right_hand'

def solve_ik_for_pose(ik_service, pose_stamped, limb_obj, tip_name):
    req = SolvePositionIKRequest()
    req.pose_stamp.append(pose_stamped)
    req.tip_names.append(tip_name)

    # always seed with current measured joints to bias toward continuity
    seed = JointState()
    seed.name = limb_obj.joint_names()
    seed.position = [limb_obj.joint_angle(n) for n in seed.name]
    if hasattr(req, 'seed_angles'):
        req.seed_angles.append(seed)
    elif hasattr(req, 'seeds'):
        req.seeds.append(seed)

    try:
        resp = ik_service(req)
        success = False
        if hasattr(resp, 'isValid'):
            success = bool(resp.isValid[0])
        elif hasattr(resp, 'result_type'):
            success = (resp.result_type[0] != 0)
        if success:
            js = resp.joints[0]
            return dict(zip(js.name, js.position))
    except rospy.ServiceException:
        pass
    return None

def make_target_marker(frame_id, x, y, z):
    m = Marker()
    m.header.frame_id = frame_id
    m.header.stamp = rospy.Time.now()
    m.ns = "desired_target"
    m.id = 0
    m.type = Marker.SPHERE
    m.action = Marker.ADD
    m.pose.position.x = x
    m.pose.position.y = y
    m.pose.position.z = z
    m.pose.orientation.x = 0.0
    m.pose.orientation.y = 0.0
    m.pose.orientation.z = 0.0
    m.pose.orientation.w = 1.0
    # visible but not huge
    m.scale.x = 0.04
    m.scale.y = 0.04
    m.scale.z = 0.04
    # RViz requires alpha > 0 to display
    m.color.r = 1.0
    m.color.g = 0.3
    m.color.b = 0.0
    m.color.a = 0.9
    m.lifetime = rospy.Duration(0.0)  # persist until updated
    return m

# ---- Keyboard (non-blocking single-char) ----
def _stdin_set_cbreak():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    # also set nonblocking
    fl = fcntl.fcntl(fd, fcntl.F_GETFL)
    fcntl.fcntl(fd, fcntl.F_SETFL, fl | os.O_NONBLOCK)
    return old

def _stdin_restore(old):
    try:
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old)
    except:
        pass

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

    # RViz publishers (commanded pose and target marker)
    desired_pose_pub = rospy.Publisher('/desired_pose', PoseStamped, queue_size=1)
    target_marker_pub = rospy.Publisher('/desired_target', Marker, queue_size=1)

    # Cache IK service once (reduces toggle lag)
    ns = "ExternalTools/right/PositionKinematicsNode/IKService"
    rospy.wait_for_service(ns, timeout=5.0)
    ik_service = rospy.ServiceProxy(ns, SolvePositionIK)

    limb.move_to_neutral()
    rospy.sleep(2.0)

    # Capture the exact startup state (for 'r' full reset)
    start_joints = limb.joint_angles()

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

    # Detect available tool frame (fixes Gazebo error: "Couldn't find chain base to right_gripper_tip")
    base_frame = "base"
    tip_name = detect_tip_frame(base_frame)
    rospy.loginfo("Using tip frame for IK: %s" % tip_name)

    mouse1_fd = os.open(mouse1_path, os.O_RDONLY)
    mouse2_fd = os.open(mouse2_path, os.O_RDONLY)
    # make mice non-blocking so we can drain their event queues fully each loop
    for fd in (mouse1_fd, mouse2_fd):
        try:
            fl = fcntl.fcntl(fd, fcntl.F_GETFL)
            fcntl.fcntl(fd, fcntl.F_SETFL, fl | os.O_NONBLOCK)
        except:
            pass

    devices = {mouse1_fd: 'mouse1', mouse2_fd: 'mouse2'}
    FORMAT = 'llHHI'
    EVENT_SIZE = struct.calcsize(FORMAT)

    # EMA states for both modes
    ema_dx = 0.0
    ema_dy = 0.0
    ema_dz = 0.0
    ema_dr = 0.0
    ema_dp = 0.0
    ema_dyaw = 0.0

    # Mode management: start in Cartesian, keep separate saved states
    control_mode = 'cartesian'
    saved_xyz = [cur_x, cur_y, cur_z]
    saved_rpy = [cur_roll, cur_pitch, cur_yaw]
    last_toggle_time = 0.0
    DEBOUNCE_TIME = 0.3  # non-blocking debounce (no rospy.sleep!)

    # Sensitivity scaling (applied to linear + angular)
    sens_mult = 1.0
    SENS_STEP = 1.8     # faster change per input
    SENS_MIN = 0.2
    SENS_MAX = 10.0     # increased max scale

    # Warm-up IK once so first call doesn't stall
    warm = PoseStamped()
    warm.header.frame_id = "base"
    warm.pose.position = Point(cur_x, cur_y, cur_z)
    warm.pose.orientation = Quaternion(cur_qx, cur_qy, cur_qz, cur_qw)
    solve_ik_for_pose(ik_service, warm, limb, tip_name)

    # Keyboard setup (cbreak + nonblocking)
    old_tty = _stdin_set_cbreak()

    last_joints = None
    rate = rospy.Rate(CONTROL_RATE)
    print("Press ctrl-c to exit")

    try:
        while not rospy.is_shutdown():
            dx1 = dy1 = dx2 = dy2 = 0
            # also listen to stdin for 'j'/'k'/'r'
            rlist = [mouse1_fd, mouse2_fd, sys.stdin.fileno()]
            r, _, _ = select(rlist, [], [], 0)

            for fd in r:
                if fd == sys.stdin.fileno():
                    try:
                        ch = sys.stdin.read(1)
                    except:
                        ch = ''
                    if ch:
                        if ch == 'j':
                            old = float(sens_mult)
                            sens_mult = float(sens_mult) * float(SENS_STEP)
                            if sens_mult > SENS_MAX: sens_mult = SENS_MAX
                            sys.stdout.write("[SENS] multiplier increased: %.3f -> %.3f\n" % (old, sens_mult)); sys.stdout.flush()
                        elif ch == 'k':
                            old = float(sens_mult)
                            sens_mult = float(sens_mult) / float(SENS_STEP)
                            if sens_mult < SENS_MIN: sens_mult = SENS_MIN
                            sys.stdout.write("[SENS] multiplier decreased: %.3f -> %.3f\n" % (old, sens_mult)); sys.stdout.flush()
                        elif ch == 'r':
                            # Return ENTIRE arm to startup joint configuration
                            try:
                                limb.move_to_joint_positions(start_joints, timeout=10.0)
                                # After success, refresh current state (xyz/rpy) from endpoint
                                ep2 = limb.endpoint_pose()
                                cur_x = ep2['position'].x
                                cur_y = ep2['position'].y
                                cur_z = ep2['position'].z
                                cur_qx = ep2['orientation'].x
                                cur_qy = ep2['orientation'].y
                                cur_qz = ep2['orientation'].z
                                cur_qw = ep2['orientation'].w
                                cur_roll, cur_pitch, cur_yaw = euler_from_quaternion([cur_qx, cur_qy, cur_qz, cur_qw])
                                saved_xyz = [cur_x, cur_y, cur_z]
                                saved_rpy = [cur_roll, cur_pitch, cur_yaw]
                                sys.stdout.write("[RESET] Returned to startup joint configuration.\n"); sys.stdout.flush()
                            except Exception as e:
                                sys.stdout.write("[RESET] Failed to return to start: %s\n" % str(e)); sys.stdout.flush()
                    continue

                # ---- Drain all pending mouse events from this fd (non-blocking) ----
                which = devices.get(fd)
                while True:
                    try:
                        data = os.read(fd, EVENT_SIZE)
                    except OSError:
                        break  # no more data for this fd
                    if not data or len(data) < EVENT_SIZE:
                        break
                    _, _, ev_type, code, value = struct.unpack(FORMAT, data)
                    signed_val = value
                    if signed_val > 0x7FFFFFFF:
                        signed_val = signed_val - 0x100000000

                    if ev_type == 2:  # relative motion
                        if code == 0:
                            if which == 'mouse1': dx1 += signed_val
                            elif which == 'mouse2': dx2 += signed_val
                        elif code == 1:
                            if which == 'mouse1': dy1 += signed_val
                            elif which == 'mouse2': dy2 += signed_val

                    elif ev_type == 1 and value == 1:  # key/button press only (ignore release/repeat)
                        # Handle button immediately (no debounce on sensitivity to avoid lag)
                        # mouse2 button 1 (left / 272) -> gripper toggle
                        if code == 272 and which == 'mouse2':
                            if gripperClosed: gripper.open()
                            else: gripper.close()
                            gripperClosed = not gripperClosed

                        # mouse2 button 2 (right / 273) -> toggle orientation/cartesian (kept debounced)
                        elif code == 273 and which == 'mouse2':
                            now = rospy.get_time()
                            if (now - last_toggle_time) > DEBOUNCE_TIME:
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
                                last_toggle_time = now

                        # mouse1 scalability:
                        # button 1 (left / 272) -> increase sensitivity
                        elif code == 272 and which == 'mouse1':
                            old = float(sens_mult)
                            sens_mult = float(sens_mult) * float(SENS_STEP)
                            if sens_mult > SENS_MAX: sens_mult = SENS_MAX
                            sys.stdout.write("[SENS] multiplier increased: %.3f -> %.3f\n" % (old, sens_mult)); sys.stdout.flush()

                        # button 2 (right / 273) -> decrease sensitivity
                        elif code == 273 and which == 'mouse1':
                            old = float(sens_mult)
                            sens_mult = float(sens_mult) / float(SENS_STEP)
                            if sens_mult < SENS_MIN: sens_mult = SENS_MIN
                            sys.stdout.write("[SENS] multiplier decreased: %.3f -> %.3f\n" % (old, sens_mult)); sys.stdout.flush()

            # Deadband
            dx1 = deadband(dx1); dy1 = deadband(dy1)
            dx2 = deadband(dx2); dy2 = deadband(dy2)

            # Effective scales with sensitivity multiplier
            eff_cart_xy = cartesian_scale_xy * sens_mult
            eff_cart_z  = cartesian_scale_z  * sens_mult
            eff_ang     = angular_scale      * sens_mult

            # Compute targets depending on mode
            if control_mode == 'cartesian':
                raw_dx = dy1 * eff_cart_xy
                raw_dy = dx1 * eff_cart_xy
                raw_dz = -dy2 * eff_cart_z

                ema_dx = (1 - ALPHA) * ema_dx + ALPHA * raw_dx
                ema_dy = (1 - ALPHA) * ema_dy + ALPHA * raw_dy
                ema_dz = (1 - ALPHA) * ema_dz + ALPHA * raw_dz

                delta_x = clamp(ema_dx, -MAX_DPOS, MAX_DPOS)
                delta_y = clamp(ema_dy, -MAX_DPOS, MAX_DPOS)
                delta_z = clamp(ema_dz, -MAX_DPOS, MAX_DPOS)

                target_x = clamp(cur_x + delta_x, X_MIN, X_MAX)
                target_y = clamp(cur_y + delta_y, Y_MIN, Y_MAX)
                z_floor = max(Z_MIN, TABLE_Z + SAFE_MARGIN)
                target_z = clamp(cur_z + delta_z, z_floor, Z_MAX)

                target_roll, target_pitch, target_yaw = cur_roll, cur_pitch, cur_yaw

                if delta_x == 0 and delta_y == 0 and delta_z == 0:
                    rate.sleep(); continue

            else:
                raw_dr   = dy1 * eff_ang
                raw_dp   = dx1 * eff_ang
                raw_dyaw = -dy2 * eff_ang

                ema_dr   = (1 - ALPHA) * ema_dr + ALPHA * raw_dr
                ema_dp   = (1 - ALPHA) * ema_dp + ALPHA * raw_dp
                ema_dyaw = (1 - ALPHA) * ema_dyaw + ALPHA * raw_dyaw

                delta_r   = clamp(ema_dr,   -MAX_DANGLE, MAX_DANGLE)
                delta_p   = clamp(ema_dp,   -MAX_DANGLE, MAX_DANGLE)
                delta_yaw = clamp(ema_dyaw, -MAX_DANGLE, MAX_DANGLE)

                target_roll  = clamp(cur_roll  + delta_r,   ROLL_MIN,  ROLL_MAX)
                target_pitch = clamp(cur_pitch + delta_p,   PITCH_MIN, PITCH_MAX)
                target_yaw   = clamp(cur_yaw   + delta_yaw, YAW_MIN,   YAW_MAX)

                target_x, target_y, target_z = cur_x, cur_y, cur_z

                if delta_r == 0 and delta_p == 0 and delta_yaw == 0:
                    rate.sleep(); continue

            # Compose target orientation quaternion
            tgt_qx, tgt_qy, tgt_qz, tgt_qw = quaternion_from_euler(target_roll, target_pitch, target_yaw)

            # Build desired pose message (also publish to RViz)
            pose = PoseStamped()
            pose.header.stamp = rospy.Time.now()
            pose.header.frame_id = "base"
            pose.pose.position = Point(target_x, target_y, target_z)
            pose.pose.orientation = Quaternion(tgt_qx, tgt_qy, tgt_qz, tgt_qw)

            # --- RViz visualization outputs ---
            desired_pose_pub.publish(pose)
            marker = make_target_marker("base", target_x, target_y, target_z)
            target_marker_pub.publish(marker)

            # Compute IK and move
            joints = solve_ik_for_pose(ik_service, pose, limb, tip_name)
            if joints:
                limb.set_joint_positions(joints)
                cur_x, cur_y, cur_z = target_x, target_y, target_z
                cur_roll, cur_pitch, cur_yaw = target_roll, target_pitch, target_yaw
            elif last_joints:
                limb.set_joint_positions(last_joints)

            last_joints = joints if joints else last_joints
            rate.sleep()
    finally:
        _stdin_restore(old_tty)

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
