#!/usr/bin/env python
# test_IK_service_py2.py
# Minimal Sawyer IK test (Python 2 compatible)

import rospy
import intera_interface
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from intera_core_msgs.srv import SolvePositionIK, SolvePositionIKRequest
from tf.transformations import quaternion_from_euler
from sensor_msgs.msg import JointState

def solve_ik_for_pose(pose_stamped, limb_name='right', limb_obj=None, timeout=10.0):
    # Use capitalized limb for this service path (common on Intera)
    ns = "ExternalTools/{}/PositionKinematicsNode/IKService".format(limb_name)
    rospy.loginfo("Waiting for IK service: %s", ns)
    rospy.wait_for_service(ns, timeout=timeout)

    ik_service = rospy.ServiceProxy(ns, SolvePositionIK)
    req = SolvePositionIKRequest()
    req.pose_stamp.append(pose_stamped)
    # Use the confirmed tip link from your TF tree
    req.tip_names.append('right_gripper_tip')

    # Seed with current joint state (helps convergence)
    if limb_obj is not None:
        seed = JointState()
        seed.name = limb_obj.joint_names()
        seed.position = [limb_obj.joint_angle(n) for n in seed.name]
        if hasattr(req, 'seed_angles'):
            req.seed_angles.append(seed)
        elif hasattr(req, 'seeds'):
            req.seeds.append(seed)

    resp = ik_service(req)

    # Handle Intera variants: isValid[] (old) vs result_type[] (new)
    success = False
    if hasattr(resp, "isValid"):
        success = bool(resp.isValid[0])
    elif hasattr(resp, "result_type"):
        # 0 = invalid, nonzero = success
        success = (resp.result_type[0] != 0)

    if success:
        js = resp.joints[0]
        joint_dict = dict(zip(js.name, js.position))
        rospy.loginfo("IK solution found.")
        return joint_dict
    else:
        rospy.logwarn("No valid IK solution for this pose.")
        return None

def main():
    rospy.init_node("test_IK_service_py2")

    limb = intera_interface.Limb('right')
    rs = intera_interface.RobotEnable()
    rs.enable()

    # Read current pose
    ep = limb.endpoint_pose()
    x0 = ep['position'].x
    y0 = ep['position'].y
    z0 = ep['position'].z
    rospy.loginfo("Current pose: X=%.3f  Y=%.3f  Z=%.3f", x0, y0, z0)

    # Target pose: +5 cm in X, same Y/Z, gripper straight down
    qx, qy, qz, qw = quaternion_from_euler(0.0, 1.57079632679, 0.0)  # roll=0, pitch=90deg, yaw=0

    pose = PoseStamped()
    pose.header.frame_id = "base"
    pose.pose.position = Point(x0 + 0.05, y0, z0)
    pose.pose.orientation = Quaternion(qx, qy, qz, qw)

    rospy.loginfo("Requesting IK to X=%.3f  Y=%.3f  Z=%.3f", pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
    joints = solve_ik_for_pose(pose, limb_name='right', limb_obj=limb, timeout=10.0)

    if joints is None:
        rospy.logwarn("Skipping motion (no IK).")
        return

    # Print solution and move
    rospy.loginfo("Joint solution:")
    for name in limb.joint_names():
        if name in joints:
            rospy.loginfo("  %s: %.4f", name, joints[name])

    rospy.loginfo("Moving to target...")
    limb.move_to_joint_positions(joints)
    rospy.loginfo("Done.")

if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
