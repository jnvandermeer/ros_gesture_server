import os
import json
import rospkg
import rospy

from seed_robotics.msg import JointListSetSpeedPos, JointSetSpeedPos, JointListSetStiffness, SetStiffness


def resolve_gesture_path(filename):
    """
    Resolve a gesture JSON filename to its full path in the gestures directory.
    """
    if not filename.endswith('.json'):
        filename += '.json'

    rospack = rospkg.RosPack()
    pkg_path = rospack.get_path('gesture_control')
    gesture_dir = os.path.join(pkg_path, 'control', 'gestures')
    full_path = os.path.join(gesture_dir, filename)

    if not os.path.exists(full_path):
        raise FileNotFoundError(f"Gesture file not found: {full_path}")

    return full_path


def load_gesture(filename):
    """
    Load gesture JSON and return as Python object.
    """
    path = resolve_gesture_path(filename)
    with open(path, 'r') as f:
        return json.load(f)


def send_hand_pose(pub_pos_speed, pub_stiffness, pose_dict):
    """
    Publishes speed/position and stiffness values for all joints in a dict-of-dict pose.

    pose_dict should be like:
        {
            "joint_name": {
                "position": 123,
                "speed": 10,
                "stiffness": 5
            },
            ...
        }
    """
    if pose_dict is None:
        rospy.logwarn("[GestureUtils] Received None as pose_dict — skipping send.")
        return

    names = []
    positions = []
    speeds = []
    stiffnesses = []

    for joint_name, params in pose_dict.items():
        if not isinstance(params, dict):
            rospy.logwarn(f"[GestureUtils] Invalid entry for joint '{joint_name}': {params}")
            continue

        names.append(joint_name)
        positions.append(params.get("position", 0.0))
        speeds.append(params.get("speed", 5.0))
        stiffnesses.append(params.get("stiffness", 5.0))

    setSpeedPosMsg(pub_pos_speed, names, positions, speeds)
    setStiffnessMsg(pub_stiffness, names, stiffnesses)

    rospy.loginfo(f"[GestureUtils] Sent pose with {len(names)} joints.")




def setSpeedPosMsg(pub, names, target_positions, target_speeds):
    joint_list = [JointSetSpeedPos(name=n, target_pos=p, target_speed=s)
                  for n, p, s in zip(names, target_positions, target_speeds)]
    message = JointListSetSpeedPos(joints=joint_list)

    try:
        pub.publish(message)
        rospy.loginfo("[GestureUtils] Speed/Position message published.")
    except Exception as e:
        rospy.logerr(f"[GestureUtils] Failed to publish speed/position: {e}")


def setStiffnessMsg(pub, names, stiffness_values):
    joint_list = [SetStiffness(name=n, stiffness=s)
                  for n, s in zip(names, stiffness_values)]
    message = JointListSetStiffness(joints=joint_list)

    try:
        pub.publish(message)
        rospy.loginfo("[GestureUtils] Stiffness message published.")
    except Exception as e:
        rospy.logerr(f"[GestureUtils] Failed to publish stiffness: {e}")

