#!/usr/bin/env python3

import rospy
import json
from pathlib import Path
import rospkg
import importlib
import inspect

from seed_robotics.msg import AllJoints, AllMainBoards, JointListSetSpeedPos, JointListSetStiffness
from gesture_control.srv import ExecuteGesture, ExecuteGestureResponse
from std_srvs.srv import Trigger, TriggerResponse
from control.runner import GestureRunner
from control.utils import resolve_gesture_path
from control.policy.base import BasePolicy
from control.policy.stacked_policy import StackedPolicy

# === Global Config and State ===
rospack = rospkg.RosPack()
package_path = rospack.get_path('gesture_control')
GESTURE_FOLDER = f'{package_path}/control/gestures'

joint_names = [
    'r_w_rotation',
    'r_w_adduction',
    'r_w_flexion',
    'r_th_adduction',
    'r_th_flexion',
    'r_ix_flexion',
    'r_middle_flexion',
    'r_ring_ltl_flexion'
]

external_flags = {}


# === Dynamic Policy Loader ===
_policy_registry = {}
def load_policies():
    global _policy_registry
    if _policy_registry:
        return
    policy_module = importlib.import_module("control.policy")
    for name, obj in inspect.getmembers(policy_module):
        if inspect.isclass(obj) and issubclass(obj, BasePolicy) and obj is not BasePolicy:
            _policy_registry[name.lower()] = obj

def list_available_policies():
    load_policies()
    return list(_policy_registry.keys())

def list_available_gestures():
    try:
        return sorted([f.stem for f in Path(GESTURE_FOLDER).glob("*.json")])
    except Exception as e:
        rospy.logwarn(f"[Gesture] Could not list gesture files: {e}")
        return []

def get_policy_by_name(name):
    load_policies()
    names = name.strip().lower().split("+") if name else []
    policy_classes = []
    for n in names:
        if n in _policy_registry:
            policy_classes.append(_policy_registry[n])
        else:
            rospy.logwarn(f"[Gesture] Unknown policy '{n}'")
    if not policy_classes:
        # fall back to first available policy if any; otherwise a no-op policy could be used
        if _policy_registry:
            return list(_policy_registry.values())[0]()
        from control.policy.no_op_policy import NoOpPolicy
        return NoOpPolicy()
    if len(policy_classes) == 1:
        return policy_classes[0]()
    else:
        from control.policy.stacked_policy import StackedPolicy
        return StackedPolicy(*[cls() for cls in policy_classes])

# === ONE global runner instance ===
_runner = None

# === Services ===
def handle_execute_gesture(req):
    """
    Enqueue/execute via the single runner.
    No new threads here. No new runner here.
    """
    global _runner
    rospy.loginfo(f"[SERVICE] execute_gesture: keyword={req.keyword}, policy_name={req.policy_name}")
    try:
        gesture_path = resolve_gesture_path(req.keyword.strip().lower())
    except FileNotFoundError as e:
        return ExecuteGestureResponse(success=False, message=str(e))

    # load gesture file once per request
    try:
        with open(gesture_path, 'r') as f:
            sequence = json.load(f)
    except Exception as e:
        return ExecuteGestureResponse(success=False, message=f"Load error: {e}")

    policy = get_policy_by_name(req.policy_name.strip().lower())
    _runner.configure(policy=policy)
    _runner.set_sequence(sequence)

    # This will cooperatively stop any current gesture and start the new one
    ok, msg = _runner.run(external_flags)
    return ExecuteGestureResponse(success=ok, message=msg)

def handle_list_policies(req):
    names = list_available_policies()
    return TriggerResponse(success=True, message=", ".join(names))

def handle_list_gestures(req):
    gestures = list_available_gestures()
    return TriggerResponse(success=True, message=", ".join(gestures))

def handle_stop_gesture(req):
    global _runner
    _runner.stop()  # cooperative cancel, will safe-hold after
    return TriggerResponse(success=True, message="Stopped current gesture.")

# === Node Init ===
def gesture_service_node():
    global pub_pos_speed, pub_stiffness, _runner

    rospy.init_node('gesture_executor')

    pub_pos_speed = rospy.Publisher('R_speed_position', JointListSetSpeedPos, queue_size=10)
    pub_stiffness = rospy.Publisher('R_stiffness', JointListSetStiffness, queue_size=10)

    # Create the ONE runner at startup, in neutral state
    _runner = GestureRunner(
        joint_names=joint_names,
        publisher_pos_speed=pub_pos_speed,
        publisher_stiffness=pub_stiffness,
    )
    _runner.safe_hold()  # neutral/idle on boot

    rospy.Service('execute_gesture', ExecuteGesture, handle_execute_gesture)
    rospy.Service('list_policies', Trigger, handle_list_policies)
    rospy.Service('list_gestures', Trigger, handle_list_gestures)
    rospy.Service('stop_gesture', Trigger, handle_stop_gesture)

    rospy.loginfo(" --> Gesture executor ready.")
    rospy.loginfo(f"Available policies:  {list_available_policies()}")
    rospy.loginfo(f"Available gestures: {list_available_gestures()}")
    rospy.loginfo("Examples:")
    rospy.loginfo("  rosservice call /list_policies")
    rospy.loginfo("  rosservice call /list_gestures")
    rospy.loginfo("  rosservice call /execute_gesture '{keyword: \"wave\", policy_name: \"\"}'")
    rospy.spin()

if __name__ == "__main__":
    gesture_service_node()
