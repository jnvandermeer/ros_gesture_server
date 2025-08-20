# control/cognition/cognitive_controller.py

import rospy

class CognitiveController:
    """
    Placeholder cognitive controller.
    Intended to monitor feedback and decide on policy or gesture switching.
    Currently does nothing.
    """

    def __init__(self, gesture_service_name='/execute_gesture'):
        rospy.loginfo("[CognitiveController] Initialized (placeholder)")
        self.service_name = gesture_service_name
        self.state = {}

    def run(self):
        """
        Main loop (not active yet).
        """
        rospy.loginfo("[CognitiveController] run() called — no logic yet.")
        # Placeholder: no loop, no feedback monitoring

    def monitor_and_decide(self):
        """
        Stub for future decision logic.
        """
        pass

    def call_gesture(self, keyword, policy_name='default_policy'):
        """
        Stub to issue gesture service calls.
        """
        rospy.loginfo(f"[CognitiveController] call_gesture('{keyword}', policy='{policy_name}') — not implemented.")

