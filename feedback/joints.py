# control/feedback/joints.py
from typing import Dict, Any, Optional, List
import rospy
from sensor_msgs.msg import JointState
from .base import BaseFeedback

class JointsFeedback(BaseFeedback):
    """
    Subscribes to R_Joints and exposes:
      - amps: {joint_name: float}  (from msg.effort by default)
      - joints: {joint_name: float} (optional positions, from msg.position)
    """
    def __init__(self, topic: str = "R_Joints",
                 use_effort_as_amps: bool = True,
                 expose_positions: bool = False,
                 fallback_joint_names: Optional[List[str]] = None):
        super().__init__()
        self.topic = topic
        self.use_effort_as_amps = use_effort_as_amps
        self.expose_positions = expose_positions
        self.fallback_joint_names = fallback_joint_names or []
        self._amps: Dict[str, float] = {}
        self._pos: Dict[str, float] = {}
        self._sub: Optional[rospy.Subscriber] = None

    def start(self):
        if self._sub is None:
            self._sub = rospy.Subscriber(self.topic, JointState, self._cb, queue_size=1)

    def stop(self):
        if self._sub is not None:
            self._sub.unregister()
            self._sub = None

    def _cb(self, msg: JointState):
        names = list(msg.name) if msg.name else list(self.fallback_joint_names)
        with self._lock:
            if self.use_effort_as_amps and msg.effort:
                for i, n in enumerate(names[:len(msg.effort)]):
                    try: self._amps[str(n)] = float(msg.effort[i])
                    except Exception: pass
            if self.expose_positions and msg.position:
                for i, n in enumerate(names[:len(msg.position)]):
                    try: self._pos[str(n)] = float(msg.position[i])
                    except Exception: pass
            self._set_ts()

    def snapshot(self) -> Dict[str, Any]:
        return {
            "amps": dict(self._amps),
            "joints": dict(self._pos) if self.expose_positions else {},
        }
