# control/feedback/ir.py
from typing import Dict, Any, Optional
import rospy
from std_msgs.msg import Float32MultiArray
from .base import BaseFeedback

class IRFeedback(BaseFeedback):
    """
    Subscribes to R_Main_Boards and exposes:
      - ir: {sensor_name: float}
    For Float32MultiArray, map indices → sensor names via ir_index_map.
    If you later switch to a custom message with names[], values[], add another callback.
    """
    def __init__(self, topic: str = "R_Main_Boards", ir_index_map: Optional[Dict[int, str]] = None):
        super().__init__()
        self.topic = topic
        self.ir_index_map = {int(k): str(v) for k, v in (ir_index_map or {}).items()}
        self._ir: Dict[str, float] = {}
        self._sub: Optional[rospy.Subscriber] = None

    def start(self):
        if self._sub is None:
            self._sub = rospy.Subscriber(self.topic, Float32MultiArray, self._cb_multi, queue_size=1)

    def stop(self):
        if self._sub is not None:
            self._sub.unregister()
            self._sub = None

    def _cb_multi(self, msg: Float32MultiArray):
        data = list(msg.data or [])
        with self._lock:
            if self.ir_index_map:
                for i, v in enumerate(data):
                    name = self.ir_index_map.get(i)
                    if name is None: continue
                    try: self._ir[name] = float(v)
                    except Exception: pass
            else:
                # fallback names ir_0, ir_1, ...
                for i, v in enumerate(data):
                    try: self._ir[f"ir_{i}"] = float(v)
                    except Exception: pass
            self._set_ts()

    def snapshot(self) -> Dict[str, Any]:
        return {
            "ir": dict(self._ir)
        }
    
    def __call__(self) -> Dict[str, Any]:
        """Allow the object itself to be called like a function, returning the latest snapshot."""
        return self.snapshot()
    