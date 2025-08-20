# control/feedback/hand.py
from typing import Dict, Any, Optional, List
from .base import BaseFeedback
from .joints import JointsFeedback
from .ir import IRFeedback

class HandFeedback(BaseFeedback):
    """
    Composes sub-feedback modules (IR, joints, etc.) and returns a single snapshot.
    Extend by adding more modules (e.g., SkinFeedback) and merging here.
    """
    def __init__(self,
                 joints: Optional[JointsFeedback] = None,
                 ir: Optional[IRFeedback] = None):
        super().__init__()
        self.joints_fb = joints or JointsFeedback()
        self.ir_fb = ir or IRFeedback()

    def start(self):
        self.joints_fb.start()
        self.ir_fb.start()

    def stop(self):
        self.joints_fb.stop()
        self.ir_fb.stop()

    def snapshot(self) -> Dict[str, Any]:
        # Merge child snapshots; child snapshots don’t include 'ts' except their own internal
        js = self.joints_fb()
        ir = self.ir_fb()
        # Choose a composite timestamp (latest of children)
        ts = max(js.get("ts", 0.0), ir.get("ts", 0.0))
        merged = {
            "amps": js.get("amps", {}),
            "joints": js.get("joints", {}),
            "ir": ir.get("ir", {}),
            "ts": ts,
        }
        return merged
