# control/feedback/base.py
import threading
import time
from typing import Dict, Any, Optional

class BaseFeedback:
    """Thread-safe base class with snapshot helpers."""
    def __init__(self):
        self._lock = threading.Lock()
        self._ts = 0.0

    def _now(self) -> float:
        return time.time()

    def _set_ts(self):
        self._ts = self._now()

    def timestamp(self) -> float:
        return self._ts

    def snapshot(self) -> Dict[str, Any]:
        """Override in subclasses; must be lock-protected."""
        return {}

    def __call__(self) -> Dict[str, Any]:
        return self.snapshot()

    # Optional lifecycle hooks if you want to explicitly start/stop subscribers
    def start(self): pass
    def stop(self): pass
