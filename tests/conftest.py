# tests/conftest.py
# Auto-loaded by pytest before collecting tests in this dir.
import sys, pathlib, types, time

# 1) Ensure repo root is on sys.path so `import control` works
ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

# 2) Provide a minimal rospy stub so modules import cleanly without ROS
class _FakeRate:
    def __init__(self, hz): self.period = 1.0/float(hz)
    def sleep(self): time.sleep(self.period/10.0)

rospy_stub = types.SimpleNamespace(
    Rate=lambda hz: _FakeRate(hz),
    loginfo=lambda *a, **k: None,
    logwarn=lambda *a, **k: None,
    loginfo_throttle=lambda *a, **k: None,
)

# Make the stub available to any imports during test collection
sys.modules.setdefault("rospy", rospy_stub)

# (Optional) If some tests need other ROS stubs, add them here similarly.
