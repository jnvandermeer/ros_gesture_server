import time
import pytest

# Import after conftest has stubbed rospy (if you use conftest)
from control import runner as runner_mod
from control.policy.base import BasePolicy, PolicyDecision, PolicyAction

class DummyModifyPolicy(BasePolicy):
    """
    Fires exactly once after a few cycles, so we know the entry publish already happened.
    """
    def before_step(self, step_idx, step):
        self.fired = False

    def tick(self, *, step_idx, joint_dict, flags, t, cycle) -> PolicyDecision:
        # wait until we've had several loops (ensures initial publish already sent)
        if not self.fired and cycle >= 3 and joint_dict:
            self.fired = True
            first_joint = next(iter(joint_dict))
            return PolicyDecision(
                action=PolicyAction.MODIFY,
                patch={first_joint: 0.3},
                note="modify-once"
            )
        return PolicyDecision()  # NOOP

def test_publish_on_change_only(monkeypatch):
    # Capture publishes by patching send_hand_pose inside the runner module
    published = []
    def _fake_send(_pub_pos_speed, _pub_stiffness, joint_dict):
        published.append(dict(joint_dict))
    monkeypatch.setattr(runner_mod, "send_hand_pose", _fake_send, raising=True)

    # Build runner with publish-on-change behavior (no streaming)
    r = runner_mod.GestureRunner(
        joint_names=["r_ix_flexion"],
        publisher_pos_speed=None,
        publisher_stiffness=None,
        policy=DummyModifyPolicy(),
        rate_hz=100.0,              # plenty of cycles during dwell
        publish_each_cycle=False,   # only publish on entry or real changes
        epsilon=1e-9,
    )

    # One step with generous dwell so the policy can fire mid-step
    r.set_sequence([
        {"r_ix_flexion": 0.6, "condition": {"type": "delay", "value": 0.5, "next": -1}}
    ])

    ok, msg = r.run({})
    assert ok and "Gesture started" in msg

    # Wait for completion
    r._thread.join(timeout=3.0)
    assert not r.is_running(), "Runner did not finish in time"

    # Filter out safe_hold's neutral publish (empty dict)
    non_empty = [c for c in published if c]

    # Expect exactly 2 publishes: entry (0.6) and the modify (0.3)
    assert len(non_empty) == 2, f"Expected 2 publishes, got {len(non_empty)}: {non_empty}"
    assert pytest.approx(non_empty[0]["r_ix_flexion"], rel=0, abs=1e-9) == 0.6
    assert pytest.approx(non_empty[1]["r_ix_flexion"], rel=0, abs=1e-9) == 0.3
