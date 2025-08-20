# motor/policy/base.py
from dataclasses import dataclass
from enum import Enum, auto
from typing import Dict, Optional, Any

class PolicyAction(Enum):
    NOOP   = auto()
    MODIFY = auto()   # patch current joint_dict
    JUMP   = auto()   # jump to step index
    HOLD   = auto()   # safe_hold() but keep thread alive
    STOP   = auto()   # preempt and exit
    RELOAD = auto()   # runner should reload sequence externally

@dataclass
class PolicyDecision:
    action: PolicyAction = PolicyAction.NOOP
    patch: Optional[Dict[str, float]] = None
    target_idx: Optional[int] = None
    note: str = ""

class BasePolicy:
    def __init__(self):
        self.feedback = None  # a callable/obj you can poll if you want

    def set_feedback(self, feedback: Any) -> None:
        """Inject a feedback provider (may be None)."""
        self.feedback = feedback

    def before_step(self, step_idx: int, step: dict) -> None:
        pass

    def tick(self, *, step_idx: int, joint_dict: Dict[str, float],
             flags: Dict[str, Any], t: float, cycle: int) -> PolicyDecision:
        """Runner calls this each cycle; policy can (optionally) read self.feedback here."""
        return PolicyDecision()
    

def merge_decisions(*decisions: PolicyDecision) -> PolicyDecision:
    """
    Combine multiple decisions. Priority:
    STOP > JUMP > HOLD > RELOAD > MODIFY > NOOP.
    Patches are merged if final action is MODIFY/NOOP.
    """
    prio = {
        PolicyAction.STOP: 5,
        PolicyAction.JUMP: 4,
        PolicyAction.HOLD: 3,
        PolicyAction.RELOAD: 2,
        PolicyAction.MODIFY: 1,
        PolicyAction.NOOP: 0,
    }
    top = PolicyDecision()
    patch: Dict[str, float] = {}

    for d in decisions:
        if d is None:
            continue
        if isinstance(d.patch, dict):
            patch.update(d.patch)
        if prio[d.action] > prio[top.action]:
            top = d

    if (top.action in (PolicyAction.NOOP, PolicyAction.MODIFY)) and patch:
        return PolicyDecision(action=PolicyAction.MODIFY, patch=patch, note=top.note)
    return top
