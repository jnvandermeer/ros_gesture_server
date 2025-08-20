# motor/policy/no_op_policy.py
from .base import BasePolicy, PolicyDecision

class NoOpPolicy(BasePolicy):
    """Does nothing. Useful as a placeholder."""
    def before_step(self, step_idx, step):
        pass

    def tick(self, **kwargs) -> PolicyDecision:
        return PolicyDecision()  # NOOP