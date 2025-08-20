# motor/policy/stacked_policy.py
from typing import List, Dict
from .base import (
    BasePolicy, PolicyDecision, merge_decisions
)

class StackedPolicy(BasePolicy):
    def __init__(self, *policies):
        super().__init__()
        self.policies = list(policies)

    def set_feedback(self, feedback):
        self.feedback = feedback
        for p in self.policies:
            p.set_feedback(feedback)