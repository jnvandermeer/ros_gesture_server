# motor/policy/__init__.py
from .base import (
    BasePolicy,
    PolicyAction,
    PolicyDecision,
    merge_decisions,
)
from .no_op_policy import NoOpPolicy
from .stacked_policy import StackedPolicy

__all__ = [
    "BasePolicy",
    "PolicyAction",
    "PolicyDecision",
    "merge_decisions",
    "NoOpPolicy",
    "StackedPolicy",
]


# we add our new policy as follows:
from .amp_pressure_guard_policy import AmpPressureGuardPolicy
__all__.append("AmpPressureGuardPolicy")