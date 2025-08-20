# motor/policy/amp_pressure_guard_policy.py
from typing import Dict, Optional, Any, Union
import time
from .base import BasePolicy, PolicyDecision, PolicyAction

class AmpPressureGuardPolicy(BasePolicy):
    """
    Reactive guard that:
      1) Monitors feedback['amps'] and/or feedback['pressure'] per joint.
      2) If any exceeds limit, scales back commanded values and optionally holds for a cooldown.
      3) Rate-limits per-cycle changes to avoid sudden jumps.

    Expected feedback snapshot:
        {
            "amps": {"index_flex": 0.7, "middle_flex": 1.4, ...},        # Amperes
            "pressure": {"index_pad": 12.3, "thumb_pad": 18.1, ...},     # kPa or arbitrary units
            "ts": <float>                                                # optional
        }
    """

    def __init__(self,
                 amp_limit: Optional[Union[float, Dict[str, float]]] = 1.2,
                 pressure_limit: Optional[Union[float, Dict[str, float]]] = None,
                 backoff_scale: float = 0.6,        # multiply command by this on trip
                 cooldown_s: float = 0.4,           # time to hold after a trip
                 clamp_step: float = 0.08,          # max absolute change per cycle (rate limit)
                 joint_min: float = 0.0,            # clamp lower bound of command
                 joint_max: float = 1.0,            # clamp upper bound of command
                 hold_on_trip: bool = True,         # HOLD during cooldown; else keep moving at scaled command
                 stop_on_trip: bool = False):       # hard STOP instead of hold/modify
        super().__init__()
        self.amp_limit = amp_limit
        self.pressure_limit = pressure_limit
        self.backoff_scale = float(backoff_scale)
        self.cooldown_s = float(cooldown_s)
        self.clamp_step = float(clamp_step)
        self.joint_min = float(joint_min)
        self.joint_max = float(joint_max)
        self.hold_on_trip = bool(hold_on_trip)
        self.stop_on_trip = bool(stop_on_trip)

        # internal state
        self._last_cmd: Dict[str, float] = {}
        self._trip_t: Optional[float] = None

    # ---- BasePolicy hooks ----
    def before_step(self, step_idx: int, step: dict) -> None:
        # reset per-step state
        self._trip_t = None
        # seed last_cmd with the step’s initial values (if any)
        self._last_cmd = {k: float(step[k]) for k in step.keys() if _is_number(step[k])}

    def tick(self, *, step_idx: int, joint_dict: Dict[str, float],
             flags: Dict[str, Any], t: float, cycle: int) -> PolicyDecision:

        # 0) External abort fast-path
        if flags.get("abort", False):
            return PolicyDecision(action=PolicyAction.STOP, note="external abort flag")

        # 1) Detect trip condition (policy pulls feedback itself)
        fb = _read_feedback(self.feedback)
        tripped = self._is_tripped(fb, joint_dict)

        # 2) On trip: choose action
        now = time.time()
        if tripped:
            self._trip_t = now
            if self.stop_on_trip:
                return PolicyDecision(action=PolicyAction.STOP, note="safety trip → STOP")

            # Backoff the command immediately
            patch = _scaled_patch(joint_dict, self.backoff_scale)
            patch = _clamp_patch(patch, self.joint_min, self.joint_max)
            patch = self._rate_limit(patch)

            if self.hold_on_trip:
                # Request HOLD (runner safe_hold), but also provide a backoff patch
                return PolicyDecision(action=PolicyAction.HOLD, patch=patch,
                                      note="safety trip → backoff + HOLD")
            else:
                # Keep moving under reduced command
                return PolicyDecision(action=PolicyAction.MODIFY, patch=patch,
                                      note="safety trip → backoff")

        # 3) If recently tripped: cooldown
        if self._trip_t is not None and (now - self._trip_t) < self.cooldown_s:
            # Either hold (no movement), or allow slowly rate-limited progression
            if self.hold_on_trip:
                return PolicyDecision(action=PolicyAction.HOLD, note="cooldown hold")
            # else gently limit changes even without new trip
            patch = self._rate_limit(joint_dict)
            if patch:
                return PolicyDecision(action=PolicyAction.MODIFY, patch=patch, note="cooldown rate-limit")

        # 4) Normal path: optionally apply a global rate-limit for smoothness
        patch = self._rate_limit(joint_dict)
        if patch:
            return PolicyDecision(action=PolicyAction.MODIFY, patch=patch)
        return PolicyDecision()  # NOOP

    # ---- helpers ----
    def _is_tripped(self, fb: Optional[dict], joint_dict: Dict[str, float]) -> bool:
        if not fb or not isinstance(fb, dict):
            return False

        amps = fb.get("amps", {})
        if isinstance(amps, dict) and self.amp_limit is not None:
            for j, a in amps.items():
                limit = _lookup_limit(self.amp_limit, j)
                try:
                    if limit is not None and _is_number(a) and float(a) >= float(limit):
                        return True
                except Exception:
                    continue

        pressure = fb.get("pressure", {})
        if isinstance(pressure, dict) and self.pressure_limit is not None:
            for s, p in pressure.items():
                limit = _lookup_limit(self.pressure_limit, s)
                try:
                    if limit is not None and _is_number(p) and float(p) >= float(limit):
                        return True
                except Exception:
                    continue

        return False

    def _rate_limit(self, desired: Dict[str, float]) -> Dict[str, float]:
        """
        Limit per-cycle change to ±clamp_step, then clamp to [joint_min, joint_max].
        Returns only keys that actually change (a patch/delta).
        """
        patch: Dict[str, float] = {}
        for k, v in desired.items():
            if not _is_number(v):
                continue
            v = float(v)
            last = float(self._last_cmd.get(k, v))
            dv = v - last
            if dv > self.clamp_step:
                new = last + self.clamp_step
            elif dv < -self.clamp_step:
                new = last - self.clamp_step
            else:
                new = v
            # clamp to bounds
            if new < self.joint_min:
                new = self.joint_min
            elif new > self.joint_max:
                new = self.joint_max

            if abs(new - last) > 1e-9:
                patch[k] = new
                self._last_cmd[k] = new
            else:
                self._last_cmd[k] = last
        return patch

# --- utilities ---
def _read_feedback(feedback_obj) -> Optional[dict]:
    """
    Accepts either a callable (returns dict) or an object with .snapshot().
    Returns {} if unavailable or an error occurs.
    """
    try:
        if feedback_obj is None:
            return {}
        if callable(feedback_obj):
            out = feedback_obj()
            return out if isinstance(out, dict) else {}
        if hasattr(feedback_obj, "snapshot"):
            out = feedback_obj.snapshot()
            return out if isinstance(out, dict) else {}
    except Exception:
        pass
    return {}

def _lookup_limit(limit: Union[float, Dict[str, float], None], key: str) -> Optional[float]:
    if limit is None:
        return None
    if isinstance(limit, dict):
        v = limit.get(key, None)
        return float(v) if _is_number(v) else None
    return float(limit)

def _scaled_patch(joint_dict: Dict[str, float], scale: float) -> Dict[str, float]:
    return {k: float(v) * float(scale) for k, v in joint_dict.items() if _is_number(v)}

def _clamp_patch(patch: Dict[str, float], lo: float, hi: float) -> Dict[str, float]:
    out = {}
    for k, v in patch.items():
        vv = float(v)
        if vv < lo: vv = lo
        elif vv > hi: vv = hi
        out[k] = vv
    return out

def _is_number(x: Any) -> bool:
    try:
        float(x)
        return True
    except Exception:
        return False
