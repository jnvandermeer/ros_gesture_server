# control/runner.py
import threading
import time
from typing import Dict, Any
import rospy
import pdb
import copy
from typing import Iterable

from control.utils import send_hand_pose
from control.policy.base import PolicyAction, PolicyDecision

class GestureRunner:
    """
    Single executor that owns the hardware.
    Only this class's internal thread publishes motor commands.
    """

    def __init__(self, joint_names, publisher_pos_speed, publisher_stiffness,
                 feedback=None, policy=None, rate_hz: float = 10.0,
                 publish_each_cycle: bool = False,   # set False for "one message per step"
                 epsilon: float = 1e-2):
        self.joint_names = list(joint_names or [])
        self.pub_pos_speed = publisher_pos_speed
        self.pub_stiffness = publisher_stiffness
        self.feedback = feedback          # not used by runner; policies pull themselves
        self.policy = policy

        self._rate_hz = float(rate_hz)
        self._publish_each_cycle = bool(publish_each_cycle)
        self._eps = float(epsilon)

        self._thread = None
        self._stop_event = threading.Event()
        self._idle_event = threading.Event(); self._idle_event.set()

        self._sequence_lock = threading.Lock()
        self._sequence = []
        self._external_flags: Dict[str, Any] = {}

        # publish-on-change bookkeeping
        self._last_sent_cmd: Dict[str, float] = {}
        self._force_publish_next: bool = False
        self._holding: bool = False

    # --- public configuration ---
    def configure(self, policy=None):
        if policy is not None:
            self.policy = policy

    def set_sequence(self, sequence):
        with self._sequence_lock:
            self._sequence = sequence if isinstance(sequence, list) else []
        rospy.loginfo(f"[GestureRunner] Sequence loaded with {len(self._sequence)} steps.")

    # --- lifecycle ---
    def run(self, external_flags):
        if self.is_running():
            rospy.loginfo("[GestureRunner] Preempting current gesture...")
            self.stop(wait=True)

        self._external_flags = dict(external_flags or {})
        self._stop_event.clear()
        self._idle_event.clear()
        self._force_publish_next = True
        self._holding = False

        self._thread = threading.Thread(target=self._run_sequence,
                                        name="gesture-executor", daemon=True)
        self._thread.start()
        return True, "Gesture started."

    def stop(self, wait=True):
        self._stop_event.set()
        if wait and self._thread:
            self._thread.join(timeout=3.0)
        self._thread = None
        self.safe_hold()

    def is_running(self):
        return self._thread is not None and self._thread.is_alive()

    # --- neutral/hold ---
    def safe_hold(self):
        """Put hand in a neutral/open/low-stiffness state."""
        try:
            neutral = {}
            send_hand_pose(self.pub_pos_speed, self.pub_stiffness, neutral)
        except Exception as e:
            rospy.logwarn(f"[GestureRunner] safe_hold exception: {e}")
        finally:
            self._idle_event.set()

    # --- executor ---
    def _run_sequence(self):
        rate = rospy.Rate(self._rate_hz)
        step_idx = 0

        while not self._stop_event.is_set():
            # Load step
            with self._sequence_lock:
                if not (0 <= step_idx < len(self._sequence)):
                    break
                step = self._sequence[step_idx]

            if not isinstance(step, dict):
                rospy.logwarn(f"[GestureRunner] Invalid step at index {step_idx}")
                break

            # Base command for this step
            step_cmd = {j: step[j] for j in self.joint_names if j in step}

            # Inform policy we’re entering this step
            if self.policy is not None and hasattr(self.policy, "before_step"):
                try:
                    self.policy.before_step(step_idx, step)
                except Exception as e:
                    rospy.logwarn(f"[GestureRunner] policy.before_step exception: {e}")

            rospy.loginfo(f"[GestureRunner] Enter step {step_idx}: keys={list(step_cmd.keys())}")
            step_entry_t = time.time()
            cycle = 0
            self._force_publish_next = True     # ensure we publish once on step entry
            self._holding = False               # reset HOLD latch per step

            # Per-step loop
            while not self._stop_event.is_set():
                # Start from base cmd
                cmd = dict(step_cmd)

                # Policy decision
                decision = None
                if self.policy is not None and hasattr(self.policy, "tick"):
                    try:
                        decision = self.policy.tick(
                            step_idx=step_idx,
                            joint_dict=dict(cmd),
                            flags=self._copy_flags(),
                            t=(time.time() - step_entry_t),
                            cycle=cycle,
                        )
                    except Exception as e:
                        rospy.logwarn(f"[GestureRunner] policy.tick exception: {e}")

                # Enact decision
                if isinstance(decision, PolicyDecision):
                    act = decision.action
                    if act == PolicyAction.MODIFY and isinstance(decision.patch, dict):
                        # apply patch (supports nested dicts and dotted keys)
                        _apply_patch(cmd, decision.patch)

                        # decide if effective command changed vs last sent
                        changed = _commands_differ(cmd, self._last_sent_cmd, self._eps)
                        rospy.loginfo_throttle(1.0, f"[GestureRunner] Policy MODIFY (changed={changed})")
                        if changed:
                            self._force_publish_next = True

                    elif act == PolicyAction.HOLD:
                        if not self._holding:
                            rospy.loginfo("[GestureRunner] HOLD entered → safe_hold once")
                            self.safe_hold()
                            self._holding = True
                        cycle += 1
                        rate.sleep()
                        continue

                    elif act == PolicyAction.STOP:
                        self.safe_hold()
                        return

                    elif act == PolicyAction.JUMP:
                        target = int(decision.target_idx) if decision.target_idx is not None else -1
                        rospy.loginfo(f"[GestureRunner] Policy JUMP to {target}")
                        step_idx = target
                        # Next step should publish at entry
                        self._force_publish_next = True
                        break

                    elif act == PolicyAction.RELOAD:
                        # Sequence may be replaced externally; keep going
                        pass
                    # NOOP falls through

                # If we’re currently holding, don’t re-publish neutral every tick
                if self._holding:
                    cycle += 1
                    rate.sleep()
                    continue


                if self._should_publish(cmd):
                    try:
                        send_hand_pose(self.pub_pos_speed, self.pub_stiffness, cmd)
                        self._last_sent_cmd = copy.deepcopy(cmd)
                        self._force_publish_next = False
                        rospy.loginfo_throttle(1.0, "[GestureRunner] Published step command")
                    except Exception as e:
                        rospy.logwarn(f"[GestureRunner] send_hand_pose exception: {e}")

                # Step advancement (non-blocking dwell)
                next_idx = self._evaluate_conditions_nonblocking(
                    step.get("condition", {}),
                    current_idx=step_idx,
                    external_flags=self._copy_flags(),
                    step_entry_t=step_entry_t,
                )

                if next_idx == -1:
                    self.safe_hold()
                    return
                elif next_idx != step_idx:
                    step_idx = next_idx
                    break

                cycle += 1
                rate.sleep()

        # finished or stopped
        self.safe_hold()

    # --- conditions (non-blocking) ---
    def _evaluate_conditions_nonblocking(self, condition, current_idx, external_flags, step_entry_t):
        conditions = condition if isinstance(condition, list) else [condition] if condition else []

        # external flag first
        for cond in conditions:
            if cond.get("type") == "external":
                name = cond.get("name")
                if external_flags.get(name, False):
                    rospy.loginfo(f"[GestureRunner] External '{name}' → step {cond.get('next')}")
                    return int(cond.get("next", -1))

        # delay dwell
        for cond in conditions:
            if cond.get("type") == "delay":
                delay = float(cond.get("value", 0.5))
                elapsed = time.time() - float(step_entry_t)
                if elapsed >= max(0.0, delay):
                    return int(cond.get("next", -1))
                return current_idx  # keep dwelling, keep ticking policy

        # default: stop if nothing valid
        if not conditions:
            rospy.logwarn("[GestureRunner] No condition on step → stopping.")
        else:
            rospy.logwarn("[GestureRunner] No valid condition matched → stopping.")
        return -1

    # --- helpers ---
    def _should_publish(self, cmd: Dict[str, Any]) -> bool:
        if self._publish_each_cycle or self._force_publish_next:
            return True
        return _commands_differ(cmd, self._last_sent_cmd, self._eps)

    def _copy_flags(self):
        try:
            return dict(self._external_flags) if self._external_flags else {}
        except Exception:
            return {}
        


def _apply_patch(cmd: Dict[str, Any], patch: Dict[str, Any]) -> None:
    """
    Mutates cmd with values from patch.
    Supports:
      - top-level joint dict merges: {"r_ix_flexion": {"position": 123}}
      - dotted keys for leaves: {"r_ix_flexion.position": 123}
      - full overwrite if patch value is not a dict
    """
    for k, v in patch.items():
        if "." in k:
            head, tail = k.split(".", 1)
            if head in cmd and isinstance(cmd[head], dict):
                _set_deep(cmd[head], tail, v)
            else:
                # create dict if missing
                cmd[head] = {}
                _set_deep(cmd[head], tail, v)
        else:
            if isinstance(v, dict) and isinstance(cmd.get(k), dict):
                cmd[k].update(v)
            else:
                cmd[k] = v

def _set_deep(d: Dict[str, Any], dotted: str, value: Any) -> None:
    parts = dotted.split(".")
    cur = d
    for p in parts[:-1]:
        if p not in cur or not isinstance(cur[p], dict):
            cur[p] = {}
        cur = cur[p]
    cur[parts[-1]] = value

def _commands_differ(a: Any, b: Any, eps: float) -> bool:
    """
    Deep comparison:
      - dict vs dict: compare keys, then recurse
      - lists/tuples: length + element-wise
      - numbers: abs(a-b) > eps
      - everything else: !=
    """
    # Same object or both None
    if a is b:
        return False

    # Dicts
    if isinstance(a, dict) and isinstance(b, dict):
        if a.keys() != b.keys():
            return True
        for k in a.keys():
            if _commands_differ(a[k], b[k], eps):
                return True
        return False

    # Sequences (but not str/bytes)
    if _is_seq(a) and _is_seq(b):
        if len(a) != len(b):
            return True
        for xa, xb in zip(a, b):
            if _commands_differ(xa, xb, eps):
                return True
        return False

    # Numbers
    if _is_number(a) and _is_number(b):
        try:
            return abs(float(a) - float(b)) > eps
        except Exception:
            # Fall back to direct inequality if casting fails
            return a != b

    # Fallback
    return a != b

def _is_number(x: Any) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool)

def _is_seq(x: Any) -> bool:
    if isinstance(x, (str, bytes, bytearray)):
        return False
    return isinstance(x, Iterable)        
