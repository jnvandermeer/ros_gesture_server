v 1 - just laying down the groundwork, and try to separate things that can be separated
so we can focus on one aspect at a time while building stuff.

Running this requires a working seed_robotics robot hand with the node(s)
all running. I think we can change things in utils.py to eventually try with other
robot hands.



---

## What Works Now

- Gesture execution using JSON step sequences  
- ROS service interface (`ExecuteGesture.srv`)  
- Modular policies (`NoOpPolicy`, `StackedPolicy`)  
- Feedback scaffolding (no active subscriptions yet)  
- Placeholder for cognitive controller and predictive model

---

## Where to Add Code

| Component | Description | Where |
|----------|-------------|-------|
| Add new movement strategies | e.g. a "safe" policy that slows down on error | `control/policy/*.py` |
| Add new sensory modalities | e.g. skin sensors, EMG, EEG | `feedback/*.py` |
| Combine modalities for inference | e.g. compute tactile pressure average | `feedback/base.py` or new utils |
| Meta-control (stop/switch/flee) | Add logic to override gestures | `cognition/cognitive_controller.py` |
| Predictive models | Use Friston-style priors or learned models | `cognition/predictive_model.py` |
| Trigger gestures via ROS | External client sends request | `gesture_node.py` |
| Add new gestures | JSON step-by-step in joint space | `gestures/*.json` |

---

## TODO / Roadmap

- [ ] Add feedback buffering + real subscriptions
- [ ] Create safety logic in `careful_policy.py`
- [ ] Define message types for `stop`, `switch`, etc.
- [ ] Implement cognitive arbitration layer
- [ ] Train a predictive model to anticipate unsafe movement
- [ ] Write unit tests for `runner.py` and policies
- [ ] Integrate with Lab Streaming Layer (LSL) for EEG

---

## Usage

```bash
# Launch ROS node
roslaunch launch/gesture_server.launch

# Call gesture service
rosservice call /execute_gesture "{keyword: 'wave', policy_name: 'no_op_policy'}"

