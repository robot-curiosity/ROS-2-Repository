# Frozen feedback baseline: bounded uncertainty screen

Decision: retain **so101-fixed-placement-feedback-v1.0**, with residual disabled.
All **100/100** development episodes succeeded: **5/5 in every one of 20 conditions**.
There is no demonstrated pickup gap for residual learning. No SAC/BC updates or
30-minute pilot were launched. This does not prove that residual RL can never
help; it is currently unnecessary for the tested task and interface.

Hardware-access hold remains active: no SSH, servo reads, torque changes or motion.
Lower-surface curriculum remains unstarted. No hardware validation is claimed.

## Freeze, protocol and separation

Original run `runs/fixed-feedback-baseline-20261210/` is unchanged. Every original
file is SHA256 indexed in this run's `baseline-frozen-index.json`, and all hashes
were verified after evaluation. Frozen controller/simulation sources and prior
results/configs are copied into `frozen/`; new sources are copied into `source/`.
Original BC model is also unchanged, SHA256
`b63ce06066423e4c92586f012d051e82e3c3eb4024949c3c5a0eaba83cf04591`.
The selected feedback controller is a separate architecture, not an overwritten BC.

`protocol.json` was saved before the first outcome. Screen ran Dec 10, 2026,
**7:06:08-7:07:26 PM Pacific**, inside its new 7:26:08 PM cap. No expired deadline
was reused. Each condition used identical five development starts: nominal,
joint 0 +/-0.01 rad, joint 1 +/-0.01 rad, same reset seed 10000. These starts are
previously inspected development cases, not fresh tests. Different seeds would
not make this deterministic task fresh. Explicit reserved validation and fresh
parameter/start combinations were prepared but **never executed**, because the
pilot gate failed. There is no training split consumption or learner replay.

A pickup gap required at least two failures among a condition's five starts.
Had it appeared, all six constant-axis bounded-residual strategies would be
compared on all five starts of that condition, and checked on nominal-condition
starts before eligibility for a <=30-minute pilot. That gate was never reached.
No bound probes were necessary or run in this screen. All tested conditions,
including their successes, follow; none were omitted.

## Complete condition results

Axis errors below are peak absolute **software Cartesian target minus encoder-FK
TCP**, in mm, measured before control proposals and maximized across all five
starts. They are tracking transients, not final positioning error or object error.
Full XYZ errors and phase/reference errors are in each per-episode JSON trace.

| Condition | Pickup | Approach peak XYZ (mm) | Descent peak XYZ (mm) |
|---|---:|---|---|
| nominal | 5/5 | 3.349, 0.423, 4.688 | 0.737, 0.003, 2.713 |
| delay-20ms | 5/5 | 3.976, 2.106, 6.696 | 0.749, 0.003, 5.864 |
| delay-40ms | 5/5 | 3.740, 2.106, 10.675 | 0.747, 0.003, 9.864 |
| delay-60ms | 5/5 | 3.750, 2.106, 14.381 | 0.747, 0.003, 13.864 |
| arm-gain-0.8 | 5/5 | 3.184, 0.383, 4.140 | 0.735, 0.002, 2.647 |
| arm-gain-0.6 | 5/5 | 2.708, 0.337, 3.554 | 0.692, 0.002, 2.429 |
| arm-gain-1.2 | 5/5 | 3.610, 0.443, 4.966 | 0.743, 0.008, 2.808 |
| gripper-gain-0.8 | 5/5 | 3.349, 0.423, 4.688 | 0.737, 0.003, 2.713 |
| gripper-gain-1.2 | 5/5 | 3.349, 0.423, 4.688 | 0.737, 0.003, 2.713 |
| mass-20g | 5/5 | 3.349, 0.423, 4.688 | 0.737, 0.002, 2.713 |
| mass-30g | 5/5 | 3.349, 0.423, 4.688 | 0.737, 0.004, 2.713 |
| mass-35g | 5/5 | 3.349, 0.423, 4.688 | 0.737, 0.005, 2.713 |
| friction-1.0 | 5/5 | 3.349, 0.423, 4.688 | 0.737, 0.003, 2.713 |
| friction-0.8 | 5/5 | 3.349, 0.423, 4.688 | 0.737, 0.002, 2.713 |
| friction-0.6 | 5/5 | 3.349, 0.423, 4.688 | 0.737, 0.002, 2.713 |
| load-j1--0.001rad | 5/5 | 2.655, 0.424, 4.236 | 0.684, 0.009, 2.531 |
| load-j1-+0.001rad | 5/5 | 5.044, 0.423, 4.879 | 0.792, 0.002, 2.896 |
| load-j2--0.001rad | 5/5 | 2.598, 0.424, 4.215 | 0.571, 0.057, 2.573 |
| load-j2-+0.001rad | 5/5 | 5.110, 0.423, 5.212 | 0.897, 0.003, 2.853 |
| mild-combination | 5/5 | 3.583, 2.105, 10.636 | 0.735, 0.003, 9.808 |

Latency is **actuator position-setpoint transport** (0/20/40/60 ms), implemented
as a FIFO initialized with reset hold commands. Current encoders, accepted host
Cartesian target and latest transmitted joint/gripper commands remain current;
only the plant receives old setpoints. This is not sensor latency. Host command
ramp limits apply to successive host commands, not delayed applied commands.
No latency/plant parameter or queue history is added to the actor contract.

Arm gains: nominal kp=998.22, kv=2.731 per joint; factors 0.6/0.8/1.2 scale kp and
sqrt(factor) scales kv. Gripper nominal kp=80, kv=1; factors 0.8/1.2 use the same
rule. All original actuator force/command limits remain unchanged (gripper +/-0.4
Nm). Mass 20/30/35g scales body mass AND inertia from nominal25g; dimensions stay
24mm. Sliding friction 1.0/0.8/0.6 is set on object and BOTH finger pads, with
nominal1.2. Other friction components unchanged; table remains1.0, so table contacts
are not claimed to have the same reduced friction. Constant load conditions add
+/-0.99822 Nm on joint index1 or2, equivalent to +/-0.001rad equilibrium setpoint
bias under nominal unsaturated kp. They are not encoder/calibration biases or
measured real-arm loads. The combination is 40ms delay, arm gain0.8, mass30g,
object/pad friction1.0. These are declared sensitivity tests, not a calibrated
model of real hardware uncertainty. Parameters are fixed for each entire episode,
including reset settling; they do not silently change midway.

## Residual plausibility and decision

Residual remains an absolute waypoint offset with **Euclidean norm <=0.5mm** and
**Euclidean slew <=0.1mm per20ms**, gripper controlled by baseline only. Bounds,
tracking guards, references and success criteria are unchanged. Zero residual
is used in all100 episodes. A whole-episode unit comparison establishes exact
nominal observations, physics, reward and termination against the frozen path.
The prepared zero-residual actor remains preserved; no incompatible checkpoint,
optimizer, critic, normalization state or replay was loaded into training.

The largest delay produces approximately13.864mm descent Z tracking transients
versus2.713mm nominal. A0.5mm waypoint offset cannot directly cancel a13.864mm
instantaneous lag. Smaller steady tracking biases might lie within the bound,
but none caused failed pickup, so there is no demonstrated pickup improvement
to learn. These magnitudes do not prove all dynamic residual policies ineffective.
We did not increase uncertainty until something failed, enlarge the residual,
change grasp timing, or substitute a reward gain for physical success.

## Task distribution and scoring

Declared initial object center **(0.25,0,0.012)m**, fixed XY, no placement jitter,
no rotation randomization, fixed24mm cube and table at z=0. No hidden object
displacement is injected. Actual initial settled height varies slightly due to
contact/mass settling and is used only for scoring, never controller input.
Object movement after contact is real simulated dynamics and logged; the actor
is not given live object pose/contact/support/hold state and cannot certify
slip or grasp retention from those absent measurements. Sensor/FK observations,
controller targets and declared phase reference remain the same35-input contract.
Object mass/friction, gains, delays and loads are the only newly varied properties.

Success is unchanged: >=3cm lift relative to initial supported height, >=0.5s
continuous bilateral positive finger force, no external support. The exact same
physics-sampled success tracker and bounded V2 reward are used. All100 episodes
terminated as success, no guard aborts/timeouts. Per-step reward components,
object pose, finger contact count, hold duration and termination are retained in
per-episode JSON. This remains a narrow fixed-location simulation task and is not
evidence of broad grasping, unknown-placement recovery or physical readiness.

Actual initial settled object range: [0.25, 0.0, 0.011904671645836761] to [0.25, 0.0, 0.01190575358997865] m.
Minimum terminal lift 0.076394m; minimum continuous hold 0.500000s.
Episode duration 4.448-4.508s simulated.

## Verification and next decision

`pytest -q`: **90 passed**. New tests establish nominal whole-episode equivalence,
delayed applied versus current host commands, real parameter changes, fixed XY,
unchanged35-input/3-action contract and residual bounds, and no object/hold input
leak. Independent code review found no blocker. Prior videos/results remain
preserved in the original baseline run; this screen's100 full traces are separate.

Recommended architecture remains the frozen explicit waypoint feedback controller
with measured-joint FK/IK, position servos and guards; residual slot disabled.
Stop learning now. Reconsider a residual pilot only after a separately declared,
observation-compatible uncertainty family produces a repeatable pickup gap that
bounded corrections demonstrably improve while preserving nominal pickup. Do not
start lower-surface work or physical checks without separate authorization.
