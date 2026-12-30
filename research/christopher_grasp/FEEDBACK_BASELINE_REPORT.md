# Recommended architecture: explicit fixed-placement feedback, bounded residual slot

Use a surveyed fixed-placement waypoint reference, a bounded Cartesian command
tracker, calibrated encoder/FK/IK and joint position servos. Keep the optional
learned correction to a small absolute XYZ waypoint offset; never replace the
whole action controller. Use baseline-only now: all scoped tests already pass,
so no learner is needed to claim this result. Residual training is prepared but
unstarted. SAC and corrective BC remain stopped; the selected BC archive is
unchanged. No hardware access, SSH or physical motion occurred.

This is a deployable MEASUREMENT CONTRACT and a tested simulation controller,
not hardware deployment readiness. This arm's model zeros, gripper conversion,
TCP/base registration and physical limits/timing are still unverified. The
controller cannot be given real packets until those checks pass after explicit
authorization. Calibration IDs are configuration checks, not proof of calibration.

## What makes the original expert work, and every dependency

Original so101_rl/procedural.py uses:

| Dependency | Role | Status |
|---|---|---|
|env.obj[:2]|Current object XY during approach, descent and closure|Privileged exact simulator pose; current camera does not provide this.|
|env.initial_height|Settled initial supported object center Z|Privileged value captured during simulation reset, including penetration/settling.|
|env.cfg.object_x/object_y|Fixed lift reference|Declared task setup, potentially available from a measured fixture.|
|env.target|Accumulated Cartesian command|Software state, not object observation or measured TCP.|
|env.steps,frame_skip,timestep|Phase clock|Simulation-exact clock; hardware analogue is explicit monotonic controller timing.|
|env.cfg.cartesian_step|4mm/action scaling|Declared controller parameter.|
|IK called by env.step|Uses measured joint positions as its initial guess, pinned geometry, joint limits and pinch-frame orientation|Encoder/FK contract is physically possible only after calibration.|
|Position actuators|Track joint targets using simulated position/velocity dynamics|Hardware analogue is servo feedback, whose actual gains/limits/latency remain unvalidated.|
|env.reset|Places cube and arm exactly, initializes target/commands, settles physics|Privileged experiment setup. No physical teleport/reset is available.|
|Termination/evaluation|Stops simulation on exact contact/hold success or failure|Privileged scoring, NOT an input to the expert's action function.|

No reward or contact/hold flag is read directly by the expert action function,
but its live object XY, initial height, perfect reset and evaluation stopping are
important indirect privileges. Calling that original controller fully deployable
would hide information requirements.

The useful control property is explicit negative command-error feedback:
actionXYZ=clip((referenceXYZ-commandXYZ)/0.004,-1,1). Inside the unsaturated region,
the next command reaches its reference in one tick. Outside it, each coordinate's
command error decreases by at most4mm/tick. That is an exact command-tracker
property, not a formal stability proof for the complete nonlinear arm/contact
system. IK is seeded by current joint readings and joint servos close the plant
position loop. FK monitors tracking; there is no extra hidden Cartesian PID.

## New baseline: no live object, contact, support or success inputs

so101_feedback/controller.py imports only NumPy/dataclasses. Its complete Packet
contains timestamp,6 calibrated measured hinge angles(rad),6 commanded setpoints
(rad), accumulated Cartesian target(m), FK-derived TCP(m), and calibration ID.
FKBridge computes TCP from joint angles in separate kinematic scratch data; it
does not read object coordinates, contact state, initial object height or tracker.
No joint velocity is required by baseline control; the residual observation
contract can use a timestamped encoder-difference estimate.

Task constants are DECLARED setup geometry: intended cube center(.250,0,.012)m,
24mm cube on the fixedZ=0 surface. This is not a substituted current-object
measurement. Initial center height is nominal geometric12mm, not the simulator's
settled11.9047mm. References are(.25,0,.082),(.25,0,.022),(.25,0,.102)m.
Clock phases: approach0-.5s, descent.5-1.8s, closure1.8-3.8s, lift3.8-6s.
Gripper opens then closes at1.8s by a declared position target, not detected contact.

Cube motion remains free physics, including contact/lifting. The baseline follows
the intended fixed trajectory; it does not assume or report that the object stays
stationary after contact. It cannot locate a displaced object or detect/recover a
slip. This is closed-loop ROBOT position control, not object-aware grasp feedback.

On hardware, known placement must come from a measured fixture/setup. Raw ticks
must become validated model hinge angles; accepted post-bound command memory
must be retained by the controller. FK must use the same sampled calibrated q and
verified model-to-base/pinch transform. Never fill unknown history/measurements
with zeros or a simulator state. The NumPy controller can fit the Pi's existing
software stack; simulation adapters/MuJoCo are not a physical transport.

Inputs reject nonfinite data, unknown calibration ID, age>100ms/future>20ms,
backward/duplicate encoder samples and faster-than20ms control cadence. Arm
tracking>0.21rad or command-minus-FK TCP>40mm aborts the proposal. These are tested
software guards, not certified physical safety limits. IK/joint-command caps and
gripper mapping remain the original simulation settings. Physical transfer still
needs measured limits, conservative retiming, Pi-local watchdog/cancel and explicit
motion approval. No torque or transport path was added.

The simulation retains the original physical success criterion:>=3cm lift,
continuous>=0.5s bilateral positive finger force, no environmental support.
Only the scorer reads those fields. It ends the absorbing simulation episode;
the controller itself does not know pickup succeeded. A physical program would
need independent observation/operator supervision and must not automatically
declare success. At its6s clock limit it proposes holding, not torque release.

## Results and scope

Artifacts: runs/fixed-feedback-baseline-20261210/.

| Test | Pickups | Interpretation |
|---|---:|---|
|Nominal identical reset repetitions|3/3|Reproducibility, not independent random scenes|
|Existing one-joint+/-0.01rad start probes|12/12|Same inspected development cases where BC scored2/12|
|Fresh coupled6-joint start probes|24/24|New DEVELOPMENT cases, not final/general grasping evidence|
|Injected+/-2mm software-target error,6directions|6/6|Command-memory correction, not external-force/push recovery|

Fresh protocol was frozen before any outcome: seed2026121001,24 coupled offsets
sampled uniformly+/-0.02rad, rejecting requested q outside model joint limits
with10microradian margin. Wrist flex is near its upper limit, so accepted wrist
offsets are one-sided. Actual fresh initial FK TCP ranges:
X[.247708,.254295],Y[-.003943,.004209],Z[.093602,.103919]m; maximum distance from
nominal initial TCP7.29mm. These are small robot-start variations. Object initial
XY remains exactly(.25,0); no object-location/mass/friction/noise/shape variation.

Existing legacy probes are reproduced as originally defined, including their
reset/settling behavior near a wrist limit. New fresh requests are limit-valid.
Command memory now exposes effective actuator-bounded setpoints; raw beyond-limit
reset requests are not represented as accepted hardware commands.

All6 software-target disturbances were corrected to the reference on the next
command tick (residual command error approximately0). Physical joint-start
recovery is demonstrated by the old/fresh pose tests, not by that software-only
disturbance. No formal global stability, unseen object handling or sim-to-real
success is established.

## Prepared residual experiment, separately versioned

so101-fixed-placement-residual-v1.0 uses35 inputs: the V3.1 sensor/controller29
features, with effective bounded command setpoints, plus the declared current
baseline waypoint3 and current applied residual offset3. Baseline waypoint is
software task state, NOT current object pose. Exact scales are in
residual-contract.json. Old actor/replay contracts must not be loaded as this one.

Residual action has3 normalized values. It requests an ABSOLUTE waypoint offset,
not incremental accumulated action. Euclidean offset norm<=0.5mm; Euclidean offset
change<=0.1mm per20ms tick. Gripper remains baseline-only. The original4mm/tick
Cartesian command and joint/IK constraints still apply. No residual can accumulate
an unbounded drift. Invalid residuals fail closed.

Zero residual POLICY FROM RESET(offset0) reproduces baseline actions, qpos,
rewards and termination exactly in all39 nominal/old/fresh cases. Unit tests also
check qvel and command identity. After earlier nonzero corrections, a zero input
slews the offset back to0; it cannot instantly rewind the changed physical path.
That distinction is explicit in the contract.

An untrained fresh35-input/3-output64x64 SAC scaffold has an allzero final mean
head, log_std bias-3, fresh critics/optimizers/empty replay. Its deterministic
actions are exactly zero and it completes the nominal baseline trajectory.
RL/BC update counters are0. It is only a prepared artifact, not an RL result.
Six constant-axis residual tests and8seeded full-range random residual tests
all complete pickup (6/6 and8/8). They are bounded-controller stress diagnostics,
NOT learned residual-RL success or a proof that every possible residual is safe.

Baseline-only counts remain separate. residual-experiment-plan.json proposes at
most500actor steps/10min with evaluation at0,1,10,50,100,250,500, fixed baseline
reference and immediate rejection of degraded nominal pickup/bound violations.
It is NOT launched. Because baseline-only already reaches the ceiling on these
cases, first identify a concrete observable tracking mismatch or more demanding
development case with headroom; do not train simply to claim an RL gain.

## Audit/reproducibility and final decision

The first harness completed39 baseline/zero cases, then stopped on a NumPy array
truth-value error before disturbance tests. A regression test fixed that harness
path. Completed baseline cases were retained, not rerun or used to retune control.
All8697 logged controller actions were recomputed exactly under final guards and
effective-command semantics. Fresh protocol was not regenerated. Remaining
disturbance/residual checks completed with their own environment scoring, no
baseline metric mixing; unfinished episodes are unscored.

87 local tests pass: no privileged input leakage (including after mj_forward),
sensor/cadence validation, exact zero-residual trajectories, effective setpoints,
Euclidean residual bounds, recovery and independent stress scoring. Review issues
were addressed. Exact initial/final source versions, traces, configs, fresh
protocol, videos and figures are retained. Original BC SHA remains
b63ce06066423e4c92586f012d051e82e3c3eb4024949c3c5a0eaba83cf04591.

Recommended architecture is the explicit fixed-placement feedback controller
with the bounded, currently disabled residual slot. No more corrective BC or
full-action SAC now. Before any physical test, calibration/placement validation
and independent grasp evidence remain necessary. The hardware hold and separate
unstarted lower-surface curriculum remain in effect.
