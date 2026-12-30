# Later task requirement: reach down toward a lower surface

Requirement recorded2026-12-10. This is a future simulation curriculum proposal,
not an active task change or a claim of verified reachability. Current comparison
remains the fixedXY(.25,0),flat-tableZ=0 task. Hardware hold remains active.

The eventual task places the object on a surface below the arm's mounting/support
surface. Actual drop, horizontal reach, platform edge/gap, object size and mounting
frame still need specification before matching real geometry. Do not invent a
camera/object measurement or change encoder zeros to make a lower reach fit.

## Why changing table height alone is insufficient

Current Cartesian target Z clamps to[.01,.23]m. A24mm cube on a surface40mm below
base-table zero requires approximately-18mm pinch Z for the present expert's
grasp goal, below that clamp. Even a20mm drop would request~2mm Z. Existing IK
limits/orientation and collision geometry may impose further constraints.

Current table collider spansX[-.10,.60],Y[-.35,.35] atZ=0. It does not model a
finite upper mounting platform next to a separate lower surface. Reaching below
an unchanged upper collider through the sameXY footprint would be blocked.
Lowering that entire table also fails to describe the actual upper edge/base
support. Use separate upper platform/edge and lower support geometry, with fixed
base frame, in a separately versioned scene. Do not disable collisions or relax
success to obtain reachability.

## Proposed gated progression

0. Improve current BC start-state reliability using successful expert recoveries
   from learner-visited failed starts. Freeze a baseline and predeclare a fresh
   validation start set; current inspected probes remain development data.
1. Build the upper-platform/lower-surface scene from specified dimensions. Before
   learning, sweep candidate targets with IK plus full-link collision/clearance
   checks, bounded command rates and procedural dynamic pickups. Record excluded
   points and margins. IK endpoint feasibility alone does not certify the path.
2. Begin with ONE fixed object location and a proposed10mm drop. Generate new
   demonstrations/rewards in this scene, establish replay and BC pickup, then
   inspect approach/descent/edge clearance and start-state perturbations.
3. Conditional on verified reachable collision-free paths, consider20mm then40mm
   drops. Those values are proposed probes, NOT verified reachable ranges.
   Introduce one geometry change at a time, preserve earlier checkpoints, and
   stop at any failed expert/BC/replay or safety/clearance gate.
4. Only after reliable fixed geometry, test modest horizontal offsets within a
   verified reachable region and held-out combinations of drop/reach/start pose.
   Predeclare fresh validation and final cases; report separately by height and
   offset instead of combining them with original nominal reproducibility.

At every stage keep24mm/25g cube and other dynamics fixed initially. Success stays
>=3cm above initial supported object height,>=0.5s continuous bilateral positive
force, no environmental support. This remains relative lift, not an easier
absolute height threshold for lower objects. Use fresh or correctly regenerated
replay for changed scene/termination/objective semantics; never silently carry
old transitions into a new geometry.

## Observation/task conditioning

V3.1 sees controller/encoder state but no surface-height/task-goal identifier.
If identical initial state could require different depth goals, mixing heights
without a task signal creates another observation ambiguity. Initially use a
separate fixed-geometry policy per stage. A later multi-height actor needs a
separately versioned contract with known, measured surface/task-frame context.
Known setup geometry is not the object's unmeasured post-contact pose. Object
motion/height and contacts still require independent physical measurement for
success supervision; object-aware recovery requires live tracking.

Changing the vertical workspace bounds, frames or task context requires explicit
versioning, physical measurement provenance for later transfer, regenerated
demonstrations and initial BC evaluation before RL. No current comparison code,
controller bounds, observations, scene or checkpoints were altered for this plan.
No hardware access is authorized by this document.
