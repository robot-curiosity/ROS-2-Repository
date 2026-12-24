# Simulation and later hardware shadow interface

This experiment has no serial, ROS motor publisher, Feetech or LeRobot transport.
No exploratory policy action reaches a robot. `shadow.py` only reads and writes local
JSONL files. Its output is **not calibrated motor commands**.

## Model contract

- Upstream: TheRobotStudio/SO-ARM100, revision `141aea7bcac2744d92998e30268c413202a56f96`, `Simulation/SO101/so101_new_calib.xml`. Upstream Apache-2.0 license is preserved under vendor and copied in THIRD_PARTY.
- Order: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper. State and actuator order verified by name at construction. Angles radians; velocities rad/s; distance meters; time seconds; torque N m.
- Limits (rad): pan [-1.919862,1.919862]; lift [-1.745329,1.745329]; elbow [-1.69,1.69]; wrist flex [-1.658063,1.658063]; roll [-2.743847,2.841206]; gripper [-0.174533,1.745329]. IK uses an interior margin; control respects tighter actuator bounds. Gripper policy commands [-0.15,0.9] rad, larger = more open. This is not LeRobot 0-100.
- Model zeros follow the upstream new calibration. They do not establish hardware encoder offsets, servo IDs, signs, gearing or arm mounting pose. IDs 1-6 responding and ID 1 apparently being base rotation are user reports only. The ZIP's saved calibration, poses and macros are not imported.
- World/base: meters, Z up, table top Z=0, nominal workspace X positive in front of arm and Y lateral. Official base/site rotations are retained. Base is fixed at origin, with a visual robot footprint about 0.4 m at full reach; mesh scale is meters, unchanged. Pinch target position starts around [0.25,0,0.10].
- Upstream end effector: `gripperframe`, local gripper position [-0.0079,-0.000218121,-0.0981274]. Task TCP: `pinch`, local [0.0041,-0.000218121,-0.09], quaternion [0.707107,0,0.707107,0]. Its +X is the grasp approach; IK constrains +X downward, roll near zero. Five arm axes cannot provide arbitrary 6D orientation.
- Actions: four floats clipped [-1,1]. XYZ increments are 4 mm per 20 ms policy step, accumulated into a workspace-bounded target. Gripper is absolute `-0.15+(a3+1)*0.525` rad. Arm actuator target changes are capped at 0.05 rad per policy step. IK error is logged; unreachable targets are approximated, not guaranteed valid. This is a simulation control interface, not a validated real-motion planner.

## Physics changes

2 ms implicitfast MuJoCo; gravity [0,0,-9.81]. Official link meshes, inertias,
arm joint dynamics and position actuators retained. Table box, fixed base envelope,
25 g 24 mm cube, task TCP, lights and camera added. Upstream omits base collision;
the added envelope excludes its overlapping adjacent shoulder bearing.
Only fixed and moving jaw collision meshes are replaced with a palm box and two
finger boxes in `scene.py`, because a single convex hull fills the concave jaw
opening. Visual meshes remain original. Proxies approximate the real finger
envelope and friction; they are not a measured rubber/contact model.
Gripper actuator torque cap changed from 3.35 to 0.4 N m, kp from 998.22 to 80,
kv to 1. Other simulator gains are upstream values, not measured 12 V servo gains.
Object/jaw friction 1.2, condim 4, contact solref 0.006 1.
No equality constraints or scripted object motion; free-joint pose is written only
by reset. Success is checked at every physics step: lift >=3 cm, both finger pads
carrying positive contact force, no other supporting geometry, continuously >=0.5 s.

## Observation schema (29 float32 entries)

| Indices | Meaning | Hardware status |
|---|---|---|
| 0-5 | model joint position rad | requires independent encoder calibration/mapping |
| 6-11 | model joint velocity rad/s | requires calibrated samples and filtering |
| 12-14 | object minus pinch XYZ m | privileged; detector pixels alone do not supply metric 3D |
| 15-17 | pinch base XYZ m | model FK, requires calibrated base/joints |
| 18 | object height minus initial supported height m | privileged |
| 19 | continuous valid-hold duration seconds | privileged contact/height derived |
| 20 | supported flag | privileged simulator contact |
| 21 | bilateral finger-contact flag | privileged simulator contact |
| 22 | steps / horizon | policy clock, horizon 300 at 50 Hz |
| 23-25 | object base velocity m/s | privileged |
| 26-28 | commanded target minus pinch XYZ m | controller state |

Normalization is identity (no VecNormalize); metadata records this explicitly.
The policy is compact direct SAC, optionally initialized from procedural
demonstrations and behavioral cloning. Main training also adds an actor imitation
penalty (3 times demonstration action MSE) to SAC's actor gradient. This is a
demonstration-assisted experiment, not a claim of learning from scratch. A pure
SAC pilot degraded its imitation initializer, motivating the explicit penalty.
It does not call the procedural controller
during learned evaluation. The simulator exposes exact state that the NCNN camera
does not supply. It is not deployable to camera-only hardware as-is.

## Shadow path

`python -m so101_rl.shadow --checkpoint <model.zip> --input <measured.jsonl> --output <new-shadow.jsonl>`

Each input must include the fields in `shadow.FIELDS` and
`calibration_verified: true`. The tool rejects incomplete observations without
fabricating privileged values. The future hardware agent must establish joint
ID/sign/offset mappings, camera intrinsics/extrinsics/depth, metric object tracking,
contact/hold sensing, reachable-workspace limits and separate motion guards.
Output includes proposed bounded model joint angles and `transmitted: false`.
Shadow success on supplied state would not validate sim-to-real transfer.

## Reference inspection

arm-sim upstream `a9bef188e0b10a073ad9560cc25a4a7e70d06773` and supplied ZIP
use the same six names and a gripper frame. Their NoArm is kinematic command
copying; its point-to-table/mesh checks are not dynamic grasp validation.
No reference product source was copied into this experiment. ROS-2-Repository
`6a0146885de27bf7d11c2c19fd2a79de5addea0b` contains the NCNN detector with
String detections and future arm-node TODOs. Its ROS/hardware code remains unchanged.
