# Curiosity vision contract • curiosity.cube.v1

This offline interface accepts **one stationary 24 mm cube** per request.
It wraps the existing goals.Detection record. vision_input.decode returns
a placement and optional yaw. It neither connects to a Pi nor controls
servos. The other simulated shapes are research cases outside v1.

**Calibration goal for the first cube trials** is 1 mm radial XY error
and 5° yaw error together. This is a simulation design target, not a
measured camera specification. Validate against independent reference
points and report error distributions by workspace region. The decoder
cannot infer actual error from one message. See the [study](PHASE2_REPORT.md).

## Base coordinates

Use a right-handed arm_base frame. Its origin is the SO-101 model's base
body origin at table height, not the rotating shoulder pivot. +X points
forward into the workspace, +Y points left when facing +X with +Z up.
+Z points away from the tabletop. The plane is z = 0 m. The physical
base-to-table transform and camera mount still require calibration.

An overhead pixel (u,v) needs camera calibration. Undistort the pixel,
form a ray with inverse intrinsics, rotate it to the base frame and
intersect it with the known feature plane. For camera origin t and ray d
in base coordinates the intersection is t + d (z_plane − t_z)/d_z.
Reject near-parallel rays and intersections behind the camera. A top-face
feature lies at 0.024 m for this cube. Send the center at 0.012 m.
A bounding-box midpoint can differ from the top-face center. Never
substitute image pixels or an unknown trash height for metric coordinates.

## Request

~~~json
{
  "schema": "curiosity.cube.v1",
  "request_id": "example-0001",
  "frame": "arm_base",
  "calibration_id": "example-mount-v1",
  "captured_s": 120.040,
  "center_m": [0.230, -0.040, 0.012],
  "yaw_deg": 347.0
}
~~~

All fields except yaw_deg are required. Use JSON numbers, finite meters,
seconds and degrees. request_id is a unique nonempty string for correlation.
The caller must deduplicate request IDs and process only one latched target
at a time. calibration_id must match an independently configured identifier
for this camera, lens calibration and mount pose. A moved mount invalidates it.

captured_s is exposure time in the receiver's monotonic seconds. Translate
clock domains before sending. Include synchronization uncertainty in the
freshness budget. Do not substitute arrival time or compare independent
uptime clocks. The decoder accepts ages from 0 through 0.100 s. Missing
frames may reuse a still-fresh detection before latching. Otherwise abstain.
There is no refresh during the simulated pickup.

yaw_deg is the counterclockwise angle of a horizontal face normal from +X
toward +Y viewed from above, in [0,360). A square has equivalent normals
every 90 degrees. The planner folds to [-45,45). Omit yaw or send null
when unknown. The fallback uses the original world-aligned controller.
An axis-aligned YOLO box alone does not determine yaw. Estimate it from
corners, segmentation or an oriented detector in calibrated base coordinates.
Optional extra metadata such as confidence and covariance is ignored by v1.

## Admission and outcomes

Reject missing or invalid fields, mismatched calibration or frame, future
or stale samples, x outside [0.140,0.330] m, |y| > 0.095 m or z differing
from 0.012 m by more than 1e-8 m. Project onto the known cube center plane
upstream. The inherited IK screen checks approach, grasp and lift at offsets
+70, +10 and +90 mm. Grasp tolerance is 1 mm and 3 degrees downward error.
Transit tolerances are 5 mm and 9 degrees. This screen does not certify
wrist yaw, collision clearance, the entire path or hardware safety.

~~~python
from vision_input import decode
from goals import TableEnv
env = TableEnv()
placement, yaw = decode(message, now=120.080, expected_id="example-mount-v1", ik=env.ik)
env.close()
~~~

The following are proposed response examples for a future application.
No transport or hardware result verification is implemented.

~~~json
{"request_id":"example-0001","status":"success","source":"simulation","elapsed_s":4.46,"reason":"held"}
~~~
~~~json
{"request_id":"example-0002","status":"failed","source":"simulation","elapsed_s":6.0,"reason":"one_pad_only"}
~~~
~~~json
{"request_id":"example-0003","status":"rejected","source":"validator","elapsed_s":null,"reason":"stale"}
~~~

A rejection means no attempt. Other reasons include missing, workspace and
ik_rejected. Attempt failures include tracking_guard, dropped, no_pad,
one_pad_only and bilateral_no_hold. Simulation success requires both pads
carrying force, no other support and 30 mm lift continuously for 0.5 s.
Those labels use privileged scoring data. A future physical system must
return unverified until an independent sensor or camera confirms pickup.
A completed motion sequence is insufficient.
