# Curiosity • Optional mask input for offline planning

[The existing cube message and decoder](VISION_INTERFACE.md) are unchanged.
This Python adapter is a separate, local research interface. It imports
NumPy and OpenCV only. It has no camera, network, MuJoCo or motor dependency.
A YOLO bounding box cannot supply the contour. Supply a binary instance
segmentation mask from a segmentation model or an equivalent verified
foreground extraction step.

## Preparing the input

1. Undistort the image using intrinsics for the actual sensor mode. Register
   the camera against the arm base using an independently measured transform.
   The synthetic camera uses a plane 12 mm above the table. Real top faces
   at other heights introduce parallax. Estimate the appropriate projection
   upstream, and verify it with held-out points across the table.
2. Resample one tracked instance using nearest-neighbor interpolation onto
   a 256 by 256 uint8 array of zeros and ones. Pixel [row, column] maps to
   X = (107 + column)/1000 m and Y = (row − 128)/1000 m. Positive rows
   point toward positive base Y. Positive columns point forward along base
   X. This rectified convention may require flipping camera rows.
3. Provide one to five frames, newest first. Times must be strictly
   descending within each burst. Use exposure timestamps mapped to the
   receiver's monotonic clock in seconds. Each frame must be at most 100 ms
   old when admitted and later than any previous outcome. The experiment
   models ages 0, 20, 40, 60 and 80 ms. Verify actual acquisition, clock
   uncertainty and inference delay. The mask planner does not synchronize
   clocks. Reject stale results before using them downstream.
4. Preserve the same unique track and calibration IDs. Do not merge adjacent
   objects. The planner uses the largest external contour, rejects cropped
   or tiny instances and requires a usable newest frame. It cannot detect
   a mislabeled track, changed camera mount or an incorrect segmentation.

~~~python
from phase3.runtime import MaskSession

session = MaskSession("example-track", "example-calibration")
g = session.propose(
    [(12.04, newest_mask), (12.02, older_mask)],
    track="example-track", calibration="example-calibration", now=12.06,
)
# Diagnostics only
xy_m = g.point[:2]
normal_deg = g.yaw
local_width_mm = g.width
~~~

Yaw is the horizontal jaw closing direction measured counterclockwise
from base +X toward +Y in [−90°,90°), equivalent modulo 180°. It is a
grasp direction, distinct from v1's cube yaw. The coordinate is a pinch
reference. It need not be the object centroid. The third component of
g.point is a legacy 12 mm waypoint reference, never an inferred height.
The simulation adds 10 mm at closure. Quality is a relative ranking.
Width is a silhouette estimate and must not be sent as a gripper command.

MaskSession checks XY bounds. A separate controller must check IK, reach,
joint limits, gripper fit, clearance, freshness throughout planning and
the complete return path. Do not dispatch a rejected plan. Discard the
session on tracking loss or calibration change. The masked planning path
does not serialize a cube request for an irregular object.

After a simulated proposal has been executed, pass one fresh end-of-lift
encoder sample to session.observe_jaw(jaw_rad, now=outcome_time). A return
of reobserve means the jaw appears empty and at least one attempt remains.
Only reobserve after the simulated retreat. A return of stop_unverified
ends the session. It never certifies success. Never open a potentially
loaded physical gripper based on this simulated threshold. The test rig
will need independent lift verification, calibrated jaw feedback, a safe
release strategy and a separate motion safety review.

The runtime assumes one stationary object per burst, an unchanged camera,
unobstructed view and sufficient processing time. Run measured Pi benchmarks
before selecting resolution or burst size. If a burst spans movement, discard
it and reacquire. Error shared by all frames survives averaging.
