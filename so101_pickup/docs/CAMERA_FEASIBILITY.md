# Camera blind spot and positioning error

_2026-12-23. **Simulation and geometry only: nothing here was measured.** No hardware was used._

## Answer
- **Today the camera sees none of the area the arm can reach.** The gap is at least 8 cm, even counting tilted grasps.
- **One camera can cover both jobs only with the wide lens**, tilted about 55°. That gives up range (1.6 m instead of 2.4 m)
  and makes objects half as large in the detector's image. By the model it reaches about 7 mm, not 5 mm.
- **About 5 mm needs a second, close camera**, no driving between the last look and the grasp, and careful calibration.
  The model gives 5.4 mm RMS, or 4.4 mm with one visual correction. Even then only 60-75 % of grasps are within 5 mm.
- **Fix four software and measurement errors before buying anything.** They are larger than any difference between mounts.

## Inputs
| Input | Value | Status |
|---|---|---|
| Camera | 0.248 m ahead, 0.1575 m right, 0.627 m up, 35° down | CAD, `dev/docs/ROBOT_GEOMETRY.md` |
| Arm base | 0.267 m ahead, shelf 0.2005 m up | CAD; up to 3 cm of doubt |
| Standard lens | **66° horizontal, 41° vertical** | published |
| Wide lens | **102° horizontal, 67° vertical** | published; **not owned, fitted or tested** |
| Arm reach | our kinematics, gripper straight down, tip 15 mm up | calculated |
| Error sizes | see "Assumptions" | mostly assumed |

"Visible" keeps research R3's image margins: 10 % at the bottom, 5 % elsewhere. R3's own code gives the same visible ranges at the
new height, and the same 12 mm blind-drive error.

## 1. What the camera sees and what the arm reaches
![Floor view](../studies/camera_feasibility/floor_view.png)

| Along the centre line, ahead of `base_link` | Nearest | Farthest |
|---|---|---|
| Arm, straight down | 0.34 m (0.36 m usable, clear of the shelf) | 0.53 m |
| Arm, tilted up to 30° | | 0.60 m |
| Camera, with margins | 0.745 m | 2.38 m |
| Camera, to the image edge | 0.68 m | 2.67 m |

**Overlap: 0 %.** Picking at 0.45 m means driving the last 0.30 m blind; at `dev`'s 0.40 m it is 0.35 m.
Our reach ends about 2 cm short of the geometry sheet's 0.555 m, partly because we keep 2° away from the joint limits.

**The stream may be cropped.** The Pi's camera log of 2026-12-06 shows 640x480 taken from the 1536x864 sensor mode, which uses only the
centre two thirds. That leaves about **36° horizontal and 28° vertical**. `dev` assumes 66° x 41°. An object 1.0 m ahead
would then be placed 6 cm too near and 14 cm to the side. `dev` reads a different stream (`tcp://127.0.0.1:8888`), so its mode needs checking.

## 2. Other mounts and lenses
![Tilt and height](../studies/camera_feasibility/tilt_height_sweep.png)

At the current position unless stated. "Can" is a 66 mm width at 1.5 m, in a full image shrunk to 640 pixels wide.

| Setup | Reach visible | Sees out to | Blind drive to 0.45 m | Can |
|---|---|---|---|---|
| Standard 35° (now) | 0 % | 2.38 m | 0.30 m | 23 px |
| Standard 45° | 0 % | 1.51 m | 0.14 m | 23 px |
| Standard 55° | 31 % | 1.10 m | 0.01 m | - |
| Standard 68° | 100 % | 0.79 m | none | - |
| Standard on its side, 50° | 51 % | 2.00 m | none | |
| Wide 50° | 81 % | 2.05 m | none | 12 px |
| **Wide 55°** | **100 %** | **1.64 m** | none | **12 px** |
| Standard 45°, moved back to x = 0 | 100 % | 1.26 m | none | |
| Wide 50°, moved back to x = 0.15 | 100 % | 1.95 m | none | |
| Wide 50°, moved forward to x = 0.35 | 17 % | 2.15 m | 0.04 m | |
| Wide 50°, lowered to 0.45 m | 100 % | 1.54 m | none | |
| Wide 50°, raised to 0.80 m | 56 % | 2.54 m | none | |
| Second camera, low beside the arm (0.30 m ahead, 0.16 m right, 0.40 m up, 60° down, turned 40° inward) | 89 % | 0.76 m | none | - |

- **Moving the camera forward makes the blind spot worse;** moving it back helps, if the frame allows.
- The standard lens needs 63° or more to show 95 % of the reach, and then sees only 0.9 m ahead. The wide lens needs 52°.
- **The arm gets in the way.** With the gripper hovering over the object, it blocks the mast camera's view of about 70 % of
  targets, against 30 % for the low camera. This depends strongly on the assumed arm width: 25-100 % and 5-70 %.
  So a mast camera suits a look before the arm moves, not guidance while it closes.
- A gripper camera avoids that. From 0.20 m up, the wide lens would see all of the reach and the standard lens 66 % from 0.25 m.
  Its accuracy was not modelled, because it depends on the arm's own pose error.

## 3. Can one camera do both jobs?
**By geometry yes, with the wide lens at 52-55°. By accuracy, only to about 7 mm.** Three costs:
- **Detection range:** 12 pixels for a can at 1.5 m is little. `dev` assumes detection at 1.5 m, so test this first.
- **Image use:** the detector can use the shrunken image for searching; grasping needs a full-resolution crop (2304x1296).
- **Focus:** at full resolution the standard lens is sharp from 2.2 m outward at best, so it cannot hold 0.5 m and 2 m together.
  The wide lens holds 0.6 m outward (calculated). Refocusing slightly changes the lens calibration.

## 4. Error budget
![Error sources](../studies/camera_feasibility/error_sources.png)
![Error distribution](../studies/camera_feasibility/error_distribution.png)

| Case | RMS | 90 % within | Share within 5 mm |
|---|---|---|---|
| 1. Today: CAD numbers, blind drive | about 60 mm | 95 mm | 1 % |
| 2. Same mount, everything corrected, blind drive | 8.4 mm | 13 mm | 33 % |
| 3. Standard at 45°, corrected, short drive | 7.0 mm | 11 mm | 44 % |
| 4. One wide camera at 55°, no drive | 7.4 mm | 11 mm | 38 % |
| 5. Second standard camera on the mast at 68°, no drive | 6.0 mm | 9 mm | 53 % |
| 6. Second camera low beside the arm, no drive | 5.4 mm | 8 mm | 60 % |
| 7. Case 6 plus one visual correction | 4.4 mm | 7 mm | 75 % |

**The reported 12 mm covers only odometry and detection noise.** R3 assumed a perfectly calibrated camera and left out
timing, object shape, frame offsets and the arm. With those at today's values, expect several centimetres.

**Trust the order more than the values.** If every random error is half or double the assumption, the totals halve or double.
Cases 7, 6, 5 stay the best three in that order; cases 3 and 4 are too close to separate.

What single errors cost:

| Error | Item at 0.76 m (now) | Item at 0.45 m, 60° tilt |
|---|---|---|
| 1° of camera tilt | 19 mm | 12 mm |
| 1° of camera direction | 9 mm | 4 mm |
| 1 mm of object or floor height | 0.9 mm | 0.4 mm |
| 1 % of focal length | 3 mm | 2 mm |
| Ignoring a can's 33 mm radius | 15 mm | 22 mm |
| Image 0.2 s old at 0.2 m/s | 40 mm | none if stopped |
| 1° at the shoulder or elbow | 5 mm | 5 mm |

**Found in `dev` (read, not run):**
- `behavior_logic._remember_world` pairs each detection with the odometry pose at processing time, not at image capture. While
  driving, the target is stored too far ahead by speed x image age.
- The floor point is the bottom of the detection box, the object's near edge. Nothing adds the radius to reach its centre.

## 5. What about 5 mm would take
1. **No driving after the last look**, so the camera must see the reach.
2. **A close camera**, calibrated on the robot against the arm itself, and recalibrated when it is knocked.
3. **Camera tilt steady to 0.2°.** 0.4° alone uses the whole 5 mm.
4. **The object's centre, not its edge**, with height or radius known to 5 mm. This is the largest remaining error in case 7.
5. **Gripper point agreed** (G or K, 12 mm) and offsets measured to 1.5 mm.
6. **Arm joints right to 0.3°**, with gravity sag corrected. On 2026-12-06 joints settled about 0.9° off.
7. **One look at gripper and object together** before closing, which cancels most of points 2, 3, 5 and 6.

For 90 % of grasps within 5 mm, case 7's errors must shrink by another quarter, and case 2's by 60 %.

**Is 5 mm the right target?** In Bryan's simulation at friction 0.8, 5 mm against 10 mm held 7 against 4 (lying can), 7 against 3
(crushed can), 9 against 3 (bottle) and 4 against 1 (paper ball), each out of 10. The direction is clear, but ten trials per cell
is few. Upright cans and flat wrappers failed almost always even with no aim error, so better aim will not fix those.

## 6. Recommendations, in order
| # | Do | Why | Cost |
|---|---|---|---|
| 1 | Confirm the stream uses the full sensor (2304x1296 mode, 16:9) and measure its field of view | Could shift targets by 15 cm | minutes |
| 2 | Match each detection to the odometry pose at capture time, or stop before the last look | Up to 40 mm | small change, Bryan's code |
| 3 | Measure camera and arm positions, then calibrate on the robot | Largest error today, about 44 mm | an afternoon |
| 4 | Agree the gripper point and aim at the object's centre | 12 mm and 15-22 mm | small |
| 5 | Until a camera is added: tilt to 45° and put the object at 0.45 m, not 0.40 m | Blind drive 0.35 m to 0.14 m; range falls to 1.5 m | bracket |
| 6 | **Add a second standard camera low beside the arm;** keep the current one for driving | Best modelled accuracy, keeps the range | camera, mount, wiring, space check |
| 7 | Add the visual correction before closing | 5.4 mm to 4.4 mm | software, after 6 |
| 8 | Wide lens at 55° **instead of 6**, if only one camera is possible | No blind drive, about 7 mm | camera, new detector check |

Not recommended: one standard camera at 63° or more (sees under 1 m), or moving the camera forward.

**Before buying for 6 or 8:** tape a spare camera at the position, photograph a can at 0.36, 0.45, 0.53, 1.0 and 1.5 m, and check
that the arm, bag hoop and frame do not block it.

## Assumptions and limits
- **Today:** tilt and direction 2°, position 10 mm, detection 11 px of 2304, image age 0.20 s at 0.2 m/s, R3's `nav_bench` odometry,
  12 mm gripper-point offset, joints 1°. Case 1 also assumes the full sensor; a cropped stream would be worse.
- **Corrected:** calibration simulated from 16 floor marks placed to 1.5 mm, mount movement 0.2°, detection 4 px, lens 1.5 px (wide 3 px),
  radius 5 mm, floor height 3 mm, offsets 1.5 mm, joints 0.3°, odometry 1 % and 1° per metre.
- **Visual correction:** assumed to cancel 90 % of calibration error and half of the offset and arm error. This is untested.
- The image age is our own pipeline's figures plus half a control step, not `dev`'s. Joint error comes from two gesture runs.
- Left out: lens distortion (matters most for the wide lens), blur, detector misses, grass, the bag hoop, frame and stowed arm, and whether
  any new mount physically fits. The object is a cylinder lying across the view.

Rerun (about 20 s, needs numpy and matplotlib): `python studies/camera_feasibility/study.py --plots`. All numbers: `results.json` there (written by the rerun, like the PNGs; neither is committed).

Sources: [camera specifications](https://datasheets.raspberrypi.com/camera/sensor-assembly-product-brief.pdf),
[sensor modes](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/media/i2c/imx708.c), `research/camera_gap` and
`research/notes/2026-12-23-contact-stiffness.md` on `research`.
