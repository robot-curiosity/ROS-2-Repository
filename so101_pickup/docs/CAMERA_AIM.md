# From fitted camera to a pickup the detector aims

The short way, on the bench. **Nothing here has been run on the real arm yet**; reach and aim numbers are from simulation.
Run from `so101_pickup/` with `PY=~/robot-arm/.venv/bin/python`. Print [placement_sheet.pdf](placement_sheet.pdf) at 100 percent (US Letter).

Steps 1 to 4 need no arm power. **From step 5 on a person stays at the 12 V switch.** Only a person opens the servo lock and the
`[physical]` gates ([PI_SESSION.md](../../docs/PI_SESSION.md)).

## 1. Fit the camera
- Arm base and litter stand on the **same flat surface** (no book under the arm). Clamp the base.
- Point the camera so all 12 spots of the sheet are in view with room around them. With the camera at its planned place on the robot,
  0.627 m up, that means about **60 degrees down** (chosen by Bryan, Dec 30). At the planned 35 degrees none of the spots is in view.
- Fix everything. If the camera, arm or table moves later, repeat steps 3 and 4.

## 2. Lay the sheet
- Measure the 10 cm line on the print. Off by more than 1 mm: print again without scaling.
- Push the "arm base" edge against the front of the base, centre line on the middle of the base. Tape it down.
- Check: pan axis to the front edge of the base should be 25.8 mm. If not, all "forward" numbers are off by the difference.

## 3. Start the camera and detector
    LENS_POSITION=1.5 scripts/start_camera.sh      # 1 / distance in metres: 1.5 = 0.67 m
    scripts/start_vision.sh                        # then open http://<pi>:8090/

- Keep the same `LENS_POSITION` from now on; focus changes the mapping.
- The arm must be out of the picture, with **one** item in view.

## 4. Calibrate camera to arm
Use one item for all 12 spots: a paper ball of 5 to 7 cm, or an empty can **lying down**. If white paper on the white sheet is not
detected, mark the spots on the table and take the sheet away.

    mv ~/so101-data/calibration/camera_points.jsonl{,.old}     # only if it exists
    $PY scripts/calibrate_camera.py collect

Put the item's middle on spot 1, hands away, type its numbers. Go in order: every third spot is kept back as a check.

| Spot | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Type | 14 9 | 14 -9 | 14 -3 | 24 9 | 24 -9 | 24 3 | 14 3 | 24 -3 | 19 -9 | 19 3 | 19 -3 | 19 9 |

    $PY scripts/calibrate_camera.py fit        # must say validated=True (held-out error 10 mm or less)
    $PY scripts/calibrate_camera.py check      # three new places inside the sheet

Simulated aim error of a good fit is 1 to 7 mm for balls and lying cans. **An upright can or cup is about 20 mm off** with the tilted
camera, because the middle of its box is higher up. Do not use those yet.

## 5. Calibrate the arm (12 V on, motors limp, moved by hand)
    $PY scripts/verify_fk.py collect           # nearly closed jaws on 9 or more spots; type "14 9 0", the last number is height
    $PY scripts/verify_fk.py fit               # must say PASS
    $PY scripts/arm_tool.py gripper-cal

The same sheet works. Do a few spots on top of a block and type its height in cm.

## 6. Settings, then a dry run
In `config/settings.toml`: `object_height_m` = measured height of the item; `jaw_offset_m` = half the measured opening between the open
jaws (0.045 until measured). Put the item **16 to 21 cm forward, at most 8 cm to the side**: that is what the arm reached in simulation
with the wrist straight or turned a quarter.

    $PY scripts/pickup.py --deposit 16 -10 4        # dry run: the arm does not move, must say PLAN OK

## 7. First live try
Paper ball first: it leaves the most room between the jaws. Keep hands and faces out of reach.

    $PY scripts/pickup.py --target 18 0 --deposit 16 -10 4 --execute     # ball on 18 0: tests the arm without the camera
    $PY scripts/pickup.py --deposit 16 -10 4 --execute                   # now the detector picks the target

Write down every try, misses too ([GRASP_LOG_FORMAT.md](../../docs/GRASP_LOG_FORMAT.md)). Miss always to the same side: arm or sheet
offset. Miss that changes with the place: repeat step 4.
