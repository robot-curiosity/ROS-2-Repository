# From fitted camera to a pickup the detector aims

Three commands, run from `so101_pickup/`. First run on the real arm on Dec 30:
`camera` and `arm` passed, but `pick` cannot get past its dry run (P16 in [PROBLEMS.md](../../docs/PROBLEMS.md)). Results and lessons: [PI_SESSION.md](../../docs/PI_SESSION.md).
**The detector sees the white sheet as litter:** mark the spots on a dark table and take the sheet away before `camera`. Reach numbers are from simulation.
Print [placement_sheet.pdf](placement_sheet.pdf) at 100 percent (US Letter) first.

    PY=~/robot-arm/.venv/bin/python
    $PY scripts/aim_session.py camera      # 9 spots, arm power off
    $PY scripts/aim_session.py arm         # 9 spots, 12 V on, motors limp. Skips itself if already done
    $PY scripts/aim_session.py pick        # dry run, then the real pickup if you type yes

## 1. Set up, arm power off
- Arm base and litter on the **same flat surface**, no book under the arm. Clamp the base.
- Camera about **60 degrees down** (chosen by Bryan, Dec 30), all 9 spots in the picture at `http://<pi>:8090/`. At the 35 degrees from
  CAD none of the spots is in view. Fix everything: if the camera, arm or table moves, run `camera` again.
- Sheet: the 10 cm line must measure 10 cm. Push the bottom edge against the front of the base, centre line on the middle of the base,
  tape it down. The arm's turning axis should be 25.8 mm behind the front of the base.

## 2. `camera`
Arm out of the picture, one paper ball of 5 to 7 cm (or an empty can lying down) in view. Middle of the item on spot 1, hands away, Enter,
next spot. It starts the camera and detector itself. It must end with `validated=True`. White ball not seen on the white sheet: mark the
spots on the table and take the sheet away.

## 3. `arm`
**From here on a person stays at the 12 V switch.** A person opens the servo lock (`so101_pickup/hardware_lock.py`). Nearly closed jaw tips
on each spot, Enter. **Lean the gripper as it asks**, upright and leaned over in turn; it matters. It must say `PASS`; type `yes` to save. Then close and open the jaws once by hand.

## 4. `pick`
Take the sheet away or leave it. Put the ball **16 to 21 cm forward, at most 8 cm to the side**, everything else out of view. The dry run
must say `PLAN OK` and a target within about 1 cm of where the ball is. Then clear the area and type `yes`.

Missed? Run the same pickup without the camera, ball exactly at 18 cm forward on the centre line:
`$PY scripts/pickup.py --target 18 0 --deposit 16 -10 4 --execute`. Misses too: arm calibration (`arm --redo`). Works: camera (`camera`).
Log every try, misses too ([GRASP_LOG_FORMAT.md](../../docs/GRASP_LOG_FORMAT.md)).

## Good to know
- Simulated camera error with 9 spots placed to 3 mm: 3 mm typical, 9 mm at worst (95 percent) for balls and lying cans. **Upright cans and
  cups are about 20 mm off** with the tilted camera, so not those yet.
- `config/settings.toml`: `object_height_m` = 0.03 suits a ball; for a lying can use its measured height. `jaw_offset_m` = half the
  measured opening between the open jaws (0.045 until measured).
- `LENS_POSITION` is 1 / distance in metres (the session uses 1.5). If the camera was already running with another value, stop it first.
