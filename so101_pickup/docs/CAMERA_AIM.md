# From fitted camera to a pickup the detector aims

Three steps, run from `so101_pickup/`. First run on the real arm on Dec 30:
`camera` and `arm` passed; `pick` stopped after its dry run (P16, fixed since). Results and lessons: [PI_SESSION.md](../../docs/PI_SESSION.md).
**The detector sees the white sheet as litter:** mark the spots on a dark table and take the sheet away before `camera`. Reach numbers are from simulation.
Print [placement_sheet.pdf](placement_sheet.pdf) at 100 percent (US Letter) first.

    PY=~/robot-arm/.venv/bin/python
    $PY scripts/aim_session.py camera      # 9 spots, arm power off
    $PY scripts/aim_session.py tags        # instead of `camera`: one look at the tag sheet, see 2b
    $PY scripts/aim_session.py arm         # 9 spots, 12 V on, motors limp. Skips itself if already done
    $PY scripts/aim_session.py pick        # dry run, then the real pickup if you type yes

## 1. Set up, arm power off
- Arm base and litter on the **same flat surface**. Clamp the base. Arm on books or on a shelf: do `arm` flat once, then see 3b.
- Camera about **60 degrees down** (chosen by Bryan, Dec 30), all 9 spots in the picture at `http://<pi>:8090/`. At the 35 degrees from
  CAD none of the spots is in view. Fix everything: if the camera, arm or table moves, run `camera` again.
- Sheet: the 10 cm line must measure 10 cm. Push the bottom edge against the front of the base, centre line on the middle of the base,
  tape it down. The arm's turning axis should be 25.8 mm behind the front of the base.

## 2. `camera`
Arm out of the picture, one paper ball of 5 to 7 cm (or an empty can lying down) in view. Middle of the item on spot 1, hands away, Enter,
next spot. It starts the camera and detector itself. It must end with `validated=True`. White ball not seen on the white sheet: mark the
spots on the table and take the sheet away.

## 2b. `tags`: one look instead of 9 spots
For when the camera gets moved. [tag_sheet.pdf](tag_sheet.pdf) has AprilTags, the same 9 spots and the real outline of the base.

1. Print at 100 percent, check the 10 cm line. Arm power off. Put **both front feet of the base on the outline**, paper flat, tape it, clamp the base.
   Base already clamped? Cut the two feet out along the outline and slide the sheet around them instead of lifting the arm.
2. `$PY scripts/aim_session.py tags`. No item and no spots to visit. The camera only has to see most of the sheet.
3. `$PY scripts/aim_session.py where`, arm power still off: ball on spot 9, Enter, then on spots 7 and 2. It says where the camera sees it.
   More than about 1 cm off: do not pick. Check the outline, the 10 cm line and the item height.
4. Leave the sheet there. `pick` looks at the tags again by itself before it plans, so a bumped or moved camera needs nothing.
   It stops if it cannot see enough tags; it never falls back to the old camera position.

- **To check it: do the 9 spots, then `tags` without touching the camera or the arm.** It prints how far the two disagree. Expect under 10 mm.
- It replaces the 9 spots of the **camera** only. The 9 spots of the **arm** (step 3) stay, and can be done on this sheet.
- Moved the arm or the paper? Put the base back on the outline. The tags cannot see where the arm stands, nor a wrong print size.
- Item height: `object_height_m` from the settings, or `--item-cm 3.8`, which `where` and `pick` then remember and use for the arm
  as well. 1 cm wrong is about 3 mm off with the camera 60 degrees down, more when flatter.
- The sheet itself is seen as litter (P19). `pick` ignores boxes wider than 16 cm on both sides, so a ball on the sheet can be picked if the
  detector gives it a box of its own. For the camera's 9 spots the sheet still has to go.
- **Simulated only**: under 1 mm from the tags themselves, also with a quarter of them hidden. On the real table the outline, the print and
  the item height will decide. Not known: whether the detector also boxes a single tag. **Check that the dry run's target is the ball.**
- A faint, streaky print is fine (Dec 30: 14 of 17 tags found on a screenshot of it, tags left out of the fit within 1.5 mm). A wrong print size is not.
- On the finished robot there is no sheet. The same method works with a few tags fixed to the arm's shelf in view of the camera; their places
  then have to be measured once.

## 3. `arm`
**From here on a person stays at the 12 V switch.** A person opens the servo lock (`so101_pickup/hardware_lock.py`). Nearly closed jaw tips
on each spot, Enter. **Lean the gripper as it asks**, upright and leaned over in turn; it matters. It must say `PASS`; type `yes` to save. Then close and open the jaws once by hand.

## 3b. `surface`: the arm stands higher than the litter
For an arm on books, or on the robot's shelf. **Simulated only.** The arm must already be calibrated (step 3, done flat); that stays valid at any height.

1. Clamp the arm on its books. Tape the sheet flat where the litter will be, spots 1 to 3 nearest to the arm. It need not touch the outline.
2. `$PY scripts/aim_session.py surface`, 12 V on, motors limp, person at the switch. Jaw tips on 5 spots, Enter at each; `s` skips one you cannot reach.
   Then type how far the books stick out in front of the arm's feet. It prints the height: **check it with your eyes or a ruler** before the yes.
3. `$PY scripts/aim_session.py tags` again, then `where` and `pick` as usual. All heights now count from the lower surface.

- It finds the height and also where the sheet lies, so camera and arm agree on the same spots.
- **Books changed, arm or sheet moved: do it again. Books gone: `$PY scripts/aim_session.py flat`.** The program cannot notice this by itself. With an old
  height it would push the jaws into the table. `pickup.py` therefore shows the height again before the typed yes.
- A plan in which the arm would touch the front edge of the books is refused.
- Simulated with spots touched to 2 mm: the tip ends up 1 mm off typically, 3 mm at worst, for 0 to 12 cm. At 20 cm the far spots are hard to touch.

## 4. `pick`
Take the sheet away or leave it. Put the ball **16 to 21 cm forward, at most 8 cm to the side**, everything else out of view. The dry run
must say `PLAN OK` and a target within about 1 cm of where the ball is. Then clear the area and type `yes`.

Missed? Run the same pickup without the camera, ball exactly at 18 cm forward on the centre line:
`$PY scripts/pickup.py --target 18 0 --deposit 16 -10 1.5 --execute`. Misses too: arm calibration (`arm --redo`). Works: camera (`camera`).
Log every try, misses too ([GRASP_LOG_FORMAT.md](../../docs/GRASP_LOG_FORMAT.md)).

## Good to know
- Simulated camera error with 9 spots placed to 3 mm: 3 mm typical, 9 mm at worst (95 percent) for balls and lying cans. **Upright cans and
  cups are about 20 mm off** with the tilted camera, so not those yet.
- `config/settings.toml`: `object_height_m` = 0.03 suits a ball; for a lying can use its measured height. `jaw_offset_m` = half the
  measured opening between the open jaws (0.045 until measured).
- `LENS_POSITION` is 1 / distance in metres (the session uses 1.5). If the camera was already running with another value, stop it first.
