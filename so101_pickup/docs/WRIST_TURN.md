# Turning the wrist to a bottle

The jaws open about 9 cm. A half-litre bottle is 6.5 cm across but 20 cm long, so they must close **across** it. Until now the wrist
kept whatever turn it had. **Off by default. Simulated only, never run on the real arm.**

## How it works
1. The detector finds the item, as before. Its box cannot say which way the item lies: +30 and -30 degrees give the same box.
2. The vision service cuts out that box and finds the **outline** with a small model (Google MediaPipe "magic touch", 6 MB, one click in
   the middle of the item). Without the model it uses **edge detection** (Canny edges, then the direction most long lines share).
3. The outline is moved to table coordinates, because the tilted camera skews angles, and its long axis is measured there.
4. The planner turns the wrist so that the jaws close across that axis, before going down. It takes the way round that moves the wrist
   least, and may stay 20 degrees short of square if the arm cannot reach otherwise. Round items: no turn.

## Which method finds the angle
Real photos of 108 bottles from COCO, each turned to 3 random angles (`vision/bench_angle.py`). Error against the hand-drawn outline:

| Method | Gave an answer | Within 10 deg | Within 20 deg | More than 45 deg wrong |
|---|---|---|---|---|
| Detector box only | 100% | 26% | 49% | 2% |
| Edge detection | 95% | 77% | 85% | 12% |
| **Outline model** | 89% | 91% | 98% | 0% |

Percentages are of the answers given. Edges fail by following the background (tile gaps, table edges), which gives a wrong angle with no
warning. These are mostly whole bottles in kitchens. **Not tested: our camera, crushed bottles, grass, strong sun.**

## Does turning help
From the `research` branch (M8, same grab as `dev` had then, stock jaw, rigid 64 mm bottle, 240 simulated tries each):

| | Bottle lying | Can lying |
|---|---|---|
| Wrist not turned | 29 | 31 |
| Turned, angle 10 deg off (typical) | 70 | 68 |
| Turned, angle 20 deg off (typical) | 56 | 56 |

More than twice as many, but still under a third: aim and grip matter too. Not yet simulated with the fork jaw.
In the planner the wrist reached within 21 degrees of square in 53 of 54 cases (9 places, 6 angles), with the model's joint limits; this
arm's own limits may allow less. The plan does not check whether the hand touches the bottle or the wrist cable goes tight.

## Try it
    scripts/get_outline_model.sh                              # once, then restart the detector
    $PY scripts/aim_session.py where --item-cm 6.5            # 12 V OFF: prints the bottle's angle. Turn the bottle, press Enter again
    $PY scripts/aim_session.py pick --turn --item-cm 6.5      # dry run, then the real one if you type yes

Angles: 0 = pointing away from the arm, 90 = lying left to right, 45 = far end to the left. `(outline)` or `(edges)` shows which method
answered. **If the plan says `WRIST NOT TURNED`, answer no.** Without the camera: `pickup.py --target 18 0 --axis 90 ...`.
`--item-cm` is the bottle's thickness. Use an empty bottle. To always turn: `turn_wrist = true` in `config/settings.toml`.
OpenCV in the vision container must be able to read the model (`readNetFromTFLite`); if not, `detector.log` says so and edges are used.
