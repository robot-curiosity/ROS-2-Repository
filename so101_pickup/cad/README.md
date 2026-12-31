# New hardware: shapes

The new moving jaw: a fork with a low lip between its tips (Bryan's choice, Dec 30). Not printed, fitted or measured on the real arm yet.

| Files | What |
|---|---|
| `fork_lip.step`, `.stl`, `_x1c.3mf` (print file, X1C, PLA) | Two 7 mm prongs, 34 mm apart, for round and big things; the lip catches caps and wrappers |
| `fork_lip.part.txt` | The CAD script. It imports the official `moving_jaw_so101.step` for the servo hub |

Millimetres. Origin on the gripper's servo axis, Z along it, X and Y as in `moving_jaw_so101_v1_link` of the URDF; add 18.9 mm in Z for that
link's frame. Hub from [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) (Apache 2.0). The robot's own CAD is in Onshape: import the STEP there.

**Camera mount:** no CAD file of the mount that was fitted on Dec 30 exists here. The simulation has the camera 60 degrees down at a guessed place.

## Switching the jaw

1. Power off. Fit it, move it by hand through its whole range.
2. In `config/settings.toml`: `[jaw] fitted = "fork_lip"` (`"stock"` to go back).
3. `arm_tool.py gripper-cal`. The low lip touches the fixed jaw just before the stock closed position: do not set "closed" past that.
4. Measure and write under `[jaws.fork_lip]`: `pickup = { jaw_offset_m, held_offset_m, min_tip_m }`, `gripper = { stall_gap_deg }`. Then `measured = true`.
   Until then `pickup.py` plans with it but refuses to move the real arm.

`min_tip_m` is 13 mm for the fork, not 9: it hangs lower, and in simulation it hit the floor at 9.

## Simulation: `../sim/pickup_sim.py`

The real calibration, planner and executor on a MuJoCo arm that stands on a box over the floor. How to run it is at the top of the file.

Dec 30, `--table`: 8 pickups per row (4 places, 2 slipperinesses). Items are rigid and friction is a guess, so compare rows; these are not success rates.

| Jaw | Arm above the item | Item | Carried | Worst aim | Jaw gap when carried | Gap when missed | Touched |
|---|---|---|---|---|---|---|---|
| stock | 0 cm | ball | 8/8 | 4 mm | 38 to 39 | - | - |
| stock | 0 cm | can, lying | 3/8 | 4 mm | 53 to 54 | 54 to 57 | - |
| stock | 0 cm | can, crosswise | 0/8 | 4 mm | - | 0 to 75 | - |
| stock | 0 cm | bottle cap | 8/8 | 4 mm | 20 to 20 | - | - |
| stock | 5 cm | ball | 7/8 | 3 mm | 38 to 39 | 39 to 39 | - |
| stock | 5 cm | can, lying | 1/8 | 3 mm | 54 to 54 | 53 to 60 | - |
| stock | 5 cm | can, crosswise | 0/8 | 3 mm | - | 0 to 78 | - |
| stock | 5 cm | bottle cap | 8/8 | 3 mm | 20 to 21 | - | floor |
| fork_lip | 0 cm | ball | 8/8 | 4 mm | 15 to 28 | - | - |
| fork_lip | 0 cm | can, lying | 8/8 | 4 mm | 47 to 47 | - | - |
| fork_lip | 0 cm | can, crosswise | 0/8 | 4 mm | - | 0 to 77 | - |
| fork_lip | 0 cm | bottle cap | 8/8 | 4 mm | 19 to 19 | - | - |
| fork_lip | 5 cm | ball | 8/8 | 3 mm | 15 to 28 | - | - |
| fork_lip | 5 cm | can, lying | 8/8 | 3 mm | 47 to 47 | - | - |
| fork_lip | 5 cm | can, crosswise | 0/8 | 3 mm | - | 0 to 87 | - |
| fork_lip | 5 cm | bottle cap | 8/8 | 3 mm | 19 to 19 | - | - |

- Raising the arm by 5 cm changed little for any jaw. Two pickups of the ball per jaw at 12 and 20 cm also worked.
- Without `surface`, an arm on 5 cm of books closed above the ball (0 of 2).
- A can lying crosswise stops every pickup: the jaws come down on it. The wrist turn (PR 151) is meant for that and is not in here.
- A held can stops the fork at about 47 degrees of jaw gap. PR 150 calls more than 45 a miss, so that limit needs a new value for this jaw.
