# Shared grasp log format (`curiosity.grasp_trial/1`)

Used by Bryan's sim, Christopher's sim and the real arm. One JSON object per line
(`.jsonl`), one line per grasp **attempt**. The checker is one file with no
dependencies, so it can be copied into any project:

    python3 src/trash_vision/trash_vision/grasp_log.py trials.jsonl

## Rules that make results comparable

- **Units:** metres, kilograms, seconds, radians for yaw, degrees for pitch and roll.
- **Frame:** origin and axes of the `base` body in the official SO-101 model: x forward,
  y left, z up from the bottom of the arm base. The shoulder pan axis is at x = +0.0388 m,
  so on the real arm measure from that axis and add 0.0388 m to x. The floor is at
  z = -`arm_base_height_m` (-0.2005 on the robot, see `ROBOT_GEOMETRY.md`).
- **Object position** is its centre. `size_m` is length, width, height as it rests
  (a lying can: 0.121, 0.066, 0.066). `true_yaw_rad` is the direction of its longest side.
- **Success** means it rose at least 10 cm and was still held 2 s later.
- **Retries:** the same `trial_id` with `attempt` 2, 3, ... Always report first-try
  success and success with retries separately.
- **Unreachable targets are logged** with `attempted: false`, not dropped.
- **Localization error:** `per_trial` is one fixed offset for the whole trial (what a
  calibration error does; averaging frames does not reduce it). `per_frame` is fresh
  noise on every frame (averaging 5 frames cuts 5 mm to about 2.2 mm).
- **Unknown is `null`.** Never fill in a guess. `dry_run` lines can never be a success.
- Per-sample data (time, commanded and measured joints, gripper load, temperature,
  voltage) goes in a separate CSV named in `files.samples`.
- A change that breaks readers gets a new version number in `schema`.

Allowed values: `source` sim, real, dry_run. `object.type` can, can_crushed, bottle, cup,
paper_ball, wrapper, other. `object.orientation` upright, lying, flat, unknown.
`error_model` none, per_trial, per_frame, measured, unknown. `failure` unreachable,
outside_zone, no_detection, plan_rejected, collision, missed, pushed_away, slipped,
overload, overheat, timeout, stopped_by_human, dry_run, other.

## Example

```json
{
  "schema": "curiosity.grasp_trial/1",
  "run_id": "2026-12-26-example",
  "trial_id": "0001",
  "attempt": 1,
  "time_utc": "2026-12-26T20:15:03Z",
  "source": "sim",
  "engine": "mujoco 3.x, grasp_bench v2",
  "code_commit": "abc1234",
  "planner": {"name": "example_planner", "version": "1", "params": {"pitch": 90}},
  "setup": {"arm_base_height_m": 0.2005, "gripper_torque_fraction": 0.5, "camera_id": null, "seed": 2000},
  "object": {"type": "can", "orientation": "lying", "size_m": [0.121, 0.066, 0.066], "mass_kg": 0.0135,
             "friction": 0.6, "true_xyz_m": [0.25, 0.02, -0.1675], "true_yaw_rad": 1.2},
  "estimate": {"xyz_m": [0.254, 0.017, -0.1675], "yaw_rad": 1.1, "error_model": "per_trial",
               "error_sigma_m": 0.005, "frames_averaged": 5},
  "command": {"grasp_xyz_m": [0.254, 0.017, -0.175], "pitch_deg": -90, "roll_deg": 69, "gripper_open": 50},
  "result": {"attempted": true, "success": false, "failure": "slipped", "max_rise_m": 0.12, "hold_s": 0.8,
             "duration_s": 11.2, "gripper_final": 0.0, "max_load": null, "max_temp_c": null},
  "files": {"photo_before": null, "photo_after": null, "samples": null},
  "notes": "made-up example, not a result"
}
```
