# R8: trajectory generation (SIM ONLY)

Four ways to move the SO-101 between two IK poses, judged on duration, smoothness, straightness, clearance and joint torque.
Code: `profiles.py` (time scalings and joint paths, pure numpy), `traj.py` (the four methods and the MuJoCo judge), `run.py` (tasks and CSV), `report.py` (tables).
Results and the reading of them: the R8 section of `research/RESULTS.md`. Method list, tasks, frame and assumptions: the docstrings of `traj.py` and `run.py`.

    export PYTHONPATH=research:src/trash_vision
    python3 -m trajectory.run --out research/results/r8_trajectory.csv        # about 70 s
    python3 -m trajectory.run --out research/results/r8_trajectory_tol4mm.csv --line-tol 0.004
    python3 research/trajectory/report.py research/results/r8_trajectory.csv

Everything uses the M6 simplified frame (`shelf_tolerance.frame`); the bin positions are illustrative. No dynamics of the item or the servos.
