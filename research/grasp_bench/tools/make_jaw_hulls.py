"""One-off: convex decomposition of the two SO-101 gripper jaw meshes.

MuJoCo collides a mesh as ONE convex hull, which fills the gap between the
jaws, so the stock model cannot hold anything. This script splits the fixed
jaw (wrist_roll_follower) and the moving jaw into a few convex pieces with
CoACD and writes their vertices to ../jaw_hulls.json (local mesh frames,
metres). Needs `pip install trimesh coacd fast-simplification` (NOT in requirements.txt: the
result is committed, nothing else needs to rerun this).

    bash research/fetch_models.sh
    python3 research/grasp_bench/tools/make_jaw_hulls.py
"""
import json
from pathlib import Path

import coacd
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'models/SO-ARM100/Simulation/SO101/assets'
PARTS = {'fixed_jaw': 'wrist_roll_follower_so101_v1',
         'moving_jaw': 'moving_jaw_so101_v1'}
MAX_HULLS = 12
MAX_VERTS = 48


def reduce_hull(vertices):
    hull = trimesh.convex.convex_hull(vertices)
    if len(hull.vertices) > MAX_VERTS:
        hull = hull.simplify_quadric_decimation(face_count=2 * MAX_VERTS - 4)
        hull = trimesh.convex.convex_hull(hull.vertices)
    return hull.vertices


def main():
    out = {}
    for key, stem in PARTS.items():
        mesh = trimesh.load(str(ASSETS / (stem + '.stl')))
        mesh = mesh.simplify_quadric_decimation(face_count=2500)
        cm = coacd.Mesh(mesh.vertices, mesh.faces)
        pieces = coacd.run_coacd(cm, threshold=0.04, max_convex_hull=MAX_HULLS,
                                 seed=1, preprocess_mode='off',
                                 mcts_iterations=30, mcts_max_depth=2)
        hulls = []
        for verts, _faces in pieces:
            v = reduce_hull(np.asarray(verts))
            hulls.append(np.round(v, 5).tolist())
        out[key] = {'mesh': stem + '.stl', 'hulls': hulls}
        print(key, len(hulls), 'hulls', [len(h) for h in hulls])
    (ROOT / 'grasp_bench/jaw_hulls.json').write_text(json.dumps(out))


if __name__ == '__main__':
    main()
