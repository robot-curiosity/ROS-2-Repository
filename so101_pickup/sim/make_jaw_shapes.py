#!/usr/bin/env python3
"""Split the jaws into convex pieces for pickup_sim.py -> jaw_shapes.json. MuJoCo turns a mesh into its convex hull, which would fill
the space between the prongs. Only needed again when a shape in ../cad changes: pip install trimesh coacd manifold3d scipy.

  python3 make_jaw_shapes.py SO-ARM100/Simulation/SO101/assets
"""
import json
from pathlib import Path
import sys

import coacd
import manifold3d
import numpy as np
import trimesh

CAD = Path(__file__).resolve().parents[1] / "cad"


def finger(mesh, normal, offset):
    """Only the finger side of a plane: the servo end touches nothing and would take most of the pieces. Millimetres."""
    mesh.merge_vertices()
    m = manifold3d.Manifold(manifold3d.Mesh(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.uint32)))
    g = m.trim_by_plane(normal, offset).to_mesh()
    return trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts)


def pieces(mesh):
    parts = coacd.run_coacd(coacd.Mesh(mesh.vertices, mesh.faces), threshold=0.03, max_convex_hull=40, max_ch_vertex=40, decimate=True, seed=1)
    hulls = [trimesh.Trimesh(v, f).convex_hull for v, f in parts]
    print(f"  {len(hulls)} pieces, volume {sum(h.volume for h in hulls) / mesh.volume:.2f} of the real one")
    return [np.round(h.vertices / 1000, 5).tolist() for h in hulls]


def main(assets):
    coacd.set_log_level("error")
    fixed = trimesh.load(assets / "wrist_roll_follower_so101_v1.stl")
    fixed.apply_scale(1000)
    fixed.apply_transform([[1, 0, 0, 0], [0, -1, 0, -0.218], [0, 0, -1, 0.95], [0, 0, 0, 1]])    # where the arm model has it
    jaws = {"stock": trimesh.load(assets / "moving_jaw_so101_v1.stl")}
    jaws["stock"].apply_scale(1000)
    jaws["fork_lip"] = trimesh.load(CAD / "fork_lip.stl")
    out = {"fixed": pieces(finger(fixed, [0, 0, -1], 37.5))}
    for name, m in jaws.items():
        print(name, np.round(m.bounds, 1).tolist())
        m.apply_translation([0, 0, 18.9])           # joint frame
        out[name] = pieces(finger(m, [0, -1, 0], 13.0))
    Path(__file__).with_name("jaw_shapes.json").write_text(json.dumps(out))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
