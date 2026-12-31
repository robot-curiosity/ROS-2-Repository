"""Independent forward camera model with known ground truth (no pytest: the container uses it too)."""
import numpy as np

from so101_pickup import table_calib as tc

K = tc.Intrinsics(fx=620.0, fy=618.0, cx=322.0, cy=238.0, k1=-0.12, k2=0.03, p1=0.0008, p2=-0.0005,
                  width=640, height=480)


class SynthCam:
    """Camera ~600 mm above the table, looking down with a small tilt. Table frame: mm, z up."""

    def __init__(self, centre=(200.0, 10.0, 600.0), tilt_deg=(4.0, -3.0), yaw_deg=90.0, intr=K):
        self.C, self.intr = np.array(centre), intr
        ax, ay = np.radians(tilt_deg)
        a = np.radians(yaw_deg)
        Rz = np.array([[np.cos(a), np.sin(a), 0], [-np.sin(a), np.cos(a), 0], [0, 0, 1]])
        flip = np.diag([1.0, -1.0, -1.0])          # camera z points down at the table
        Rx = np.array([[1, 0, 0], [0, np.cos(ax), -np.sin(ax)], [0, np.sin(ax), np.cos(ax)]])
        Ry = np.array([[np.cos(ay), 0, np.sin(ay)], [0, 1, 0], [-np.sin(ay), 0, np.cos(ay)]])
        self.R = Rx @ Ry @ flip @ Rz

    def project(self, xy, z=0.0):
        P = np.c_[np.asarray(xy, float).reshape(-1, 2), np.full(len(np.asarray(xy).reshape(-1, 2)), z)]
        c = (self.R @ (P - self.C).T).T
        x, y = c[:, 0] / c[:, 2], c[:, 1] / c[:, 2]
        i, r2 = self.intr, x**2 + y**2
        rad = 1 + i.k1 * r2 + i.k2 * r2**2
        xd = x * rad + 2 * i.p1 * x * y + i.p2 * (r2 + 2 * x * x)
        yd = y * rad + i.p1 * (r2 + 2 * y * y) + 2 * i.p2 * x * y
        return np.c_[i.fx * xd + i.cx, i.fy * yd + i.cy]
