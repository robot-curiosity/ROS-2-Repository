import numpy as np
import mujoco
from scipy.optimize import least_squares


class CartesianIK:
    """Position and downward approach, feasible for 4 arm axes; roll fixed.

    Kinematic scratch data is separate from physical state. Nothing writes the
    free object's pose outside reset.
    """
    def __init__(self, model):
        self.model = model
        self.data = mujoco.MjData(model)
        self.site = model.site('pinch').id
        self.low = model.jnt_range[:5, 0] + 1e-4
        self.high = model.jnt_range[:5, 1] - 1e-4

    def solve(self, target, start):
        def residual(q):
            self.data.qpos[:5] = q
            mujoco.mj_kinematics(self.model, self.data)
            direction = self.data.site_xmat[self.site].reshape(3,3)[:,0]
            return np.r_[self.data.site_xpos[self.site] - target,
                         0.08 * (direction - [0,0,-1]), 0.01*q[4]]
        result = least_squares(residual, np.clip(start[:5], self.low, self.high), bounds=(self.low,self.high), max_nfev=25, ftol=1e-5, xtol=1e-5, gtol=1e-5)
        return result.x, float(np.linalg.norm(residual(result.x)[:3]))
