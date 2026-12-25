"""Synthetic overhead segmentation. All simulator access ends at the mask."""

import cv2
import mujoco
import numpy as np

Y, X = np.indices((256, 256))
GRID = np.stack(
    [(X + 107) / 1000, (Y - 128) / 1000, np.full_like(X, 0.012, dtype=float)], axis=-1
)


def capture(env, condition, seed):
    camera = np.array([0.235, 0.0, 0.60])
    if condition == "perspective":
        camera[2] = 0.32
    rays = GRID.reshape(-1, 3) - camera
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    if condition == "mount":
        camera += [0.006, -0.004, 0.0]
    ids = np.full(len(rays), -1, np.int32)
    dist = np.empty(len(rays))
    mujoco.mj_multiRay(
        env.model,
        env.data,
        camera,
        rays.ravel(),
        np.array([1, 0, 1, 0, 0, 0], np.uint8),
        1,
        -1,
        ids,
        dist,
        len(ids),
        1.0,
    )
    obj = env.model.body("object").id
    mask = (
        ((ids >= 0) & (env.model.geom_bodyid[ids] == obj))
        .reshape(256, 256)
        .astype(np.uint8)
    )
    rng = np.random.default_rng(seed)
    if not mask.any():
        return mask
    if condition in ("ragged", "mixed"):
        noise = cv2.resize(rng.normal(size=(64, 64, 2)), (256, 256)) * 1.6
        mask = cv2.remap(
            mask,
            (X + noise[:, :, 0]).astype("f"),
            (Y + noise[:, :, 1]).astype("f"),
            cv2.INTER_NEAREST,
        )
    if condition == "incomplete":
        mask = cv2.erode(mask, np.ones((5, 5), np.uint8))
    if condition == "occluded":
        cols = np.nonzero(mask)[1]
        mask[:, : int(cols.min() + 0.3 * np.ptp(cols))] = 0
    if condition == "floor":
        # Wrong height assumption: intersect rays with table instead of 12 mm.
        matrix = cv2.getRotationMatrix2D((128, 128), 0.0, 600 / 588)
        mask = cv2.warpAffine(mask, matrix, (256, 256), flags=cv2.INTER_NEAREST)
    if condition == "bias":
        shift = [5.0, 0.0]
    elif condition.startswith("offset") or condition == "mixed":
        radius = 5 if condition == "mixed" else int(condition[6:])
        theta = rng.uniform(0, 2 * np.pi)
        shift = radius * np.array([np.cos(theta), np.sin(theta)])
    else:
        return mask
    return cv2.warpAffine(
        mask,
        np.float32([[1, 0, shift[0]], [0, 1, shift[1]]]),
        (256, 256),
        flags=cv2.INTER_NEAREST,
    )
