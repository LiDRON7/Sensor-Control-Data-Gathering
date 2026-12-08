"""Turn an OAK-D depth frame into the points the autonomy obstacle map reads."""

import numpy as np


def upright(depth_mm, intrinsics):
    """Turn a frame from the upside-down camera (mounted that way for the cable) and its intrinsics 180 deg."""
    height, width = depth_mm.shape[:2]
    (fx, _, cx), (_, fy, cy) = intrinsics[0], intrinsics[1]
    return depth_mm[::-1, ::-1], [[fx, 0.0, width - 1 - cx], [0.0, fy, height - 1 - cy], [0.0, 0.0, 1.0]]


def mask_guards(depth_mm, width_frac=0.2, height_frac=0.2):
    """Zero (invalid) the top corners of an upright frame, where the Widow's prop guards show.

    Drone-Construction/3D Models/Widow/README.md: the guard edges nick the top corners, 1.6 % of the view.
    """
    # shortcut: fixed 20 % x 20 % boxes (8 % of the view, ~5x the README figure), upgrade to a mask
    # drawn from a hover frame of the real camera if obstacles in the upper corners start to matter.
    out = depth_mm.copy()
    rows, cols = int(out.shape[0] * height_frac), int(out.shape[1] * width_frac)
    out[:rows, :cols] = 0
    out[:rows, out.shape[1] - cols:] = 0
    return out


def depth_points(depth_mm, intrinsics, step=8, min_m=0.2, max_m=20.0):
    """Back-project every step-th pixel to meters, as FLU (x forward, y left, z up).

    Autonomy's obstacle map (navigation/mapping.py) reads FLU, not the optical frame.
    """
    (fx, _, cx), (_, fy, cy) = intrinsics[0], intrinsics[1]
    v, u = np.mgrid[0:depth_mm.shape[0]:step, 0:depth_mm.shape[1]:step]
    forward = depth_mm[::step, ::step] / 1000.0
    keep = (forward >= min_m) & (forward <= max_m)
    forward, u, v = forward[keep], u[keep], v[keep]
    left = -(u - cx) * forward / fx
    up = -(v - cy) * forward / fy
    return np.column_stack((forward, left, up)).astype(np.float32)
