"""Minimal 2D point-to-point ICP (numpy + scipy). No ROS imports, so it is unit-testable."""
import numpy as np
from scipy.spatial import cKDTree


def best_fit_transform(src, dst):
    """Least-squares rigid transform (R, t) mapping src -> dst (Nx2 each)."""
    cs, cd = src.mean(axis=0), dst.mean(axis=0)
    h = (src - cs).T @ (dst - cd)
    u, _, vt = np.linalg.svd(h)
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[-1, :] *= -1
        r = vt.T @ u.T
    return r, cd - r @ cs


def icp(src, dst, init_yaw=0.0, init_t=(0.0, 0.0), max_iter=30, tol=1e-5, max_dist=0.5):
    """Align src to dst. Returns (dx, dy, dyaw, rmse, n_inliers).

    The result is the transform T such that T * src ~ dst. For consecutive scans
    (src = current, dst = previous) it is the robot's motion expressed in the previous frame.
    """
    c, s = np.cos(init_yaw), np.sin(init_yaw)
    r_tot = np.array([[c, -s], [s, c]])
    t_tot = np.array(init_t, dtype=float)
    tree = cKDTree(dst)
    cur = src @ r_tot.T + t_tot
    prev_err = np.inf
    rmse, n_in = np.inf, 0
    for _ in range(max_iter):
        d, idx = tree.query(cur)
        mask = d < max_dist
        n_in = int(mask.sum())
        if n_in < 10:
            return None
        r, t = best_fit_transform(cur[mask], dst[idx[mask]])
        cur = cur @ r.T + t
        r_tot, t_tot = r @ r_tot, r @ t_tot + t
        rmse = float(np.sqrt(np.mean(d[mask] ** 2)))
        if abs(prev_err - rmse) < tol:
            break
        prev_err = rmse
    return float(t_tot[0]), float(t_tot[1]), float(np.arctan2(r_tot[1, 0], r_tot[0, 0])), rmse, n_in
