"""Metrics: trajectory error (ATE / RPE) and map accuracy against the true world."""
import numpy as np

from roomba.slam import geometry as g


def ate(est, gt):
    """Absolute trajectory error per scan (m) and heading error (rad). Both start at the same pose."""
    est, gt = np.asarray(est), np.asarray(gt)
    pos = np.hypot(est[:, 0] - gt[:, 0], est[:, 1] - gt[:, 1])
    yaw = np.abs(g.wrap(est[:, 2] - gt[:, 2]))
    return pos, yaw


def rpe(est, gt, step=10):
    """Relative pose error over `step` scans (about 1 s): translation (m) and rotation (rad)."""
    t, r = [], []
    for i in range(0, len(est) - step):
        de = g.between(tuple(est[i]), tuple(est[i + step]))
        dg = g.between(tuple(gt[i]), tuple(gt[i + step]))
        err = g.between(dg, de)
        t.append(np.hypot(err[0], err[1]))
        r.append(abs(err[2]))
    return np.array(t), np.array(r)


def map_metrics(grid, world, start_pose, tol=0.10):
    """Compare the occupied cells of `grid` (start frame) with the true world.

    accuracy_*  : distance from each occupied cell to the nearest true surface
    precision   : share of occupied cells within `tol` of a true surface
    completeness: share of true surface samples within `tol` of an occupied cell
    """
    from scipy.spatial import cKDTree
    # world in the start frame: p_start = start^-1 (+) p_world
    inv = g.inverse(start_pose)
    w = world.__class__(world.segments.copy(), world.circles.copy(), [], [])
    P = g.transform_points(inv, w.segments[:, :2])
    Q = g.transform_points(inv, w.segments[:, 2:])
    w.segments = np.hstack([P, Q])
    if len(w.circles):
        w.circles[:, :2] = g.transform_points(inv, w.circles[:, :2])
    ix, iy = np.nonzero(grid.occupied())
    cells = np.stack([grid.origin[0] + (ix + 0.5) * grid.res, grid.origin[1] + (iy + 0.5) * grid.res], 1)
    d = w.distance_to_surfaces(cells)
    samples = w.surface_samples(0.05)
    dd, _ = cKDTree(cells).query(samples)
    return {'occupied_cells': int(len(cells)),
            'accuracy_mean_cm': float(d.mean() * 100), 'accuracy_median_cm': float(np.median(d) * 100),
            'accuracy_p95_cm': float(np.percentile(d, 95) * 100),
            'precision': float((d < tol).mean()), 'completeness': float((dd < tol).mean())}, w
