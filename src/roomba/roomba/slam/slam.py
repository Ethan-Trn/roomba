"""2D LiDAR SLAM: scan-to-map correlative matching on a log-odds occupancy grid.

Pipeline per scan (see docs/SLAM_EXPLAINED.md for the math):
    1. predict   pose_pred = pose (+) (odom_prev^-1 (+) odom_now)
    2. deskew    undo the robot motion that happened while the lidar was spinning
    3. match     brute-force search around pose_pred maximising the likelihood-field score
    4. update    ray-cast the scan into the log-odds grid from the corrected pose
"""
import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates

from roomba.slam import geometry as g


# --------------------------------------------------------------------------------------------
# scan -> points
# --------------------------------------------------------------------------------------------
def scan_to_points(ranges, angle_min, angle_increment, range_min=0.05, range_max=11.5,
                   lidar_offset=(0.0, 0.0)):
    """LaserScan arrays -> (N,2) points in the robot frame plus the time fraction of each point.

    The LD06 spins clockwise and a scan is cut when the sensor angle wraps past 360, so the
    sensor angle theta_cw = 2*pi - phi (phi = ROS ccw angle) is also the elapsed fraction of the
    turn: s = theta_cw / 2*pi in [0, 1).
    """
    r = np.asarray(ranges, float)
    phi = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r, phi = r[ok], phi[ok]
    s = np.mod(2 * math.pi - phi, 2 * math.pi) / (2 * math.pi)
    pts = np.stack([r * np.cos(phi) + lidar_offset[0], r * np.sin(phi) + lidar_offset[1]], 1)
    return pts, s


def deskew(pts, s, delta):
    """Express all points in the robot frame at the END of the scan.

    delta = pose change over the scan, (end seen from start). With constant twist xi = log(delta)
    the robot pose at fraction s is exp(s*xi), so a point measured then is
        p_end = delta^-1 (+) exp(s*xi) (+) p .
    """
    xi = g.log_se2(delta)
    inv = g.inverse(delta)
    out = np.empty_like(pts)
    for k in range(len(pts)):
        pose_s = g.exp_se2((xi[0] * s[k], xi[1] * s[k], xi[2] * s[k]))
        rel = g.compose(inv, pose_s)
        c, sn = math.cos(rel[2]), math.sin(rel[2])
        out[k, 0] = rel[0] + c * pts[k, 0] - sn * pts[k, 1]
        out[k, 1] = rel[1] + sn * pts[k, 0] + c * pts[k, 1]
    return out


def deskew_fast(pts, s, delta):
    """Vectorised `deskew` (same maths, numpy over all points)."""
    vx, vy, w = g.log_se2(delta)
    ang = w * s
    small = np.abs(ang) < 1e-9
    sa, ca = np.sin(ang), np.cos(ang)
    with np.errstate(divide='ignore', invalid='ignore'):
        a = np.where(small, 1.0, sa / ang)
        b = np.where(small, 0.0, (1 - ca) / ang)
    px = (a * vx - b * vy) * s       # exp_se2 on s*xi
    py = (b * vx + a * vy) * s
    # rel = delta^-1 (+) (px, py, ang)
    ix, iy, ith = g.inverse(delta)
    ci, si = math.cos(ith), math.sin(ith)
    rx = ix + ci * px - si * py
    ry = iy + si * px + ci * py
    rth = ith + ang
    c, sn = np.cos(rth), np.sin(rth)
    out = np.empty_like(pts)
    out[:, 0] = rx + c * pts[:, 0] - sn * pts[:, 1]
    out[:, 1] = ry + sn * pts[:, 0] + c * pts[:, 1]
    return out


# --------------------------------------------------------------------------------------------
# occupancy grid
# --------------------------------------------------------------------------------------------
class OccupancyGrid:
    """Log-odds grid. Cell (i, j) covers x in [ox + i*res, ...), y in [oy + j*res, ...).

    log-odds update: l <- clip(l + l_obs). l_occ > 0 for a hit, l_free < 0 for a pass-through.
    Stored as grid[ix, iy].
    """

    L_OCC, L_FREE, L_MIN, L_MAX = 0.85, -0.40, -4.0, 4.0

    def __init__(self, size_m=(24.0, 22.0), res=0.05, origin=(-8.0, -7.0)):
        self.res = res
        self.origin = origin
        self.shape = (int(size_m[0] / res), int(size_m[1] / res))
        self.l = np.zeros(self.shape, np.float32)
        self.field = np.zeros(self.shape, np.float32)

    def to_cell(self, xy):
        return ((xy[:, 0] - self.origin[0]) / self.res, (xy[:, 1] - self.origin[1]) / self.res)

    def update(self, pose, pts):
        """Integrate one scan (points in the robot frame) taken from `pose`."""
        if len(pts) == 0:
            return
        w = g.transform_points(pose, pts)
        sx, sy = pose[0], pose[1]
        d = np.hypot(w[:, 0] - sx, w[:, 1] - sy)
        n = np.maximum((d / (self.res * 0.5)).astype(int), 1)
        k = np.arange(n.max())[None, :]
        t = np.minimum(k / n[:, None], 1.0)                     # 0..1 along each ray
        valid = k < n[:, None]
        px = sx + (w[:, 0] - sx)[:, None] * t
        py = sy + (w[:, 1] - sy)[:, None] * t
        ix = np.floor((px - self.origin[0]) / self.res).astype(int)
        iy = np.floor((py - self.origin[1]) / self.res).astype(int)
        inb = valid & (ix >= 0) & (ix < self.shape[0]) & (iy >= 0) & (iy < self.shape[1])
        free = np.unique(ix[inb] * self.shape[1] + iy[inb])
        hx = np.floor((w[:, 0] - self.origin[0]) / self.res).astype(int)
        hy = np.floor((w[:, 1] - self.origin[1]) / self.res).astype(int)
        hin = (hx >= 0) & (hx < self.shape[0]) & (hy >= 0) & (hy < self.shape[1])
        hit = np.unique(hx[hin] * self.shape[1] + hy[hin])
        free = np.setdiff1d(free, hit, assume_unique=True)
        flat = self.l.ravel()
        flat[free] = np.maximum(flat[free] + self.L_FREE, self.L_MIN)
        flat[hit] = np.minimum(flat[hit] + self.L_OCC, self.L_MAX)

    def occupied(self, thresh=1.0):
        return self.l > thresh

    def refresh_field(self, sigma=0.08):
        """Likelihood field F = exp(-d^2 / 2 sigma^2), d = distance to the nearest occupied cell."""
        occ = self.occupied(0.4)
        if not occ.any():
            self.field[:] = 0
            return
        d = distance_transform_edt(~occ) * self.res
        self.field = np.exp(-0.5 * (d / sigma) ** 2).astype(np.float32)

    def probability(self):
        return 1.0 / (1.0 + np.exp(-self.l))


# --------------------------------------------------------------------------------------------
# scan matching
# --------------------------------------------------------------------------------------------
@dataclass
class MatchResult:
    pose: tuple
    score: float
    n_candidates: int


class CorrelativeMatcher:
    """Brute-force search for the pose maximising  score = mean_i F(T p_i) - prior penalty.

    Stage 1 (coarse): +-win_xy at step_xy, +-win_th at step_th, nearest-cell lookup.
    Stage 2 (fine):   +-step_xy around the winner at 1 cm / 0.125 deg, bilinear lookup.
    """

    def __init__(self, win_xy=0.20, step_xy=0.04, win_th=math.radians(6),
                 step_th=math.radians(0.5), w_xy=0.5, w_th=0.5, max_pts=300):
        self.win_xy, self.step_xy = win_xy, step_xy
        self.win_th, self.step_th = win_th, step_th
        self.w_xy, self.w_th = w_xy, w_th
        self.max_pts = max_pts
        self.last_surface = None

    def _penalty(self, dx, dy, dth):
        return self.w_xy * (dx * dx + dy * dy) + self.w_th * dth * dth

    def match(self, grid, pts, pred):
        if len(pts) > self.max_pts:
            pts = pts[np.linspace(0, len(pts) - 1, self.max_pts).astype(int)]
        F, res, (ox, oy) = grid.field, grid.res, grid.origin
        nx, ny = grid.shape

        # ---- coarse
        off = np.arange(-self.win_xy, self.win_xy + 1e-9, self.step_xy)
        dths = np.arange(-self.win_th, self.win_th + 1e-9, self.step_th)
        DX, DY = np.meshgrid(off, off, indexing='ij')
        DX, DY = DX.ravel(), DY.ravel()
        best, best_c = -1e9, (0.0, 0.0, 0.0)
        surface = np.zeros((len(dths), len(off), len(off)))
        for it, dth in enumerate(dths):
            th = pred[2] + dth
            c, s = math.cos(th), math.sin(th)
            wx = pred[0] + c * pts[:, 0] - s * pts[:, 1]
            wy = pred[1] + s * pts[:, 0] + c * pts[:, 1]
            ix = np.floor((wx[None, :] + DX[:, None] - ox) / res).astype(int)
            iy = np.floor((wy[None, :] + DY[:, None] - oy) / res).astype(int)
            ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            vals = np.where(ok, F[np.clip(ix, 0, nx - 1), np.clip(iy, 0, ny - 1)], 0.0)
            sc = vals.mean(axis=1) - self._penalty(DX, DY, dth)
            surface[it] = sc.reshape(len(off), len(off))
            j = int(sc.argmax())
            if sc[j] > best:
                best, best_c = float(sc[j]), (float(DX[j]), float(DY[j]), float(dth))
        self.last_surface = (surface, off, dths)

        # ---- fine (bilinear)
        fo = np.arange(-self.step_xy, self.step_xy + 1e-9, 0.01)
        fth = np.arange(-0.5 * self.step_th * 2, 0.5 * self.step_th * 2 + 1e-9, math.radians(0.125))
        FX, FY = np.meshgrid(fo, fo, indexing='ij')
        FX, FY = FX.ravel() + best_c[0], FY.ravel() + best_c[1]
        best2, best_f = -1e9, best_c
        for dth in fth:
            dth = dth + best_c[2]
            th = pred[2] + dth
            c, s = math.cos(th), math.sin(th)
            wx = pred[0] + c * pts[:, 0] - s * pts[:, 1]
            wy = pred[1] + s * pts[:, 0] + c * pts[:, 1]
            cx = (wx[None, :] + FX[:, None] - ox) / res - 0.5   # cell centres at +0.5
            cy = (wy[None, :] + FY[:, None] - oy) / res - 0.5
            vals = map_coordinates(F, [cx.ravel(), cy.ravel()], order=1, mode='constant', cval=0.0)
            sc = vals.reshape(cx.shape).mean(axis=1) - self._penalty(FX, FY, dth)
            j = int(sc.argmax())
            if sc[j] > best2:
                best2, best_f = float(sc[j]), (float(FX[j]), float(FY[j]), float(dth))
        pose = (pred[0] + best_f[0], pred[1] + best_f[1], g.wrap(pred[2] + best_f[2]))
        return MatchResult(pose, best2, len(DX) * len(dths))


# --------------------------------------------------------------------------------------------
# SLAM engine
# --------------------------------------------------------------------------------------------
class Slam:
    """Feed it scans and odometry; read `pose`, `grid` and `trajectory`."""

    def __init__(self, grid=None, matcher=None, use_deskew=True, use_odom=True,
                 range_max=11.5, lidar_offset=(0.0, 0.0)):
        self.grid = grid or OccupancyGrid()
        self.matcher = matcher or CorrelativeMatcher()
        self.use_deskew, self.use_odom = use_deskew, use_odom
        self.range_max, self.lidar_offset = range_max, lidar_offset
        self.pose = (0.0, 0.0, 0.0)
        self.prev_odom = None
        self.trajectory, self.scores, self.times, self.n_pts = [], [], [], []
        self.last_delta = (0.0, 0.0, 0.0)

    def update(self, ranges, angle_min, angle_increment, odom_now):
        """Process one full scan. odom_now = odometry pose at the END of the scan."""
        t0 = time.perf_counter()
        pts, s = scan_to_points(ranges, angle_min, angle_increment, range_max=self.range_max,
                                lidar_offset=self.lidar_offset)
        if not self.use_odom:                  # no odometry: assume constant velocity
            delta = self.last_delta
        elif self.prev_odom is None:
            delta = (0.0, 0.0, 0.0)
        else:
            delta = g.between(self.prev_odom, odom_now)
        self.prev_odom = odom_now
        if self.use_deskew and len(pts):
            pts = deskew_fast(pts, s, delta)
        first = not self.trajectory
        if first:
            pred = self.pose
            score = 1.0
        else:
            pred = g.compose(self.pose, delta)
            res = self.matcher.match(self.grid, pts, pred)
            self.pose, score = res.pose, res.score
            if not self.use_odom:                 # constant-velocity guess for next time
                self.last_delta = g.between(self.trajectory[-1], self.pose)
        self.grid.update(self.pose, pts)
        self.grid.refresh_field()
        self.trajectory.append(self.pose)
        self.scores.append(score)
        self.n_pts.append(len(pts))
        self.times.append(time.perf_counter() - t0)
        return self.pose


# --------------------------------------------------------------------------------------------
# baseline: scan-to-scan point-to-point ICP
# --------------------------------------------------------------------------------------------
class IcpOdometry:
    """Frame-to-frame ICP. Accumulates small errors, so it drifts: that is the point of SLAM."""

    def __init__(self, use_deskew=True, iters=30, reject=0.5, range_max=11.5):
        from scipy.spatial import cKDTree
        self._tree_cls = cKDTree
        self.use_deskew, self.iters, self.reject, self.range_max = use_deskew, iters, reject, range_max
        self.pose = (0.0, 0.0, 0.0)
        self.prev_pts = None
        self.prev_odom = None
        self.trajectory = []

    def update(self, ranges, angle_min, angle_increment, odom_now):
        pts, s = scan_to_points(ranges, angle_min, angle_increment, range_max=self.range_max)
        delta = g.between(self.prev_odom, odom_now) if self.prev_odom else (0.0, 0.0, 0.0)
        self.prev_odom = odom_now
        if self.use_deskew and len(pts):
            pts = deskew_fast(pts, s, delta)
        if self.prev_pts is not None and len(pts) > 10:
            tree = self._tree_cls(self.prev_pts)
            T = delta                                   # current scan frame -> previous scan frame
            for _ in range(self.iters):
                src = g.transform_points(T, pts)
                d, j = tree.query(src)
                keep = d < self.reject
                if keep.sum() < 10:
                    break
                a, b = src[keep], self.prev_pts[j[keep]]
                ca, cb = a.mean(0), b.mean(0)
                H = (a - ca).T @ (b - cb)
                U, _, Vt = np.linalg.svd(H)
                R = Vt.T @ U.T
                if np.linalg.det(R) < 0:
                    Vt[1] *= -1
                    R = Vt.T @ U.T
                t = cb - R @ ca
                step = (t[0], t[1], math.atan2(R[1, 0], R[0, 0]))
                T = g.compose(step, T)
                if abs(step[0]) + abs(step[1]) + abs(step[2]) < 1e-5:
                    break
            self.pose = g.compose(self.pose, T)
        self.prev_pts = pts
        self.trajectory.append(self.pose)
        return self.pose
