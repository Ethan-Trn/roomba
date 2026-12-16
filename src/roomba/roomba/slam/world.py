"""A 2D test apartment: walls are line segments, furniture is boxes and circles.

The same World is used to (a) ray-cast the simulated LD06 and (b) generate the
Gazebo SDF world, so the two always describe the same room.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class World:
    segments: np.ndarray  # (S, 4): x1, y1, x2, y2
    circles: np.ndarray   # (C, 3): cx, cy, r
    boxes: list           # [(x1, y1, x2, y2)] furniture, kept for SDF export
    walls: list           # [(x1, y1, x2, y2)] thin walls, kept for SDF export

    def raycast(self, origins, angles, max_range=np.inf):
        """First hit distance for each ray. origins (N,2), angles (N,) in the world frame.

        Returns (N,) with inf where nothing is hit within max_range.
        Ray: o + t*d.  Segment: p + u*e, u in [0,1].  Solved with 2D cross products.
        """
        o = np.asarray(origins, float)
        d = np.stack([np.cos(angles), np.sin(angles)], axis=1)
        best = np.full(len(angles), np.inf)

        p = self.segments[:, :2]
        e = self.segments[:, 2:] - p
        # cross(d, e) for every ray/segment pair -> (N, S)
        den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
        w = p[None, :, :] - o[:, None, :]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[..., 0] * e[None, :, 1] - w[..., 1] * e[None, :, 0]) / den
            u = (w[..., 0] * d[:, None, 1] - w[..., 1] * d[:, None, 0]) / den
        ok = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        best = np.minimum(best, np.where(ok, t, np.inf).min(axis=1))

        if len(self.circles):
            c = self.circles[:, :2]
            r = self.circles[:, 2]
            oc = o[:, None, :] - c[None, :, :]
            b = (d[:, None, :] * oc).sum(-1)
            cc = (oc ** 2).sum(-1) - r[None, :] ** 2
            disc = b * b - cc
            with np.errstate(invalid='ignore'):
                t = -b - np.sqrt(disc)
            ok = (disc >= 0) & (t > 0)
            best = np.minimum(best, np.where(ok, t, np.inf).min(axis=1))
        best[best > max_range] = np.inf
        return best

    def distance_to_surfaces(self, pts):
        """Distance from each (N,2) point to the nearest wall/furniture surface."""
        pts = np.asarray(pts, float)
        p = self.segments[:, :2]
        e = self.segments[:, 2:] - p
        ee = (e ** 2).sum(1)
        w = pts[:, None, :] - p[None, :, :]
        u = np.clip((w * e[None]).sum(-1) / ee[None, :], 0, 1)
        proj = p[None] + u[..., None] * e[None]
        dist = np.linalg.norm(pts[:, None, :] - proj, axis=-1).min(axis=1)
        if len(self.circles):
            dc = np.abs(np.linalg.norm(pts[:, None, :] - self.circles[None, :, :2], axis=-1)
                        - self.circles[None, :, 2]).min(axis=1)
            dist = np.minimum(dist, dc)
        return dist

    def surface_samples(self, step=0.05):
        """Points sampled along every surface (used to measure map completeness)."""
        out = []
        for x1, y1, x2, y2 in self.segments:
            n = max(2, int(np.hypot(x2 - x1, y2 - y1) / step))
            s = np.linspace(0, 1, n)
            out.append(np.stack([x1 + s * (x2 - x1), y1 + s * (y2 - y1)], 1))
        for cx, cy, r in self.circles:
            n = max(8, int(2 * np.pi * r / step))
            a = np.linspace(0, 2 * np.pi, n, endpoint=False)
            out.append(np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1))
        return np.concatenate(out)

    def clearance(self, pts):
        """Alias of distance_to_surfaces, used to check a path stays collision-free."""
        return self.distance_to_surfaces(pts)


def _box_segments(x1, y1, x2, y2):
    return [(x1, y1, x2, y1), (x2, y1, x2, y2), (x2, y2, x1, y2), (x1, y2, x1, y1)]


def make_apartment():
    """10 m x 8 m, three rooms joined by two 1 m doorways, with furniture."""
    walls = [
        (0, 0, 10, 0), (10, 0, 10, 8), (10, 8, 0, 8), (0, 8, 0, 0),  # outer
        (4.5, 0, 4.5, 2.2), (4.5, 3.2, 4.5, 8),                      # divider, door at y 2.2..3.2
        (4.5, 4.5, 7.0, 4.5), (8.0, 4.5, 10, 4.5),                   # divider, door at x 7..8
    ]
    boxes = [
        (1.0, 5.5, 3.0, 6.5),    # sofa
        (7.5, 0.8, 9.2, 1.8),    # cabinet
        (5.5, 6.5, 6.5, 7.7),    # desk
        (8.5, 5.5, 9.5, 6.5),    # shelf
    ]
    circles = [(2.0, 2.0, 0.4), (6.0, 3.2, 0.25), (4.1, 5.4, 0.15)]  # table, pillar, plant stand
    segs = list(walls)
    for b in boxes:
        segs += _box_segments(*b)
    return World(np.array(segs, float), np.array(circles, float), boxes, walls)


# Start pose and route (x, y) through all three rooms, ending back at the start so the
# map has to close a loop.
START_POSE = (1.0, 1.0, 0.0)
ROUTE = [
    (3.6, 1.0), (3.6, 7.0), (0.6, 7.3), (0.6, 4.0), (2.0, 3.4), (3.8, 2.7), (5.5, 2.7),
    (6.5, 1.2), (7.2, 2.6), (7.5, 4.0), (7.5, 5.3), (7.8, 6.0), (7.8, 7.2), (7.6, 5.4), (5.5, 5.2),
    (7.5, 5.0), (7.5, 3.2), (6.8, 2.2), (5.5, 2.7), (4.0, 2.7), (2.5, 3.6), (1.0, 3.0), (1.0, 1.0),
]
