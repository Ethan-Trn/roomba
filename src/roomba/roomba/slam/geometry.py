"""SE(2) helpers. A pose is (x, y, theta) with theta in radians, counter-clockwise.

compose(a, b)  = a (+) b : pose b expressed in a's frame, mapped into the parent frame.
inverse(a)     = a^-1
between(a, b)  = a^-1 (+) b : where b is, as seen from a.
"""
import math

import numpy as np


def wrap(a):
    """Wrap an angle (or array) to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), s * a[0] - c * a[1], wrap(-a[2]))


def between(a, b):
    return compose(inverse(a), b)


def exp_se2(xi):
    """Exponential map: twist (vx, vy, w) -> pose reached by following it for 1 second."""
    vx, vy, w = xi
    if abs(w) < 1e-9:
        return (vx, vy, w)
    s, c = math.sin(w), math.cos(w)
    # V = 1/w * [[sin w, -(1-cos w)], [1-cos w, sin w]]
    return ((s * vx - (1 - c) * vy) / w, ((1 - c) * vx + s * vy) / w, w)


def log_se2(p):
    """Logarithm map: pose -> twist (vx, vy, w) that reaches it in 1 second."""
    x, y, th = p
    if abs(th) < 1e-9:
        return (x, y, th)
    s, c = math.sin(th), math.cos(th)
    a, b = s / th, (1 - c) / th  # V = [[a, -b], [b, a]]
    det = a * a + b * b
    return ((a * x + b * y) / det, (-b * x + a * y) / det, th)


def transform_points(pose, pts):
    """Apply a pose to an (N, 2) array of points (robot frame -> parent frame)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    out = np.empty_like(pts)
    out[:, 0] = pose[0] + c * pts[:, 0] - s * pts[:, 1]
    out[:, 1] = pose[1] + s * pts[:, 0] + c * pts[:, 1]
    return out
