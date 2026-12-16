"""Pure-Python simulator: a differential-drive Roomba with wheel encoders and an LD06.

It does NOT shortcut the lidar. Every range is turned into a real 47-byte LD06 packet
(`ld06.build_packet`, CRC included) so the same bytes your Pi would read from the UART can be
pushed through `PacketParser` -> `ScanAssembler` -> SLAM. Optional byte corruption exercises
the CRC check and resync logic.

Timeline: one robot step per lidar point (4500 Hz), so the robot moves while the lidar spins
and the scans contain realistic motion distortion.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from roomba.lidar import ld06
from roomba.slam.geometry import wrap

# Roomba / Create 2 numbers (iRobot OI spec)
WHEEL_DIAMETER = 0.072
TICKS_PER_REV = 508.8
METERS_PER_TICK = math.pi * WHEEL_DIAMETER / TICKS_PER_REV
WHEELBASE_NOMINAL = 0.235   # what the software believes
ROBOT_RADIUS = 0.17

SPEED_DPS = 3600            # LD06 spins at 10 Hz
POINT_RATE = ld06.POINT_RATE
STEP_DEG = SPEED_DPS / POINT_RATE   # 0.8 deg between points
PER = ld06.POINTS_PER_PACKET


@dataclass
class SimConfig:
    v_max: float = 0.30
    w_max: float = 1.2
    wheelbase_true: float = 0.250       # real wheel spacing differs from the nominal one
    scale_left: float = 1.010           # wheel-diameter errors (systematic)
    scale_right: float = 0.995
    slip_sigma: float = 0.01            # random multiplicative slip per 1/375 s step
    range_sigma0: float = 0.005         # lidar noise: sigma = s0 + s1 * range
    range_sigma1: float = 0.0015
    dropout: float = 0.005              # fraction of points returned as 0 (invalid)
    byte_corrupt: float = 0.003         # probability that a packet gets one random byte flipped
    max_time: float = 400.0
    seed: int = 7
    lidar_offset: tuple = (0.0, 0.0)    # lidar position in the robot frame


@dataclass
class SimResult:
    stream: list            # one bytes object per packet
    pkt_time: np.ndarray    # time (s) at the start of each packet
    true_pose: np.ndarray   # (P, 3) true pose at each packet start
    odom_pose: np.ndarray   # (P, 3) pose from wheel encoders at each packet start
    true_pts: np.ndarray    # (P*12,) true pose index is packet index; kept for rendering
    n_corrupted: int
    config: SimConfig = field(default_factory=SimConfig)


def run(world, start_pose, route, cfg=None):
    cfg = cfg or SimConfig()
    rng = np.random.default_rng(cfg.seed)
    dt = 1.0 / POINT_RATE

    # ---- 1. drive the robot: one step per lidar point --------------------------------------
    x, y, th = start_pose
    ox, oy, oth = start_pose            # odometry starts aligned with the truth
    wp = 0
    left_ticks = right_ticks = 0.0
    prev_lt = prev_rt = 0
    true_xyth, odom_xyth = [], []
    steps = int(cfg.max_time * POINT_RATE)
    slip_l = 1.0 + cfg.slip_sigma * rng.standard_normal(steps)
    slip_r = 1.0 + cfg.slip_sigma * rng.standard_normal(steps)
    half_t, half_n = cfg.wheelbase_true / 2, WHEELBASE_NOMINAL
    for k in range(steps):
        true_xyth.append((x, y, th))
        odom_xyth.append((ox, oy, oth))
        if wp >= len(route):
            break
        tx, ty = route[wp]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        if dist < 0.12:
            wp += 1
            continue
        err = wrap(math.atan2(dy, dx) - th)
        w = max(-cfg.w_max, min(cfg.w_max, 2.5 * err))
        v = cfg.v_max * max(0.0, math.cos(err)) ** 3 * min(1.0, dist / 0.4 + 0.25)
        if abs(err) > 0.5:
            v = 0.0
        # true motion
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th = wrap(th + w * dt)
        # what the wheels actually travelled (true geometry + slip + wheel size error)
        dl = (v - w * half_t) * dt * cfg.scale_left * slip_l[k]
        dr = (v + w * half_t) * dt * cfg.scale_right * slip_r[k]
        left_ticks += dl / METERS_PER_TICK
        right_ticks += dr / METERS_PER_TICK
        lt, rt = round(left_ticks), round(right_ticks)    # encoders are integers
        dlm, drm = (lt - prev_lt) * METERS_PER_TICK, (rt - prev_rt) * METERS_PER_TICK
        prev_lt, prev_rt = lt, rt
        dc, dth = (dlm + drm) / 2, (drm - dlm) / half_n
        ox += dc * math.cos(oth + dth / 2)
        oy += dc * math.sin(oth + dth / 2)
        oth = wrap(oth + dth)
    true_xyth = np.array(true_xyth)
    odom_xyth = np.array(odom_xyth)

    # ---- 2. lidar: ray-cast every point from the pose at that instant ----------------------
    n_pk = len(true_xyth) // PER
    n_pts = n_pk * PER
    idx = np.arange(n_pts)
    pose = true_xyth[:n_pts]
    sensor_deg = (idx * STEP_DEG) % 360.0                    # clockwise from the front
    ang_world = pose[:, 2] - np.radians(sensor_deg)          # ccw world angle = heading - cw angle
    c, s = np.cos(pose[:, 2]), np.sin(pose[:, 2])
    origin = np.stack([pose[:, 0] + c * cfg.lidar_offset[0] - s * cfg.lidar_offset[1],
                       pose[:, 1] + s * cfg.lidar_offset[0] + c * cfg.lidar_offset[1]], 1)
    rng_true = np.empty(n_pts)
    for a in range(0, n_pts, 6000):
        rng_true[a:a + 6000] = world.raycast(origin[a:a + 6000], ang_world[a:a + 6000],
                                             ld06.RANGE_MAX_M)
    noisy = rng_true + (cfg.range_sigma0 + cfg.range_sigma1 * rng_true) * rng.standard_normal(n_pts)
    mm = np.where(np.isfinite(noisy), np.clip(noisy, 0, 12.0) * 1000, 0)
    mm[rng.random(n_pts) < cfg.dropout] = 0
    mm[(mm < 20) | (mm > 12000)] = 0
    mm = mm.astype(int)
    inten = np.clip(250 - 15 * rng_true, 20, 255)
    inten = np.where(np.isfinite(inten), inten, 0).astype(int)

    # ---- 3. pack into real LD06 packets, optionally corrupting some ------------------------
    stream, n_bad = [], 0
    for n in range(n_pk):
        a = n * PER
        start = sensor_deg[a]
        end = start + (PER - 1) * STEP_DEG
        readings = list(zip(mm[a:a + PER].tolist(), inten[a:a + PER].tolist()))
        raw = bytearray(ld06.build_packet(SPEED_DPS, start % 360.0, end % 360.0, readings,
                                          int(n * PER / POINT_RATE * 1000)))
        if rng.random() < cfg.byte_corrupt:
            raw[int(rng.integers(0, ld06.PACKET_SIZE))] ^= int(rng.integers(1, 256))
            n_bad += 1
        stream.append(bytes(raw))
    return SimResult(stream, np.arange(n_pk) * PER / POINT_RATE,
                     true_xyth[:n_pts:PER], odom_xyth[:n_pts:PER], rng_true, n_bad, cfg)
