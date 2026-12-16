# 2D LiDAR SLAM on the Roomba + LD06: explanation and math

Code: `src/roomba/roomba/slam/`. Results: `docs/slam_results/`. Every number below is from `docs/slam_results/metrics.json`.

**Important honesty note.** All results come from a *Python simulation* (a simulated apartment, a simulated Roomba with
noisy wheel encoders, and a simulated LD06 that emits real LD06 byte packets). Nothing here was run on the physical robot
or in Gazebo. The Gazebo files exist but are untested (see `GAZEBO.md`). Say this plainly in the interview.

---------------------------------------------------------------------------------------------------

## 1. What problem SLAM solves

The Roomba knows how far each wheel turned (encoders) and sees the room with a LiDAR. Wheel odometry drifts: wheels slip,
wheel diameters and the wheelbase are not exactly what the software believes. After 160 s in my simulation the
odometry-only position was **7.3 m** off and the heading **118 deg** off (fig 04, 05, 11). SLAM
(Simultaneous Localisation And Mapping) uses the LiDAR to correct the pose while building the map: the map is
what stops the drift, and the corrected pose is what makes the map consistent.

## 2. Pipeline

```
LD06 UART bytes -> PacketParser (CRC8, resync) -> ScanAssembler (one 360 deg turn) -> LaserScan
                                                                                         |
wheel encoders -> odometry pose -----------------------------------------------+         v
                                                         predict -> deskew -> scan match -> update map
                                                                                         |
                                                                           pose + occupancy grid
```

Files: `ld06.py` (your protocol code, unchanged) -> `slam/slam.py` (SLAM) -> `slam/slam_node.py` (ROS 2 wrapper).

## 3. The LD06 and its data

* 47-byte packets, header `0x54 0x2C`, 12 points per packet, CRC-8 (poly 0x4D). 4500 points/s at 10 Hz -> **450 points per turn, 0.8 deg apart**.
* Range 0.02 to 12 m (datasheet accuracy is a few cm; check the datasheet for exact figures).
* Angles grow **clockwise**; ROS wants counter-clockwise: `phi = 2*pi - theta_cw`.
* A scan is cut where the sensor angle wraps past 360 deg, so the sensor angle is also the *time inside the scan*:
  `s = theta_cw / 2*pi` in [0, 1). This is used for deskewing (section 5).

A range `r` at ROS angle `phi` becomes a point in the robot frame: `p = (r cos phi, r sin phi)`.

## 4. Notation: poses in SE(2)

A pose is `T = (x, y, theta)`. Composition, inverse and relative pose (`geometry.py`):

```
T_a (+) T_b = ( x_a + cos(th_a) x_b - sin(th_a) y_b,
                y_a + sin(th_a) x_b + cos(th_a) y_b,
                th_a + th_b )
T^-1        = ( -(cos th * x + sin th * y),  sin th * x - cos th * y,  -th )
between(a,b) = a^-1 (+) b      (where b is, as seen from a)
```

A point `p` seen from the robot is in the map at `T (+) p = R(theta) p + (x, y)`.

## 5. Wheel odometry (the prediction step)

Roomba: wheel diameter 72 mm, 508.8 encoder counts per wheel revolution -> 0.4446 mm per count, wheelbase `b = 0.235 m`.
Per step, with left/right wheel travel `dl, dr`:

```
d  = (dl + dr) / 2          dtheta = (dr - dl) / b
x += d cos(theta + dtheta/2)    y += d sin(theta + dtheta/2)    theta += dtheta
```

Why it drifts: an error in `b` or in a wheel diameter becomes a *heading* error, and heading error turns into position
error that grows with distance. In my sim the real wheelbase is 0.250 m (not 0.235), one wheel is 1% big and one 0.5% small.

SLAM only uses the *relative* odometry between two scans, `delta = odom_prev^-1 (+) odom_now`. Over 0.1 s this is
accurate even when the absolute odometry is useless. That is why the prediction is
`pose_pred = pose (+) delta` and why odometry's local error (RPE, 0.3 cm per second) is actually *better* than SLAM's
(1.8 cm per second) while its global error is over 100x worse (ATE 3.3 m vs 0.03 m). Local accuracy vs global consistency is the key idea.

## 6. Motion distortion and deskewing

The LD06 needs 0.1 s per turn. If the robot rotates at 1 rad/s the last point is measured 5.7 deg away from the first:
a straight wall looks bent (fig 13). Fix: put all points of one scan in the robot frame **at the end of the scan**.

Assume constant velocity (a constant *twist*) during the scan. With `xi = log(delta)` (the SE(2) logarithm), the robot pose
at scan fraction `s` relative to the scan start is `exp(s * xi)`. A point measured then is moved to the end frame by

```
p_end = delta^-1 (+) exp(s * xi) (+) p
```

SE(2) exponential for `xi = (vx, vy, w)`, `w != 0`:

```
exp(xi) = ( (sin w * vx - (1 - cos w) * vy) / w,  ((1 - cos w) * vx + sin w * vy) / w,  w )
```
(for `w -> 0` it is `(vx, vy, 0)`). `log` is the inverse. Without deskewing the map was much worse:
map precision 46% vs 84% (fig 07/15 table; `slam_no_deskew`).

## 7. Occupancy grid (the map)

The world is a grid of 5 cm cells. Each cell stores **log-odds** `l = log(p / (1 - p))` of being occupied. Log-odds make
Bayesian updating an addition:

```
l_cell <- clip(l_cell + l_obs, -4, +4)
l_obs = +0.85  if the beam ended in the cell (p = 0.70 hit)
l_obs = -0.40  if the beam passed through the cell (p ~ 0.40 miss)
```

For each beam from the robot to its hit point, the cells along the ray (sampled every 2.5 cm, de-duplicated) get
`l_free`, the end cell gets `l_occ`. Probability is `p = 1 / (1 + e^-l)`. `l = 0` means "unknown". A cell is *drawn/evaluated
as occupied* when `l > 1.0` (about two net hits, which removes isolated speckle cells).

## 8. Scan matching: the heart of it

We want the pose `T` that makes the new scan agree with the map built so far (scan-to-**map**, not scan-to-scan).

**Likelihood field.** For every cell compute `d(c)` = distance to the nearest occupied cell (Euclidean distance transform,
scipy), then

```
F(c) = exp( - d(c)^2 / (2 sigma^2) ),   sigma = 8 cm
```

`F` is 1 on a wall and falls smoothly to 0 away from walls. It turns "is this point near a wall" into a cheap lookup
and gives a smooth, wide basin so a slightly wrong pose still scores partially.

**Objective.** For pose `T` and scan points `p_i` (i = 1..N, after deskew):

```
score(T) = (1/N) sum_i F( T (+) p_i )   -   w_xy * ||t - t_pred||^2   -   w_th * (th - th_pred)^2
```

The first term is the data term. The second is a **prior**: staying near the odometry prediction. In probabilistic terms this is
a MAP estimate: the likelihood from the lidar times a Gaussian prior from odometry (`w_xy = w_th = 0.5`). The prior resolves
ambiguity, for example in a long featureless corridor where the lidar alone cannot say how far you slid along it.

**Search (correlative scan matching, Olson 2009).** Evaluate `score` on a pose grid around `pose_pred` and take the max:

1. Coarse: +-20 cm at 4 cm steps in x and y, +-6 deg at 0.5 deg -> 11 x 11 x 25 = 3025 poses, nearest-cell lookup.
2. Fine: +-4 cm at 1 cm and +-1 deg at 0.125 deg around the winner, bilinear lookup (sub-cell precision).

Why brute force and not gradient descent or ICP: it is a *global* search in the window, so it cannot get stuck in a local
minimum inside it; it needs no point correspondences; and with numpy it takes ~70 ms per scan on one laptop core, inside the
100 ms budget at 10 Hz (fig 08). Cost: `O(poses x N)`; the window must contain the true error, which it does because the
prediction is good over 0.1 s.

After matching, the scan is inserted into the grid at the corrected pose and the field is recomputed.

## 9. Baseline: scan-to-scan ICP

Point-to-point ICP aligns the current scan to the previous one. Each iteration: for every point find the nearest neighbour
in the other scan (KD-tree), reject pairs further than 0.5 m, and solve the best rigid motion in closed form. With centroids
`a_bar, b_bar` and `H = sum (a_i - a_bar)(b_i - b_bar)^T`, take the SVD `H = U S V^T`; then

```
R = V U^T  (flip the last column of V if det R < 0),     t = b_bar - R a_bar
```

ICP is local and only ever compares neighbouring scans, so small errors accumulate: drift. Its ATE RMSE was 0.76 m.
SLAM matches against the whole map, so the error does not accumulate (0.032 m). Note: ICP's *final* error (0.18 m) is small
only by luck, because this route ends at the start; judge by RMSE.

## 10. Loop closure: what this does and does not do

When the robot returns to a place it has seen, scan-to-map matching automatically snaps onto the old walls. That is an
*implicit* loop closure and is why the error stays bounded when the path returns to the start (fig 05, 11). It is **not**
a pose graph: there is no global optimisation, so an error that has already been written into the map is never revised.
A real system (Cartographer, slam_toolbox) uses submaps + a pose graph with loop-closure constraints, solved by nonlinear
least squares `argmin_x sum || e_ij(x) ||^2_Omega`. That is the obvious next step and I say so openly.

## 11. Metrics

* **ATE** (absolute trajectory error): `sqrt(mean(|p_est - p_true|^2))`. Both start at the same pose so no alignment is needed.
* **RPE** (relative pose error) over 1 s windows: error of the *motion* between two times, ignores accumulated drift.
* **Map precision**: share of occupied cells within 10 cm of a true surface. **Completeness**: share of true surface samples within 10 cm of an occupied cell.
  (Completeness can never reach 100% because the sides of furniture facing away from the robot are never visible.)

## 12. Results (simulated, 163 s, 43.7 m path, 1633 scans)

| Method | ATE RMSE | Final err | Heading RMSE | Map precision | Map completeness | ms/scan |
|---|---|---|---|---|---|---|
| Wheel odometry only | 3.28 m | 7.27 m | 64.6 deg | - | - | - |
| Scan-to-scan ICP | 0.76 m | 0.18 m | 11.3 deg | - | - | - |
| SLAM, no deskew | 0.14 m | 0.39 m | 2.7 deg | 46% | 51% | 70 |
| SLAM, no odometry (constant-velocity guess) | 0.07 m | 0.07 m | 1.5 deg | 79% | 83% | 69 |
| **SLAM (full)** | **0.032 m** | **0.029 m** | **1.0 deg** | **84%** | **86%** | **70** |

(All trajectories and the ground truth are expressed in the frame of the first completed scan, which is SLAM's origin. An earlier
version of my evaluation used the spawn pose instead; the robot has already moved a few cm by the first scan, which added a constant
bias of about 6 cm to every SLAM number. I found it from a flat offset in the error plot and fixed it. Worth mentioning: always check
that the estimate and the ground truth share the same origin.)

Map accuracy of the full method: mean 5.4 cm, median 2.5 cm, p95 16.5 cm to the true surface (grid is 5 cm). The LD06 byte
stream had 0.3% of packets corrupted; no corrupted packet was accepted (61094 accepted + 191 CRC failures = 61285 of 61291 sent; the 6 missing
are consistent with a flipped header byte 0x54/0x2C, which `PacketParser.feed` discards during resync without incrementing `bad`, but I did not log them individually) and the
SLAM did not care (fig 12).

## 13. Limitations (know these before the interview)

1. Simulation only; real sensors have glass/black-surface artefacts, mixed pixels at edges, and moving people.
2. Fixed-size grid (24 m x 22 m); a real system grows the map.
3. No global optimisation / explicit loop closure (section 10). Scan-to-map matching can still lock onto a wrong place in
   symmetric environments (two identical rooms).
4. Constant-velocity deskewing; the scan end time is taken at the packet where the angle wrapped (error of a few ms).
5. 2D only: the lidar sees one plane.
6. Tuned on one map. The weights `w_xy, w_th`, sigma, and the search window are hand-chosen.
7. Match score is not turned into a covariance, so nothing downstream knows how uncertain the pose is.
8. Corridor degeneracy is only handled by the odometry prior, not detected.

## 14. Reproduce

```bash
pip install --target ~/venvs/slam-libs scipy imageio-ffmpeg   # numpy + matplotlib come from apt
export PYTHONPATH=src/roomba:$HOME/venvs/slam-libs
python3 -m roomba.slam.run_experiment docs/slam_results       # ~2 min, writes metrics.json + data/
python3 -m roomba.slam.make_figures   docs/slam_results       # 15 figures
python3 -m roomba.slam.make_video     docs/slam_results       # slam_simulation.mp4
python3 -m pytest src/roomba/test/test_slam.py
```
