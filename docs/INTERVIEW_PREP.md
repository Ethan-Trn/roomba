# Interview prep: Roomba + LD06 LiDAR SLAM

Read `SLAM_EXPLAINED.md` once, then use this as the cheat sheet. Open `slam_results/figures/` while you read.

## Be straight about what you did (this matters more than any algorithm)

* The LD06 driver (`ld06.py`: CRC, resync, scan assembly), the Roomba OI driver, the Pi/laptop split and the ROS 2 setup are **your** project.
* The SLAM, simulator and graphs were generated with AI assistance and verified in **simulation only**. Before Friday:
  read `slam/slam.py` (about 300 lines) until you can explain every function without looking, and run the commands in section 14 of
  `SLAM_EXPLAINED.md` once yourself. If asked "did you write this?", the honest and strong answer is:
  *"I built the sensor driver and robot; I used an AI assistant to help implement and test the SLAM, and I can walk you through the
  math and the code. I validated it in simulation and haven't run it on the robot yet."* Do not claim hardware results you don't have.
* Best thing you can do before Friday: run the real LD06 on the robot, record a `/scan` bag, and replay it through `slam_node`.
  Even one real map screenshot is worth more than all the simulated graphs.

## 60-second pitch

"I have a Roomba base with an LD06 2D lidar on a Raspberry Pi. A Pi node decodes the LD06's UART packets (CRC-8, resync after
corruption) and publishes `LaserScan`; the laptop does the heavy work. I implemented 2D SLAM: wheel odometry predicts the pose,
I deskew each scan for the motion during the 0.1 s lidar rotation, then match it against a log-odds occupancy grid with
correlative scan matching on a likelihood field, then update the map. In simulation over a 44 m, 3-room route, wheel odometry drifted
7 m and 118 degrees; my SLAM stayed at 3.2 cm RMSE and about 1 degree, running at about 70 ms per scan on one laptop core, with a map
that is 84% precise within 10 cm. Ablations showed deskewing mattered a lot (map precision 46% without it) and that scan-to-scan
ICP drifts to 0.76 m RMSE. Next step is a pose graph with loop closure and running on the real robot."

## Likely questions and answers

**What is SLAM and why do you need it?** Estimate the robot's pose and a map at the same time. Odometry drifts without bound; the map
provides an absolute reference, and good poses are needed to build a consistent map: a chicken-and-egg problem solved jointly.

**Why a LiDAR for this?** Direct, accurate range measurements, independent of lighting, no scale ambiguity (unlike monocular camera).
LD06: 360 deg, 10 Hz, 450 points per turn, up to 12 m, cheap.

**How does the LD06 protocol work?** 47-byte packet: header 0x54, length byte 0x2C, speed, start angle, 12 (distance, intensity) points,
end angle, timestamp, CRC-8. Angles interpolate linearly between start and end. 230400 baud. CRC-8 polynomial 0x4D over the first 46 bytes.
Resync: if CRC fails, drop one byte and search for the next header.

**Why does the LD06 scan need "deskewing"?** One turn takes 0.1 s; at 1 rad/s the robot turns 5.7 deg during it, so walls bend (fig 13).
I assume constant twist and move each point to the end-of-scan frame using the SE(2) exp/log maps. Ablation: map precision 46% -> 84%.

**What is a log-odds occupancy grid? Why log-odds?** Each cell stores `log(p/(1-p))`. Bayes' update becomes addition, clamping keeps
cells able to change, and there are no probabilities near 0 or 1 to underflow.

**Explain your scan matcher.** Build a likelihood field (distance transform of occupied cells, Gaussian-shaped). Score a pose by the mean
field value at the scan points. Search a window around the odometry prediction (coarse 4 cm / 0.5 deg then fine 1 cm / 0.125 deg) and
pick the maximum, minus a quadratic penalty for deviating from odometry. It's correlative scan matching (Olson).

**Why brute-force search instead of ICP or Gauss-Newton?** Global within the window (no local minima), no correspondences, and
cheap enough in numpy (about 3000 coarse poses x 300 points). Downside: cost grows with window size and resolution. Gradient methods (Hector SLAM)
are faster but can get trapped in local minima.

**ICP vs your approach?** ICP is local, needs initial guess and correspondences, and scan-to-scan matching accumulates error: 0.76 m RMSE vs
0.032 m. Scan-to-map ties each scan to everything seen before.

**What is the odometry prior doing mathematically?** MAP estimate: posterior ~ likelihood(scan | pose, map) x prior(pose | odometry). The
quadratic penalty is the negative log of a Gaussian prior. It disambiguates degenerate geometry (corridor).

**Where does your SLAM fail?** Featureless corridors (slides along it), symmetric rooms (wrong match), many moving people,
glass/mirrors, very fast rotation (window too small), and no loop closure optimisation, so past errors are never fixed.

**Do you do loop closure?** Implicitly: scan-to-map matching re-aligns when revisiting. Not explicit pose-graph optimisation. Real systems (Cartographer, slam_toolbox) use submaps + a pose graph
and branch-and-bound matching for global loop-closure search.

**What does the pose graph optimisation look like?** Nodes are poses `x_i`; each odometry/loop-closure edge gives a relative-pose measurement `z_ij` with
information matrix `Omega_ij`; minimise `sum e_ij^T Omega_ij e_ij`, with `e_ij = log(z_ij^-1 (x_i^-1 x_j))`, by Gauss-Newton / Levenberg-Marquardt (g2o, Ceres, GTSAM).

**Compare with EKF-SLAM / particle filter (GMapping) / graph SLAM?** EKF: landmarks, O(n^2), linearisation errors. Particle filter (GMapping): each
particle carries a map; works but memory-heavy and particle depletion. Graph SLAM: modern standard; sparse optimisation; revisable. Mine is a
"scan-to-map front end" like Hector/Cartographer's local SLAM without a back end.

**How accurate was it, and how did you measure it?** ATE RMSE 3.2 cm (ground truth from the simulator), heading 1.0 deg, RPE 1.8 cm per second;
map: mean 5.4 cm / median 2.5 cm to the true surface, precision 84%, completeness 86%. Caveat: simulated, with my own noise model.

**Why is odometry's RPE lower than SLAM's if SLAM is better?** Odometry is excellent over short windows (0.3 cm/s) but drifts globally;
SLAM trades a little local smoothness (matching jitter at 5 cm grid / 1 cm search) for bounded global error. Always report both ATE and RPE.

**What would you do on the real robot?** Check timestamps (UART packets arrive in bursts; use packet timestamps), calibrate the wheelbase and wheel diameters (in my sim
a 6% wheelbase error plus 1% wheel-size errors left the odometry heading 118 deg off after 163 s), measure the lidar's mounting offset, filter min range (robot's own body) and mixed pixels, tune sigma / weights.

**How would you calibrate odometry?** Drive a 2 m straight line and a 360 deg in-place spin, compare encoder estimate with truth (tape / lidar wall distance); fix wheel diameter scale and wheelbase.

**Complexity / real-time?** About 70 ms/scan on one core with 300 matched points, 10 Hz budget 100 ms. Cost per scan: coarse `11x11x25 x N` lookups + EDT over the grid (`O(cells)`).
Grid 480 x 440 cells. For larger maps: submaps, only update the field locally.

**Why 5 cm resolution?** Trade-off: LD06 noise ~1 cm, wall accuracy needs; finer grids cost memory and matching. 5 cm is typical for indoor 2D mapping.

**What is the SE(2) exp/log and why use it?** Lie group of planar rigid motions. exp maps a twist (vx, vy, w) to the pose reached by following it for one second; used to interpolate the
robot pose along the scan (deskew) without the error you get from interpolating x, y and theta independently.

**What is the data association problem?** Deciding which measurement belongs to which map feature. ICP does it by nearest neighbour (can be wrong); correlative matching avoids it by scoring the
whole scan against a field.

**What would you improve next?** (1) Run on the real robot and a recorded bag. (2) Submaps + pose graph + loop closure (or use slam_toolbox with my LD06 node and compare). (3) Covariance from the score
surface (fig 09 shows its shape). (4) Growable map. (5) Dynamic-object filtering. (6) Fuse an IMU.

**ROS 2 questions.** Topics `/scan` (LaserScan, sensor-data QoS), `/odom` (Odometry), `/slam/map` (OccupancyGrid, transient-local so late subscribers get it). TF tree `map -> odom -> base_link -> lidar`;
SLAM publishes `map -> odom` (= SLAM pose (+) inverse(odom pose)) so odometry stays smooth and the map correction is a separate, slowly-varying transform. Pi/laptop split with a shared `ROS_DOMAIN_ID` (67).

**Why `map -> odom` and not `map -> base_link` directly?** TF is a tree; `odom -> base_link` is already published by odometry. SLAM publishes the correction between them.

**Why simulate first?** Ground truth for exact error numbers, repeatability for ablations, no hardware risk. Limits: my noise model may be too kind (no glass, people, or varying surface reflectance).

## Numbers to remember

| | |
|---|---|
| Route / duration | 43.7 m, 163 s, 1633 scans |
| Odometry only | ATE RMSE 3.28 m, final 7.27 m, heading 118 deg off at the end |
| ICP | ATE RMSE 0.76 m |
| SLAM | ATE RMSE 0.032 m, heading RMSE 1.0 deg, max error 0.12 m |
| No deskew | RMSE 0.14 m, map precision 46% (vs 84%) |
| Map | mean error 5.4 cm, median 2.5 cm, p95 16.5 cm, precision 84%, completeness 86% |
| Runtime | 70 ms mean, 83 ms p95 per scan, one core |
| LD06 | 4500 pts/s, 10 Hz, 450 pts/turn, 0.8 deg, 0.02 to 12 m, 47-byte packets, CRC-8 0x4D |
| Roomba | wheelbase 0.235 m, wheel diameter 72 mm, 508.8 counts/rev |
| Grid | 5 cm cells, 480 x 440, l_occ +0.85, l_free -0.40, clamp +-4, sigma 8 cm |

## A good question to ask them

"How do you handle loop closure and map drift on your platforms: submaps and a pose graph, or something else? And how do you validate against ground truth outside simulation?"
