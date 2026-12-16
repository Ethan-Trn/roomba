# SLAM package index

| What | Where |
|---|---|
| **Video of the simulation** (27 s, 163 s of robot time at 6x) | `slam_results/slam_simulation.mp4` |
| Math + explanation | `SLAM_EXPLAINED.md` |
| Interview cheat sheet and Q&A | `INTERVIEW_PREP.md` |
| Gazebo files and status (untested) | `GAZEBO.md` |
| 15 graphs | `slam_results/figures/` |
| All metrics (JSON) / summary (CSV) / raw trajectories | `slam_results/metrics.json`, `slam_results/data/` |
| Full experiment log | `slam_results/experiment_log.txt` |
| Code | `src/roomba/roomba/slam/` (core: `slam.py`, simulator: `simulator.py`, ROS node: `slam_node.py`) |
| Tests | `src/roomba/test/test_slam.py` |

## Graphs

1. `01_world_and_route` the test apartment and the route
2. `02_raw_ld06_scan` one decoded LD06 scan
3. `03_map_vs_truth` final occupancy grid and overlay on the true walls
4. `04_trajectories` all methods vs ground truth
5. `05_position_error` / 6. `06_heading_error` error over time (log scale)
7. `07_summary_errors` ablation bars
8. `08_runtime_and_score` per-scan runtime and match score
9. `09_correlative_search_surface` what the scan matcher searches
10. `10_likelihood_field_and_logodds` the field and the grid internals
11. `11_pointclouds_by_pose_source` the same scans placed with odometry / ICP / SLAM poses (the best single picture)
12. `12_lidar_noise_and_parser` range noise model and CRC/byte-corruption robustness
13. `13_deskew_effect` motion distortion before and after
14. `14_map_error_histogram` map accuracy
15. `15_results_table` summary table

All results are from a Python simulation, not from the physical robot or from Gazebo.
