# Gazebo simulation (written, NOT yet run)

Status: the files below were written and checked for well-formed XML and Python syntax, and the ROS 2 `slam` node was tested
against the Python simulator under real `rclpy`. **Gazebo itself was not installed on the machine where this was written
(`ros-lyrical-ros-gz-sim` was not present and installing it needs `sudo`), so the world, robot, bridge and launch file
have never been launched.** Expect some small fixes on first run. The video and graphs in `slam_results/` come from the Python simulator
(`roomba/slam/simulator.py`), not from Gazebo.

| File | What it is |
|---|---|
| `src/roomba/worlds/apartment.sdf` | Generated from `slam/world.py` (same walls, furniture and start pose as the Python sim) by `gazebo_export.py` |
| `src/roomba/models/roomba_ld06/model.sdf` | Differential-drive Roomba (r 0.17 m, wheelbase 0.235 m) + `gpu_lidar` set to LD06 numbers: 450 samples, 0.02-12 m, 10 Hz, 1 cm Gaussian noise |
| `src/roomba/config/gz_bridge.yaml` | `ros_gz_bridge`: `/scan`, `/odom`, `/clock` to ROS; `/cmd_vel` to Gazebo |
| `src/roomba/launch/gazebo_slam.launch.py` | Gazebo + bridge + static TF `base_link -> lidar` + `slam` node + route driver (+ RViz) |
| `src/roomba/roomba/slam/slam_node.py` | ROS 2 node: `/scan` + `/odom` -> `/slam/map`, `/slam/pose`, `/slam/path`, TF `map -> odom` |
| `src/roomba/roomba/slam/route_driver.py` | Publishes `/cmd_vel` to drive the same route as the Python sim |

## Run (on a machine with Gazebo)

```bash
sudo apt install ros-lyrical-ros-gz-sim ros-lyrical-ros-gz-bridge   # check names with `apt search ros-gz`
source /opt/ros/lyrical/setup.bash
pip install --target ~/venvs/slam-libs scipy            # or: sudo apt install python3-scipy
export PYTHONPATH=$HOME/venvs/slam-libs:$PYTHONPATH
cd ~/Downloads/roomba
colcon build --packages-select roomba --symlink-install
source install/setup.bash
ros2 launch roomba gazebo_slam.launch.py rviz:=true
```

In RViz set Fixed Frame `map`, add Map (`/slam/map`), Path (`/slam/path`), LaserScan (`/scan`).

## Known things to check first

* **Gazebo release names/plugins.** SDF plugin file names (`gz-sim-diff-drive-system`, `gz-sim-sensors-system`) are the Gazebo Garden+ names; confirm they match what ROS lyrical ships.
* **Odometry is perfect in Gazebo** (diff-drive plugin integrates commanded wheel motion). The Python sim adds realistic wheel error, which is what makes the odometry-vs-SLAM comparison interesting. To reproduce it, add noise to `/odom` or tilt the wheel parameters.
* **Scan start angle.** Gazebo scans start at -pi, not at the LD06's turn boundary, so the deskew time fraction `s` is slightly off. Real LD06 scans from `lidar_node.py` start at the wrap, as assumed. For Gazebo set `use_deskew` off or remap `s`.
* The existing `setup.py` entry points `laptop`/`pi` point at `roomba.topic`/`roomba.sub`, but those files live in `roomba/learning/`; that is a pre-existing issue I did not change.
* Walls in Gazebo are 10 cm thick, in the Python sim they are zero-thickness lines.
