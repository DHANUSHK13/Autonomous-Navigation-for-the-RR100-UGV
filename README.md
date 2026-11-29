# rr100_navigation

Autonomous navigation layer for the **RR100 UGV** (IAS, University of Stuttgart), built on ROS Noetic.
The package adds fused odometry (EKF), a 2D LiDAR perception pipeline, 2D SLAM (slam_toolbox, with
gmapping as a comparison method), localization on saved maps and point-to-point autonomous driving
(move_base). It sits on top of the vendor stack and does **not** modify anything under
`/opt/ros/noetic/`.

**How to use it:** the **Mode Launcher** GUI (section 5) is the recommended, user-friendly way to run
the stack. It starts and stops the right launch files and RViz for each task. The command-line approach
(section 6) is meant only as a fallback, for when the launcher does not start or a launcher function
does not work.

---

## 1. System overview

```
rr100.service (vendor base: controllers, robot_state_publisher, IMU, Ouster)
   │
   ├── localization.launch   EKF (robot_localization)       → /odom_filtered, TF odom → base_footprint
   ├── laserscan.launch      restamp_cloud.py → /ouster/points_rostime
   │                         pointcloud_to_laserscan        → /scan_raw
   │                         laser_filters                  → /scan_filtered
   │
   ├── mapping.launch        slam_toolbox (mapping)         → /map, TF map → odom
   │   OR gmapping.launch    gmapping (comparison SLAM)     → /map, TF map → odom
   │   OR slam_localization.launch  slam_toolbox on a saved .posegraph → TF map → odom
   │
   └── navigation.launch     map_server (/map_static) + move_base (global_planner or sbpl lattice + TEB)
                             point_goal.py (RViz "Publish Point" → move_base goal)
```

TF chain: `map → odom → base_footprint → base_link → sensors`.

Key facts about this robot:

| Item | Value |
|---|---|
| TF root | `base_footprint` (not `base_link`) |
| `odom → base_footprint` | published by the **EKF**; the steering controller has `enable_odom_tf: false` |
| LiDAR | Ouster, 32 × 1024, 10 Hz, frame `os_sensor` |
| IMU | Phidgets Spatial behind a UM7-compatible topic (`/imu/um7/data`); orientation unreliable → yaw rate only |
| EKF inputs | wheel odometry `vx` + `vy` (vy = 0 non-holonomic constraint) and IMU yaw rate |
| Velocity input | move_base → `/cmd_vel` → twist_mux input "external" (priority 1); joystick (10) overrides; e-stop lock (255) blocks all |

---

## 2. Package layout

```
rr100_navigation/
├── config/
│   ├── ekf.yaml                          EKF sensor fusion
│   ├── pointcloud_to_laserscan.yaml      3D cloud → 2D scan
│   ├── laser_filters.yaml                scan denoising
│   ├── slam_toolbox_mapping.yaml         pose-graph SLAM (mapping)
│   ├── slam_toolbox_localization.yaml    localization on a saved posegraph
│   ├── gmapping.yaml                     particle-filter SLAM (comparison)
│   ├── move_base.yaml, costmap_common.yaml, global_costmap.yaml, local_costmap.yaml
│   ├── teb_local_planner.yaml, teb_lattice_overrides.yaml
│   ├── sbpl_lattice_planner.yaml, rr100_lattice.mprim
│   └── launcher.yaml                     Mode Launcher settings
├── launch/
│   ├── localization.launch   laserscan.launch   mapping.launch   gmapping.launch
│   ├── slam_localization.launch          navigation.launch
├── scripts/
│   ├── rr100_launcher.py + launcher_core/  Mode Launcher GUI
│   ├── restamp_cloud.py                  re-stamps Ouster clouds onto ROS time
│   ├── point_goal.py                     clicked point → move_base goal
│   ├── gen_mprim_rr100.py                generates rr100_lattice.mprim
│   └── publish_bag_static_tf.py          static TF for bag replay
├── rviz/navigation.rviz
├── maps/      <name>.pgm / .yaml / .posegraph / .data   (e.g. lab, hall2)
└── bags/      recorded reference bags + <bag>_metadata.yaml
```

---

## 3. Installation

### 3.1 Prerequisites

- Ubuntu 20.04 (amd64) with ROS Noetic (factory-installed on the RR100).
- The manufacturer-provided vendor workspace, started at boot by `rr100.service`. Its exact name and
  path can differ between robots; check which workspace the service uses with:

  ```bash
  systemctl cat rr100.service
  ```

- Internet access on the robot for `apt`. The onboard Teltonika RUT955 cannot join eduroam
  (WPA2-Enterprise); use Windows Internet Connection Sharing over a LAN cable, or a wired network jack
  on the router's WAN port.

### 3.2 Register the ROS apt repository (only if `apt` cannot find `ros-noetic-*` packages)

The factory image ran ROS but had no ROS apt source configured. Check first:

```bash
apt-cache policy ros-noetic-slam-toolbox
```

If it says *Unable to locate*, add the repository:

```bash
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros-latest.list'
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | sudo apt-key add -
sudo apt update
```

`NO_PUBKEY` warnings for `dl.google.com/chrome` and `librealsense.intel.com` are unrelated and can be ignored.

### 3.3 Install the required packages

**Sensing, localization and mapping:**

```bash
sudo apt install -y \
  ros-noetic-robot-localization \
  ros-noetic-laser-filters \
  ros-noetic-slam-toolbox \
  ros-noetic-gmapping \
  ros-noetic-map-server
```

**Autonomous navigation (move_base and planners):**

```bash
sudo apt install -y \
  ros-noetic-move-base \
  ros-noetic-amcl \
  ros-noetic-global-planner \
  ros-noetic-navfn \
  ros-noetic-teb-local-planner \
  ros-noetic-sbpl-lattice-planner
```

`move_base` pulls in `nav_core`, `costmap_2d` and `base_local_planner` automatically.

**Mode Launcher GUI:**

```bash
sudo apt install -y python3-pyqt5
```

**Already present on the vendor image (no action needed):** `pointcloud_to_laserscan`, `tf2_ros`,
`tf2_geometry_msgs`, `actionlib`, `actionlib_msgs`, `move_base_msgs`, `twist_mux`, the Ouster driver,
`robot_state_publisher` and the RR100 controllers.

#### Known issue: move_base crashes on start (exit -11 / `CreateClassException`)

Installing move_base fetches the current `move_base`/`global_planner` (1.17.3) while the image still
carries older `costmap_2d`/`nav_core` (1.17.1). Upgrade only those packages, not the whole system:

```bash
sudo apt-get install --only-upgrade \
  ros-noetic-costmap-2d ros-noetic-nav-core ros-noetic-voxel-grid \
  ros-noetic-costmap-converter ros-noetic-move-base-msgs
```

Do **not** run a full `apt upgrade`; many vendor ROS packages are deliberately left at their factory versions.

#### Verify

```bash
source /opt/ros/noetic/setup.bash
for p in robot_localization laser_filters slam_toolbox gmapping map_server \
         move_base amcl global_planner navfn teb_local_planner sbpl_lattice_planner; do
  rospack find $p
done
```

Each line must print a path under `/opt/ros/noetic/share/`.

> `apt` only *adds* unmodified upstream packages to `/opt/ros/noetic/`; no vendor `rr100_*` file is
> changed. If a package's source ever has to be modified, check it out into `<your_ws>/src/` and
> rebuild there; the workspace overlays the `/opt` version.

### 3.4 Build the workspace

In this README, `<your_ws>` is a placeholder for **your own catkin workspace** (for example
`~/catkin_ws`). Replace it with your directory in every command, and source that workspace in each
new terminal.

Place `rr100_navigation` in `<your_ws>/src/`. If your workspace is a copy of the vendor workspace, the
copied `build/` and `devel/` folders contain stale paths, so the first build must be clean:

```bash
cd <your_ws>
rm -rf build devel
catkin_make
source devel/setup.bash
rosdep install --from-paths src --ignore-src -r -y   # should report all rosdeps installed
```

Source **only** `<your_ws>/devel/setup.bash`; do not also source the vendor workspace in the same shell,
otherwise packages are found twice. Add it to `~/.bashrc` if desired:

```bash
echo "source <your_ws>/devel/setup.bash" >> ~/.bashrc
```

New Python scripts need `chmod +x` and an entry in `catkin_install_python(...)` in `CMakeLists.txt`,
followed by `catkin_make`.

### 3.5 Launcher permission (one-time)

The launcher starts and stops `rr100.service` itself, which needs a sudoers rule that allows
passwordless `systemctl start/stop/restart rr100.service`. Create it with `visudo`:

```bash
sudo visudo -f /etc/sudoers.d/rr100_launcher
```

---

## 4. Working on the robot

- Connect with MobaXterm → SSH. Start **every** terminal inside `tmux` so mapping, recording and
  navigation survive a dropped connection; close the tmux sessions before leaving.
- **Never kill or replace nodes started by `rr100.service`** (Ouster, controllers, IMU,
  robot_state_publisher). They share one launch graph, and killing one has taken the whole base down.
  Everything in this package layers on top of the base without touching it.
- If `/odom_filtered` or `/scan_filtered` go silent, the base has most likely dropped:
  `sudo systemctl restart rr100.service`.

---

## 5. Using the stack with the Mode Launcher (recommended)

The Mode Launcher is a PyQt5 GUI that runs on the robot. It brings the base up if it is offline, starts
the launch files and RViz needed for the chosen mode, warns when a pipeline topic (e.g. `/odom_filtered`)
is not up, and closes everything it started once a function is finished.

### 5.1 Start the launcher

From a sourced shell (inside tmux, with X forwarding in MobaXterm):

```bash
rosrun rr100_navigation rr100_launcher.py
```

### 5.2 Modes

| Mode | What it does |
|---|---|
| **Map a new area** | Starts EKF, scan pipeline and slam_toolbox mapping plus RViz; optionally records a rosbag. Drive with the joystick, then save the map (including `.posegraph`) from the GUI. |
| **Navigate** | Choose a saved map (only maps with a `.posegraph` are listed); the launcher starts localization and move_base and opens RViz. Click a target with **Publish Point** and the robot drives there. |
| **Offline replay** | Loads a recorded bag and builds a map with gmapping. Stops `rr100.service` during the replay and restores it afterwards. |
| **System check** | Shows whether base, EKF and scan pipeline are up, with an EKF panel of inputs and outputs. |
| **Maps & bags** | Library of saved maps and recorded bags with their metadata. |

Tips for good results:
- Mapping: no people walking through the scene; return to the start point so the loop closes.
- Navigate: localization starts at the pose where the map was started. If the robot stands elsewhere,
  set **2D Pose Estimate** in RViz and drive about 1 m before sending a goal. The joystick overrides
  the robot while used; the goal resumes after release.

### 5.3 Leftover processes after a dropped connection

On start, the launcher checks for processes left from an earlier session and offers **Take over** or
**Stop all**; the Home page also has a **Check for leftovers** button. Without opening a window:

```bash
rosrun rr100_navigation rr100_launcher.py --list            # show launcher-owned processes
rosrun rr100_navigation rr100_launcher.py --stop-all --yes  # stop them
```

If the launcher itself does not start or a mode fails, stop the leftovers by hand and use the
command-line approach in section 6:

```bash
pkill -INT -f "roslaunch rr100_navigation"
pkill -INT -x rviz
rosnode cleanup
```

---

## 6. Command-line approach (fallback)

Use this only if the launcher is not working. Each command runs in its own tmux window.

### 6.1 Start the base and check it

```bash
sudo systemctl start rr100.service     # wait ~20–30 s
rostopic hz /rr100_steering_controller/odom        # ~30 Hz
rosrun tf tf_echo base_footprint os_sensor         # resolves to ≈ [0.031, 0, 0.734]
```

### 6.2 Sensing and localization (always needed)

```bash
roslaunch rr100_navigation localization.launch     # EKF
roslaunch rr100_navigation laserscan.launch        # scan pipeline
```

Expected: `/odom_filtered` ~30 Hz, `/ouster/points_rostime` and `/scan_filtered` ~10 Hz.

`laserscan.launch` contains `restamp_cloud.py`: the vendor Ouster stamps clouds with sensor uptime,
not wall-clock time, which otherwise makes every TF lookup fail. The node re-stamps the clouds without
touching the vendor driver.

RViz:

```bash
rviz -d $(rospack find rr100_navigation)/rviz/navigation.rviz
```

The large magenta ellipse that may appear is the covariance of `/odom_filtered`; hide it via
*Odometry → Covariance*.

### 6.3 Map a new area (slam_toolbox)

```bash
roslaunch rr100_navigation mapping.launch
# optional: record a bag in another tmux window
rosbag record -O <your_ws>/src/rr100_navigation/bags/<name>.bag \
  /tf /tf_static /odom_filtered /rr100_steering_controller/odom /imu/um7/data \
  /scan_filtered /ouster/points_rostime /joint_states
```

Save the map. The `.pgm/.yaml` is for display and navigation; the `.posegraph` is what localization loads,
and `map_saver` **cannot** produce it.

```bash
cd <your_ws>/src/rr100_navigation/maps
rosrun map_server map_saver -f <name>
rosservice call /slam_toolbox/serialize_map "filename: '$(pwd)/<name>'"
```

> Run only one SLAM node at a time; slam_toolbox and gmapping both publish `map → odom`.
> Adjust the recorded topic list to your needs; check an existing bag with `rosbag info`.

### 6.4 Localize on a saved map

```bash
roslaunch rr100_navigation slam_localization.launch map:=lab     # or map:=hall2
```

If your copy of `slam_localization.launch` has no `map` argument, set `map_file_name` in
`config/slam_toolbox_localization.yaml` by hand (e.g. `maps/lab` or `maps/hall2`).
After **2D Pose Estimate**, drive about 1 m; a standing robot is not scan-matched.

### 6.5 Autonomous point-to-point driving

Start order:

```bash
sudo systemctl start rr100.service
roslaunch rr100_navigation localization.launch
roslaunch rr100_navigation laserscan.launch
roslaunch rr100_navigation slam_localization.launch map:=lab
roslaunch rr100_navigation navigation.launch map:=lab               # planner:=grid (default)
# or: roslaunch rr100_navigation navigation.launch map:=lab planner:=lattice
rviz -d $(rospack find rr100_navigation)/rviz/navigation.rviz
```

- Check the localization (scan on map walls) before sending a goal.
- **Publish Point** in RViz → click the target; the robot drives there, heading along the direction
  robot → point. A new click replaces the current goal. **2D Nav Goal** also works.
- Cancel the goal:

  ```bash
  rostopic pub -1 /move_base/cancel actionlib_msgs/GoalID -- {}
  ```

Planner options:

| `planner:=` | Global planner | Notes |
|---|---|---|
| `grid` (default) | global_planner | Reliable in open space; struggles with turns in narrow corridors |
| `lattice` | sbpl_lattice_planner with `rr100_lattice.mprim` | Car-like motion primitives (no in-place turns); better direction changes, still hit-or-miss in narrow corridors |

Local planner is TEB in car-like mode (minimum turning radius 0.60 m, footprint 0.92 × 0.66 m).
In-place rotation recoveries are disabled because the robot cannot turn on the spot.

### 6.6 Offline mapping from a bag (gmapping)

First create an input bag without slam_toolbox's `map → odom` and without the point cloud
(the raw bag stays untouched):

```bash
rosbag filter <name>.bag <name>_gmapping_input.bag \
  "topic != '/ouster/points_rostime' and not (topic == '/tf' and m.transforms[0].header.frame_id == 'map')"
```

Replay procedure:

```bash
sudo systemctl stop rr100.service
rosnode list            # "Unable to communicate with master" → start roscore
                        # only /rosout listed → a master already runs, do not start roscore
rosparam set use_sim_time true

# 1. publish all static transforms from the bag as ONE latched message (start this FIRST)
rosrun rr100_navigation publish_bag_static_tf.py <path>/<name>_gmapping_input.bag

# 2. start gmapping (fresh for each run)
roslaunch rr100_navigation gmapping.launch

# 3. play the bag; /tf_static is remapped so it does not overwrite step 1
rosbag play --clock <path>/<name>_gmapping_input.bag /tf_static:=/tf_static_bag

# 4. after the bag reports Done.
rosrun map_server map_saver -f <name>_gmapping_runN
```

A working run prints `Registering First Scan` within a few seconds. Restore afterwards:

```bash
rosparam set use_sim_time false      # if the master was already running before
sudo systemctl start rr100.service
```

Why the static-TF step: the bags hold `/tf_static` as several separate messages, and on replay the
latched topic only keeps the last one, so `base_link` loses its parent and gmapping drops every scan.

---

## 7. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| slam_toolbox builds no map; `rostopic info /scan_filtered` shows no subscribers | Config loaded inside the `<node>` → params land in `/slam_toolbox/slam_toolbox/*`, node runs on defaults | Load `slam_toolbox_mapping.yaml` at global launch scope (as in `mapping.launch`) |
| `LaserRangeScan contains 1025 range readings, expected 1024` | ±π scan range gives one beam too many | `angle_max: 3.135456750` in `pointcloud_to_laserscan.yaml` |
| No map, TF "Can't transform" errors on scans | Ouster cloud stamped with sensor uptime | Use `/ouster/points_rostime` from `laserscan.launch` |
| Two parents for `base_footprint` / TF conflicts | Another node also publishing `odom → base_footprint` | Only the EKF publishes it; keep `enable_odom_tf: false` |
| gmapping: `MessageFilter [target=odom]: Dropped 100.00%` | Static TF incomplete on replay | Start `publish_bag_static_tf.py` first and remap `/tf_static:=/tf_static_bag` |
| `TF_REPEATED_DATA ... odom` during gmapping | gmapping's own `map → odom` | Harmless |
| move_base exit -11 / `CreateClassException` | navigation package version mismatch | Targeted `--only-upgrade` (section 3.3) |
| Localization pose looks off after 2D Pose Estimate | Standing robot is not scan-matched | Drive ~1 m after setting the estimate |
| Heading of `/odom_filtered` drifts while standing (~2°/min) | Uncorrected gyro bias with yaw-rate fusion | Expected; `map → odom` from SLAM corrects it |
| Wrong/nonexistent map loaded | `map_file_name` in `slam_toolbox_localization.yaml` | Use `map:=` or correct the path |
| Launcher refuses to start a mode: "already running outside the launcher" | Leftovers from an earlier session | Section 5.3 |

---

## 8. Known limitations

- Wheel odometry over-reports distance by about 6 % (correction factor ×0.9356 from calibration).
- The steering does not return exactly to zero (±0.77° history-dependent residual, −0.31° right bias).
- The controller's wheelbase (0.6 m) differs from the real one (0.5 m), so the robot turns tighter
  than commanded; the robot also drives at roughly half the commanded speed. Both affect navigation
  in tight corridors.
- `/boot` on rr-100-08 was reported full; flag to the robot maintainer before installing kernel updates.
