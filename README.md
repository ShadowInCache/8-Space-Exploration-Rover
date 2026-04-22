# 8-Space-Exploration-Rover

## Overview
This project simulates an autonomous space exploration rover using **ROS 2 Jazzy** and **Gazebo Ionic (gz-sim 8)**. The rover features mapping, navigation, teleoperation, and autonomous obstacle avoidance, running in a VMware-based Ubuntu 24.04 environment. The simulation includes a Mars-like world and a custom differential-drive robot with GPU lidar and camera sensors.

---

## Features
- **Autonomous Navigation:** Bug-2 algorithm for goal-seeking and wall-following
- **SLAM Mapping:** Online mapping with `slam_toolbox`
- **Teleoperation:** WASD/arrow key control via `mars_teleop.py`
- **TF Management:** Reliable odom→base_footprint transform bridging
- **Gazebo ↔ ROS 2 Integration:** Topic bridging for sensors, control, and simulation time
- **Automatic Map Saving:** Periodic and on-demand map export

---

## Directory Structure

```
robot-v2/ros2_ws/src/space_rover_v2/
├── CMakeLists.txt
├── package.xml
├── config/
│   ├── bridge.yaml           # Gazebo ↔ ROS 2 topic mapping
│   └── slam_params.yaml      # slam_toolbox parameters
├── launch/
│   ├── gazebo.launch.py      # Gazebo + robot + bridge
│   ├── slam.launch.py        # Gazebo + SLAM + map saver
│   └── bug2_slam.launch.py   # Gazebo + SLAM + Bug-2 nav
├── scripts/
│   ├── mars_teleop.py        # Keyboard teleop
│   ├── auto_map_saver.py     # Periodic map saving
│   ├── odom_to_tf.py         # Odometry to TF bridge
│   └── bug2_navigator.py     # Bug-2 autonomous navigation
├── urdf/
│   └── rover.urdf.xacro      # Robot description (diff drive, lidar, camera)
├── rviz/
│   └── slam.rviz             # RViz config for mapping
└── worlds/
	 └── mars_world.sdf        # Mars-like simulation world
```

---

## Quickstart

1. **Build the workspace:**
	```bash
	cd robot-v2/ros2_ws
	colcon build --symlink-install --packages-select space_rover_v2
	source install/setup.bash
	```
	> Ensure all scripts in `scripts/` are executable (`chmod +x`).

2. **Launch simulation and SLAM:**
	```bash
	ros2 launch space_rover_v2 slam.launch.py
	```
	- Drive the rover manually (teleop) or use Bug-2 for autonomous navigation.

3. **Teleoperation:**
	```bash
	ros2 run space_rover_v2 mars_teleop.py
	```

4. **Autonomous navigation (Bug-2):**
	```bash
	ros2 launch space_rover_v2 bug2_slam.launch.py goal_x:=4.0 goal_y:=3.5
	```

5. **Map saving:**
	- Maps are auto-saved every 10s by `auto_map_saver.py`.
	- Trigger manual save:
	  ```bash
	  ros2 service call /auto_map_saver/save_now std_srvs/srv/Trigger {}
	  ```

---

## System Environment
- **Host:** Windows 11, Intel Iris Xe (VMware)
- **Guest:** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Ionic 8.10.0
- **GPU:** Software GL required (`LIBGL_ALWAYS_SOFTWARE=1`)

---

## Main Components

### Robot Description
- `urdf/rover.urdf.xacro`: Differential drive, GPU lidar, RGB camera

### Key Nodes & Scripts
- `mars_teleop.py`: Keyboard teleoperation
- `auto_map_saver.py`: Periodic and on-demand map saving
- `odom_to_tf.py`: Publishes odom→base_footprint TF
- `bug2_navigator.py`: Bug-2 autonomous navigation

### Launch Files
- `gazebo.launch.py`: Gazebo + robot + bridge
- `slam.launch.py`: Gazebo + SLAM + map saver
- `bug2_slam.launch.py`: Gazebo + SLAM + Bug-2 nav

### Configurations
- `config/bridge.yaml`: Gazebo ↔ ROS 2 topic mapping
- `config/slam_params.yaml`: SLAM parameters

---

## Project Context & Advanced Notes

### Stack
- **ROS 2 Jazzy** + **Gazebo Ionic (gz-sim 8)** on Ubuntu 24.04 (VMware VM)
- **GPU:** Intel Iris Xe in VMware → software GL required (`LIBGL_ALWAYS_SOFTWARE=1`)
- **Mapping:** `slam_toolbox` (online async, mapping mode)
- **Navigation:** Nav2 (`nav2_bringup`, AMCL for localisation, `slam_toolbox` owns map→odom TF)
- **Bridge:** `ros_gz_bridge` (`parameter_bridge`) via `bridge.yaml`

### Package
`space_rover_v2` at `robot-v2/ros2_ws/src/space_rover_v2/`

### Key Files
| File | Purpose |
|------|---------|
| `urdf/rover.urdf.xacro` | Robot description — DiffDrive, GPU lidar, RGB camera |
| `config/bridge.yaml` | Gazebo ↔ ROS 2 topic mapping |
| `config/slam_params.yaml` | slam_toolbox parameters |
| `config/nav2_params.yaml` | Nav2 / AMCL parameters |
| `launch/gazebo.launch.py` | Gazebo server + RSP + spawn + bridge |
| `launch/slam.launch.py` | Phase 5: Gazebo + SLAM + odom_to_tf + auto_map_saver |
| `launch/navigation.launch.py` | Phase 6: Gazebo + SLAM + Nav2 + auto_map_saver |
| `scripts/odom_to_tf.py` | Publishes odom→base_footprint TF from /odom |
| `scripts/auto_map_saver.py` | Saves /map as PGM+YAML every 10 s |
| `scripts/waypoint_navigator.py` | Sends Nav2 waypoint goals |
| `scripts/mars_teleop.py` | WASD keyboard teleop |

### Build
```bash
cd "$HOME/Downloads/MAR Project/robot-v2/ros2_ws"
colcon build --symlink-install --packages-select space_rover_v2
source install/setup.bash
```
Always use `--symlink-install`. Scripts need `chmod +x` before the first build.

---

## Architecture Rules & Best Practices

1. **slam_toolbox MUST be a LifecycleNode**
	- Use `LifecycleNode` with configure/activate events. See `slam.launch.py` and `navigation.launch.py` for the canonical pattern.
2. **odom→base_footprint TF comes from odom_to_tf.py, NOT the bridge**
	- Only `odom_to_tf.py` should publish this TF. Do NOT bridge `/tf`.
3. **bridge.yaml — what is and is not bridged**
	- `/clock` (gz→ROS), `/cmd_vel` (ROS→gz), `/odom` (gz→ROS), `/scan` (gz→ROS), `/joint_states` (gz→ROS), `/camera/image_raw` (gz→ROS), `/camera/camera_info` (gz→ROS). `/tf` is intentionally NOT bridged.
4. **Robot spawn must be delayed and elevated**
	- Spawn at `z=0.3` and delay by 3s to avoid physics issues.
5. **Restart RViz whenever the simulation is restarted**
	- Always close and reopen RViz after restarting simulation to avoid TF_OLD_DATA errors.
6. **slam_toolbox startup delay**
	- Delay slam_toolbox startup by at least 8–10s for reliable operation in VMs.
7. **TF tree**
	- `map` ← slam_toolbox (map→odom)
	  └── `odom` ← odom_to_tf.py
			└── `base_footprint` ← fixed joint (RSP via /tf_static)
				 └── `base_link`, wheels, sensors, etc.
	- slam_toolbox needs: odom→base_footprint (odom_to_tf.py) + base_footprint→lidar_link (RSP static).
8. **New scripts must be executable before colcon build**
	- `chmod +x scripts/my_script.py` before building.

---

## Recurring Errors & Fixes

**[E1] slam_toolbox never publishes /map — "No /map topic yet"**
- Cause A: Not launched as LifecycleNode. Fix: Use LifecycleNode + configure/activate events.
- Cause B: odom→base_footprint TF missing. Fix: odom_to_tf.py must be running.
- Cause C: /tf bridge entry present. Fix: Remove /tf entry from bridge.yaml.

**[E2] TF_OLD_DATA — "ignoring data from the past for frame base_footprint"**
- Cause: RViz not restarted after simulation restart. Fix: Kill and reopen RViz.

**[E3] Robot missing from Gazebo after launch**
- Cause A: Spawn races gz server startup. Fix: TimerAction(period=3.0, ...) for spawn.
- Cause B: Robot spawned at z=0.1 and sank. Fix: Spawn at z=0.3.

**[E4] executable 'odom_to_tf.py' not found on the libexec directory**
- Cause: Script not executable. Fix: chmod +x and rebuild.

**[E5] Message Filter dropping message: frame 'lidar_link' — queue is full**
- Cause: Map frame missing. Fix: Resolve E1/E2 so /map is published.

**[E6] Warning: XML Element[gz_frame_id] not defined in SDF**
- Cause: ros_gz_sim extension tag. Impact: None, safe to ignore.

---

## VM-specific Notes
- Set `LIBGL_ALWAYS_SOFTWARE=1` (done in gazebo.launch.py)
- Snap libpthread conflict: Gazebo runs headless; open GUI separately with `gz sim -g`
- Software rendering makes Gazebo startup slower — delays for slam_toolbox are calibrated for VM
- Never play rosbag files with unknown topics without `--topics` filter — PointCloud2 topics will crash the VM

---

## System Environment & Project Context

This section provides a comprehensive overview of the host and guest setup, installed software, workspace layout, and known issues for this project. Use alongside the project plan for full context.

### 1. Host Machine
| Property        | Value                                   |
|-----------------|-----------------------------------------|
| OS              | Windows 11                              |
| GPU             | Intel Iris Xe Graphics (integrated)     |
| Virtualization  | VMware Workstation                      |
| Display         | VMware virtual display (3D acceleration enabled) |

### 2. Development Environment
| Property         | Value                |
|------------------|---------------------|
| Guest OS         | Ubuntu 24.04.3 LTS  |
| Environment type | VMware Virtual Machine |
| WSL2             | Available but **not used** — Gazebo crashes on Intel Iris Xe + WSLg due to LLVM/D3D12 backend conflict |

### 3. Installed Software Versions
| Package                  | Version                | Status |
|--------------------------|------------------------|--------|
| ROS 2                    | Jazzy                  | ✅     |
| Gazebo Sim               | 8.10.0 (Ionic)         | ✅ — see note below |
| RViz2                    | Jazzy release          | ✅     |
| Nav2                     | Full suite (Jazzy)     | ✅     |
| Cartographer ROS         | Jazzy release          | ✅     |
| ros_gz bridge            | 1.0.18                 | ✅     |
| teleop_twist_keyboard    | Jazzy release          | ✅     |
| teleop_twist_joy         | Jazzy release          | ✅     |
| TurtleBot3               | Built from source (jazzy branch) | ✅ |
| Python 3                 | 3.12 (Ubuntu 24.04 default) | ✅ |

#### TurtleBot3 Packages (built from source)
All cloned from jazzy branch of ROBOTIS-GIT and built with `colcon build --symlink-install`:

- DynamixelSDK
- turtlebot3_msgs
- turtlebot3
- turtlebot3_simulations

Workspace location: `~/turtlebot3_ws`

### 4. Environment Variables (`~/.bashrc`)
```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1      # Required — fixes Gazebo flickering on Intel Iris Xe
```

### 5. Version Corrections vs Project Plan
The project plan (`mar_robot_project_plan.docx`) was written targeting Gazebo Harmonic. This environment uses Gazebo Ionic (Sim 8) instead. Here is what changed and what it means:

#### 5.1 Gazebo Version
| Item           | Project Plan says         | Actual on this system |
|----------------|--------------------------|----------------------|
| Gazebo version | Harmonic (gz-sim 7.x)    | Ionic (gz-sim 8.10.0) |
| Why different  | Plan written for Harmonic | ROS Jazzy vendor package (gz_sim_vendor) ships gz-sim8 (Ionic) as of early 2026 |
| Impact         | None — fully compatible   | ros_gz bridge, Nav2, Cartographer all work with Ionic |

#### 5.2 Gazebo Installation Method
The project plan installs Gazebo via `sudo apt-get install gz-harmonic` from the OSRF repository. On this system, Gazebo is installed via ROS Jazzy vendor packages (`ros-jazzy-gz-sim-vendor` etc.) which bundle Ionic internally. **Do not attempt to reinstall gz-harmonic separately — it will conflict.**

#### 5.3 Plugin Names (Ionic vs Harmonic)
In Gazebo Ionic, some plugin filenames differ from Harmonic. Use these in your URDF `<gazebo>` blocks:

| Plugin                  | Harmonic name (plan)         | Ionic name (use this)           |
|-------------------------|------------------------------|---------------------------------|
| Differential drive      | libgazebo_ros_diff_drive.so  | gz-sim-diff-drive-system        |
| LIDAR / Ray sensor      | libgazebo_ros_ray_sensor.so  | gz-sim-sensors-system           |
| Camera                  | libgazebo_ros_camera.so      | gz-sim-sensors-system           |
| Joint state publisher   | (not mentioned)              | gz-sim-joint-state-publisher-system |

#### 5.4 Robot Spawning Command
The project plan uses:
```bash
ros2 run ros_gz_sim create -file robot.urdf -name my_robot
```
On ROS Jazzy + Ionic this is correct — `spawn_entity.py` (from older Humble tutorials) does not work here.

#### 5.5 TurtleBot3 Gazebo Launch
The project plan references `turtlebot3_gazebo` launch files. On this system these use the new Gazebo (Ionic) via ros_gz, not Gazebo Classic. The launch commands are the same but the underlying simulator is different.

### 6. Known Issues & Workarounds
| Issue                              | Cause                                         | Fix |
|-------------------------------------|-----------------------------------------------|-----|
| Gazebo world flickering on launch   | Intel Iris Xe + VMware OpenGL conflict        | export LIBGL_ALWAYS_SOFTWARE=1 (already in .bashrc) |
| WSL2 not used                       | Gazebo crashes on Iris Xe + WSLg (LLVM/D3D12 error) | Use VMware VM instead |
| ros2 --version not recognized       | ROS 2 CLI does not implement --version flag   | Use printenv ROS_DISTRO or cat /opt/ros/jazzy/package.xml \| grep version |
| VM performance slow                 | Iris Xe is integrated GPU, shared with host   | Use lightweight Gazebo worlds; keep LIBGL_ALWAYS_SOFTWARE=1 |

### 7. Workspace Layout
```
~
├── turtlebot3_ws/
│   ├── src/
│   │   ├── DynamixelSDK/
│   │   ├── turtlebot3_msgs/
│   │   ├── turtlebot3/
│   │   └── turtlebot3_simulations/
│   ├── build/
│   ├── install/
│   └── log/
└── robot_ws/              # To be created in Phase 3
		└── src/
				└── my_robot_description/
```

### 8. Phase 1 Validation Command
To confirm the full stack works end-to-end before starting Phase 2:

**Terminal 1 — Launch Gazebo with TurtleBot3**
```bash
ros2 launch turtlebot3_gazebo empty_world.launch.py
```

**Terminal 2 — Verify topics**
```bash
ros2 topic list
```

**Expected topics:**
- /scan
- /odom
- /cmd_vel
- /tf
- /tf_static

### 9. Quick Reference — Useful Commands
```bash
# Check ROS distro
printenv ROS_DISTRO

# Check Gazebo version
gz sim --version

# List all ROS packages
ros2 pkg list

# View TF tree (save to frames.pdf)
ros2 run tf2_tools view_frames

# Save map after SLAM
ros2 run nav2_map_server map_saver_cli -f ~/map

# Send navigation goal programmatically
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
	"{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.5, z: 0.0}, orientation: {w: 1.0}}}}"
```

*Last updated: April 2026 | ROS 2 Jazzy | Gazebo Ionic 8.10.0 | Ubuntu 24.04.3 LTS*


---

## License
MIT