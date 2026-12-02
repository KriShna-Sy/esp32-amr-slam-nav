# ESP32 AMR: SLAM + Landmark Navigation on a Real Robot

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Nav2](https://img.shields.io/badge/Nav2-Regulated%20Pure%20Pursuit%20%2B%20Smac%20Lattice-blue)](https://docs.nav2.org/)
[![RTAB-Map](https://img.shields.io/badge/SLAM-RTAB--Map-green)](http://introlab.github.io/rtabmap/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

This is a physical differential-drive robot built from scratch. It maps a
10 × 10 m lab with an **OAK-D Lite** RGB-D camera, then **drives itself between
saved landmarks** while avoiding obstacles, all on ROS 2 Jazzy.

<p align="center">
  <img src="docs/images/map_3d_preview.png" width="48%"/>
  <img src="docs/images/trajectory_overlay.png" width="48%"/>
</p>

## Hardware

| | |
|---|---|
| Base | 2-wheel differential drive, 0.56 m track, 125 mm wheels, IG52 planetary gear motors |
| Drivers | 2 × IBT-2 (BTS7960) H-bridges, 20 kHz PWM |
| MCU | ESP32 with quadrature encoders (~47,000 ticks/rev (new motors)), 50 Hz `ODO,<l>,<r>,<ms>` telemetry |
| Sensor | Luxonis OAK-D Lite (stereo depth + RGB + BMI270 IMU) at 1.24 m |

## What's inside

- **Firmware** (`firmware/amr_base_pid`): closed-loop wheel-speed PID, a 250 ms command watchdog, encoder-direction fault detection and a serial debug console.
- **Serial odometry bridge** (`odom_bridge_node.py`): converts `/cmd_vel` to serial and back to `/wheel_odom`, with midpoint (RK2) pose integration and timestamp sync against serial jitter.
- **Sensor fusion**: `robot_localization` EKF fuses wheel odometry with the calibrated OAK-D IMU.
- **SLAM**: RTAB-Map RGB-D mapping and localization with loop closure. Includes 2D map export and point-cloud tools.
- **Navigation**: Nav2 with the Smac Lattice planner, the Regulated Pure Pursuit controller and voxel-layer costmaps fed by a live 3D obstacle cloud. A custom **behaviour tree** (`navigate_landmarks_bt.xml`) holds the path steady (no replan flip-flop) and recovers with clear, back-up and wait steps.
- **Landmark manager**: `save`, `goto`, `circuit` and `patrol` named landmarks, plus keepout zones and mission logging.
- **Calibration and diagnostics**: tick and odometry calibration against a tape-measured ground truth, IMU bias calibration, yaw-sign checks, motor diagnostics and costmap snapshots.

```
OAK-D Lite ──► RTAB-Map (SLAM / localization) ──► map → odom
     │                                              │
     └─ IMU ─┐                                      ▼
ESP32 ◄─serial─► odom_bridge_node ─► /wheel_odom ─► EKF ─► odom → base_link
   ▲                                                 │
   └──────────── /cmd_vel ◄── Nav2 (Smac Lattice + RPP + custom BT) ◄── landmark_manager
```

## Quick start

```bash
mkdir -p ~/mapping_ws/src && cd ~/mapping_ws/src
git clone https://github.com/KriShna-Sy/esp32-amr-slam-nav.git
cp -r esp32-amr-slam-nav/src/esp32_odom_bridge .
cd ~/mapping_ws && rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install --packages-select esp32_odom_bridge && source install/setup.bash

# 1. Map: drive one slow loop and return to the start
ros2 launch esp32_odom_bridge mapping.launch.py delete_db:=true
ros2 run esp32_odom_bridge teleop.sh
ros2 run esp32_odom_bridge save_nav_map.sh

# 2. Save landmarks
ros2 launch esp32_odom_bridge autonomous_bringup.launch.py
ros2 run esp32_odom_bridge landmark_manager save desk

# 3. Navigate
ros2 run esp32_odom_bridge landmark_manager goto desk
ros2 run esp32_odom_bridge landmark_manager patrol desk door lab --loop
```

The full command reference is in [`src/esp32_odom_bridge/README.md`](src/esp32_odom_bridge/README.md).
The engineering log covers calibration, the "radial warp" and "7 cars" ghosting
fixes, and loop-closure tuning. It is in [`docs/ENGINEERING_LOG.md`](docs/ENGINEERING_LOG.md).

### Setup notes
- The OAK-D driver runs through `oak_ros_bridge.py`, which is not in this repo. See [OAK-D bridge configuration](#oak-d-bridge-configuration) below.
- `nav2.launch.py` points `default_nav_to_pose_bt_xml` at the installed `config/navigate_landmarks_bt.xml`, so no path editing is needed.
- `scripts/start_robot.sh` sources `${MAPPING_WS:-~/mapping_ws}/install/setup.bash`. Set `MAPPING_WS` if your workspace lives elsewhere.
- Maps (`*.db`, point clouds) are not committed because they're hundreds of MB. Example landmark and keepout files are in `examples/`.

### OAK-D bridge configuration
`mapping.launch.py` and `localization.launch.py` start the camera with `<python> <bridge script>` (when `launch_camera:=true`). Both parts come from environment variables:

| Variable | Purpose | Default |
|---|---|---|
| `OAK_PYTHON` | Python interpreter with `depthai` installed | First that exists of `~/ros_oak_env/bin/python3`, `/usr/bin/python3` |
| `OAK_BRIDGE_PY` | Path to `oak_ros_bridge.py` | `~/oak_bsvkln/src/oak_bringup/src/oak_ros_bridge.py` |

```bash
export OAK_PYTHON=~/venvs/depthai/bin/python3
export OAK_BRIDGE_PY=~/my_ws/src/oak_bringup/src/oak_ros_bridge.py
ros2 launch esp32_odom_bridge mapping.launch.py
```

`oak_ros_bridge.py` lives in a separate workspace (`oak_bringup`) that is not published yet. Until it is, point `OAK_BRIDGE_PY` at your own DepthAI-to-ROS 2 bridge, or launch with `launch_camera:=false` and run a camera driver yourself. `scripts/calibrate_imu.sh` also honours `OAK_PYTHON`.

## License
MIT, see [LICENSE](LICENSE).
