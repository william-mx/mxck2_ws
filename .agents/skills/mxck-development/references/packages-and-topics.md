# Packages, commands and topics

This map describes `orin_ws`. Inspect current launch files, `setup.py` entrypoints
and configs before editing. The MCU firmware is external to these ROS packages;
its topics depend on that car's firmware/hardware. No MCU firmware is flashed by
the workspace setup or image build.

## Ownership

| Package under `src/` | Responsibility / useful entrypoint |
| --- | --- |
| `mxck_run` (parent repo) | Root launch, RealSense selections, Foxglove topic whitelist, fixed TF, recording/image export |
| `vehicle_control` (parent repo) | Shared micro-ROS startup; RC → Joy → Ackermann → VESC; control/servo calibration in `config/` |
| `light_control` (submodule) | `LightingControl` publishes the MCU arrays; slow `switch_lights_on` demo; `lights_example_launch.py` waits 10 s after MCU startup |
| `pdc_visualization` (submodule) | USS → `/pdc` PointCloud2 using fixed USS frames and positive centimetre readings; index map in `config/uss_mapping.yaml` |
| `mxck_interfaces` (submodule) | Custom interfaces including `srv/SetMode` and Python client utilities |
| `drive_manager` (submodule) | Select command source and clamp speed using `/speed_limit`; `manager_launch.py` |
| `odometry` (submodule) | Ackermann and RealSense IMU pose/path estimates; `ackermann_odometry_launch.py`, `imu_odometry_launch.py` |
| `pilotnet` (submodule) | Camera inference through TensorRT/PyCUDA; `pilotnet_launch.py`; engine build via `python -m pilotnet.build_engine MODEL.onnx` |
| `yolo_vision` (submodule) | Camera → detections, label mapping and annotated compressed images; `yolo_launch.py` |
| `vision_speed_guard` (submodule) | Detection/label policy → speed limit; `vision_drive_all_launch.py` integrates detection/control |
| `smart_parking` (submodule) | USS, RC and Ackermann pose → parking commands/status; `smart_parking_launch.py` |

Manufacturer drivers live in `/opt/vendor_ws/install`: `micro_ros_agent`,
`realsense2_camera`, `realsense2_description`, `rplidar_ros` and the VESC stack
(`vesc_driver`, `vesc_msgs`, `vesc_ackermann`). ROS Jazzy packages live under
`/opt/ros/jazzy`. `ros2_pydata`, CUDA/torch/TensorRT/PyCUDA/Ultralytics belong to
the image's `/opt/venv`; do not pip-install them onto the Jetson host.

## Aliases inside the container

Source `/mxck2_ws/.bash_aliases` for the checkout's current aliases. Each launch
runs in the foreground; Ctrl+C stops that owning launch. Inspect
`ros2 launch PACKAGE FILE --show-args` for further options.

| Alias / command | Launch or behavior |
| --- | --- |
| `run_micro` | `ros2 launch mxck_run mxck_run_launch.py run_micro:=true`; MCU IMU, RC and USS together |
| `run_foxglove` | Root launch with `run_foxglove:=true broadcast_tf:=true`; bridge 8765 and fixed transforms |
| `run_camera` | `ros2 launch mxck_run realsense_launch.py camera:=true`; RGB 640×360 at 15 Hz |
| `run_rgbd` | Same with `camera:=true rgbd:=true`; aligned depth/RGB-D |
| `run_imu` | Same with `rs_imu:=true`; **RealSense** IMU, not MCU |
| `run_vio` | Same with `camera:=true rs_imu:=true`; streams only, not an installed VIO estimator |
| `run_ir_left`, `run_ir_right`, `run_projector` | RealSense launch's `ir_left`, `ir_right`, `ir_projector` flags |
| `run_lidar lidar_port:=/dev/serial/by-id/ACTUAL_ID` | Root launch `run_lidar:=true`; A2M12 256000 baud, angle compensation |
| `visualize_pdc` | `ros2 launch pdc_visualization pdc_launch.py`; needs USS and fixed TF |
| `run_lights` | `ros2 launch light_control lights_example_launch.py`; shared MCU, 10 s delay, slow finite demo then outputs off |
| `ros2 run light_control switch_lights_on` | Demo only; requires an already running MCU owner |
| `reset_micro` | Standalone shell script at `/usr/local/bin/reset_micro`; J-Link SWD reset STM32L432KC, no erase/flash, 20 s timeout |
| `kickstart` | `ros2 launch vehicle_control manual_control_launch.py`; MCU + VESC + RC control |
| `run_yolo` | `ros2 launch yolo_vision yolo_launch.py` |
| `run_pilotnet` | `ros2 launch pilotnet pilotnet_launch.py`; publishes control commands |
| `run_manual_speed`, `run_pilot_speed` | `vision_drive_all_launch.py`; control integration, optional pilot default mode |
| `run_parking` | `ros2 launch smart_parking smart_parking_launch.py`; control integration |

Shared MCU launch accepts `reset_micro:=false`; manual control additionally accepts
`start_micro:=false` when the persistent MCU service owns the port. J-Link path
defaults `/opt/SEGGER/JLink/JLinkExe`; optional `JLINK_EXE`/`JLINK_SERIAL` select a
different installed executable/probe. Reset interrupts all MCU streams.

The lights order is headlights, high beam, left, right, all three brake lamps,
off, then status red/green/blue, off. Vehicle light stages last 6 s; indicators
use 750 ms on/off for 4 cycles; colors last 5 s. It never starts motor control.

## ROS data and commands

Observed rates are examples, not acceptance limits for every hardware variant.
Inspect `ros2 topic info --verbose TOPIC` for actual publishers and QoS; use
best-effort subscriptions for sensor streams when appropriate.

| Topic | ROS type | Meaning / owner |
| --- | --- | --- |
| `/imu` | `sensor_msgs/msg/Imu` | MCU accel/gyro, about 50 Hz on mxck0030; zero quaternion in its tested firmware |
| `/magneto` | `sensor_msgs/msg/MagneticField` | Optional MCU magnetometer; may be advertised without samples; not in default Foxglove whitelist |
| `/uss_sensors` | `std_msgs/msg/Int16MultiArray` | MCU 10 positional distances in cm, about 19 Hz; nonpositive values invalid |
| `/veh_remote_ctrl` | `std_msgs/msg/Int16MultiArray` | MCU RC array, 18 channels on tested firmware, about 109 Hz; first steering/throttle/mode |
| `/rc/joy` | `sensor_msgs/msg/Joy` | Converted RC controls |
| `/rc/ackermann_cmd` | `ackermann_msgs/msg/AckermannDriveStamped` | Manual RC command |
| `/autonomous/ackermann_cmd` | `ackermann_msgs/msg/AckermannDriveStamped` | Autonomous/control-manager output; multiple experimental publishers exist, choose one |
| `/commands/motor/speed`, `/commands/motor/brake`, `/commands/servo/position` | `std_msgs/msg/Float64` | VESC command path; never publish for passive checks |
| `/sensors/core` | `vesc_msgs/msg/VescStateStamped` | VESC telemetry, about 50 Hz, voltage/ERPM/fault checks |
| `/sensors/imu/raw` | `sensor_msgs/msg/Imu` | VESC's own IMU, separate from MCU and RealSense |
| `/sensors/imu` | `vesc_msgs/msg/VescImuStamped` | VESC-specific IMU message |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR scan, about 10–11 Hz |
| `/camera/camera/color/image_raw` | `sensor_msgs/msg/Image` | RealSense RGB |
| `/camera/camera/depth/image_rect_raw` | `sensor_msgs/msg/Image` | Depth when enabled |
| `/camera/camera/imu` | `sensor_msgs/msg/Imu` | RealSense united accel/gyro when enabled |
| `/pdc` | `sensor_msgs/msg/PointCloud2` | USS cloud in `base_link`; can be empty for no valid distances |
| `/tf`, `/tf_static`, `/robot_description` | `tf2_msgs/msg/TFMessage`, `std_msgs/msg/String` | Transforms/model; Foxglove launch supplies fixed USS transforms |
| `/lights` | `std_msgs/msg/UInt16MultiArray` | MCU vehicle lights, 9 positional values |
| `/brake_light` | `std_msgs/msg/UInt16MultiArray` | Rear status RGB, 6 positional values; name does not mean ordinary brake lamps |
| `/ackermann/pose`, `/ackermann/path` | `geometry_msgs/msg/PoseStamped`, `nav_msgs/msg/Path` | Ackermann odometry |
| `/rs_imu/pose`, `/rs_imu/path`, `/imu/filtered` | PoseStamped, Path, Imu | RealSense-based odometry/filter outputs, not a 9-axis MCU fusion pipeline |
| `/detections_2d`, `/label_mapping`, `/result` | Detection2DArray, LabelInfo, CompressedImage | YOLO outputs |
| `/speed_limit` | `std_msgs/msg/Float32` | Vision speed policy output |
| `/parking/status`, `/parking/open` | `std_msgs/msg/String`, `std_msgs/msg/Bool` | Parking state outputs |

MCU vehicle-light layout from `light_control/lights_control.py`:
`[headlights, highbeam_ms_on, highbeam_ms_off, highbeam_cycles, indicators,
indicators_ms_on, indicators_ms_off, indicator_cycles, rear_light]`.
RGB layout: `[R, G, B, ms_on, ms_off, cycles]`. Use `LightingControl` rather than
inventing another encoding. Both zero arrays turn all outputs off.

USS indices: **0 SRF, 1 SRB, 2 BR, 3 BC, 4 BL, 5 SLB, 6 SLF, 7 FL, 8 FC,
9 FR** (side right/front/back; back right/center/left; side left/back/front;
front left/center/right). Frames are `USS_<name>`. PDC drops invalid readings;
verify input counts separately from cloud existence.

DriveManager's `set_mode` service uses `mxck_interfaces/srv/SetMode`; its selectable
source list includes `/pilotnet/ackermann_cmd` and `/parking/ackermann_cmd`, while
the present PilotNet and parking nodes publish `/autonomous/ackermann_cmd`.
Inspect/remap deliberately for the requested integration; do not assume that
selecting those modes connects these nodes automatically.
