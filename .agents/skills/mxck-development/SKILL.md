---
name: mxck-development
description: Set up, build, operate and develop the mxck2_ws orin_ws ROS 2 Jazzy workspace on Jetson Orin. Use its package and topic map to start sensors, MCU, customer demos and explicit vehicle control, with optional magnetometer and lighting hardware.
---

# Work with the Orin workspace

Read [README.md](../../../README.md) for installation and
[packages and topics](references/packages-and-topics.md) when operating or editing
a package. The tracked source is authoritative; inspect the relevant launch,
configuration and callers before changing behavior. Keep changes in the owning
package and reuse existing launches rather than adding another startup wrapper.

## Environment and build

Host: JetPack 7.2.1 / Ubuntu 24.04 ARM64, Docker with NVIDIA Container Toolkit,
stable USB permissions, and SEGGER J-Link for automatic MCU reset. Host provisioning
belongs to MXcarkit's `jetpack7-orin-nano` branch and `mxcarkit-setup` skill, not a
host ROS installation. This checkout should be `orin_ws` with its three public
submodules initialized at the recorded gitlinks: PDC, YOLO and lights. The parent
and submodules support anonymous HTTPS cloning. Inspect existing work before
updating it.

From the workspace root on the **Jetson**, use the existing image convention:

```bash
git submodule update --init --recursive
docker pull mxwilliam/mxck:mxck-jazzy-ubuntu-24.04
# Alternatively build the image from source:
docker build -t mxwilliam/mxck:mxck-jazzy-ubuntu-24.04 .
docker compose -f .devcontainer/docker-compose.yml run --rm dev
```

Inside that container:

```bash
colcon build --symlink-install --executor sequential
source install/setup.bash
source /mxck2_ws/.bash_aliases
```

The entrypoint sources ROS Jazzy, `/opt/vendor_ws/install` and an existing
`/mxck2_ws/install`. The Python environment is `/opt/venv`. New shells do not build
packages or start hardware. Build/install/log belong to this clone and are
generated locally. For a package change use `colcon build --symlink-install
--executor sequential --packages-up-to PACKAGE`, then source again. Use a separate
container terminal for inspection while a launch runs. Persistent development:
`docker compose -f .devcontainer/docker-compose.yml up -d`, then `./add_ros_docker.sh`.

Application source belongs in the mounted workspace. To add an optional package,
add its submodule under `src/`, build with colcon and source the result. The image
already supports the former optional driving/odometry packages; they are not
part of this customer checkout. No Dockerfile change is needed for source-only
additions using installed dependencies. New system/library dependencies can
require an image update. Compose also mounts this checkout's `.bash_aliases`,
so updating aliases does not require rebuilding the image.

## Select this car's capabilities

Use the ROS domain compiled into the MCU (**0** for supplied lights firmware),
not the numeric car ID. Check running containers, serial owners, device paths
and active nodes before starting anything. Keep the same host network/IPC/domain
across the ROS containers. Use serial-by-id for LiDAR; the current launch targets
A2M12, 256000 baud, and must be checked before using a different LiDAR model.

- **6-axis MCU:** require finite acceleration and angular velocity on `/imu`;
  magnetometer is optional and its absence must not block MCU, USS or RC use.
- **9-axis MCU:** also verify actual finite `/magneto` MagneticField samples.
  Both variants use the same micro launch; the firmware determines what is sent.
  Topic advertisement or a publisher count alone is insufficient. The current
  Foxglove whitelist does not include `/magneto`; inspect it with ROS CLI unless
  the task explicitly includes changing the whitelist.
- A zero quaternion is not valid orientation. Do not claim attitude, heading,
  calibration or sensor fusion from an accel/gyro signal check. RealSense
  `/camera/camera/imu` and VESC IMU are separate sources from MCU `/imu`.
- **Lights optional:** run `run_lights` only on equipped cars with compatible
  firmware. A no-lights car can still build every package; skip this demo and
  record it as not fitted. Do not automatically flash a different firmware.
- Body/USS and VESC can be disconnected. PDC with no positive distances can
  legitimately publish empty clouds. Kickstart needs VESC and prepared hardware.

## Start and inspect

The reference maps aliases to actual launches. Use a single MCU owner: `run_micro`
starts serial micro-ROS at 921600 and resets through `reset_micro` after one
second. A healthy `/MXcarkit` node is reused without reset. Start owners
sequentially and keep the owning launch alive. Stop a stalled serial owner before
starting another. `reset_micro:=false` bypasses J-Link for a board requiring a
manual reset; it does not remotely reset a native ST-Link. A direct `reset_micro`
interrupts RC, USS and IMU; use it only with driving stopped. No flashing occurs.

Useful checks in a sourced container (bound observations rather than hanging):

```bash
ros2 node list --no-daemon --spin-time 2
ros2 topic list -t
timeout 12 ros2 topic echo /imu --once --qos-reliability best_effort
timeout 12 ros2 topic echo /uss_sensors --once --qos-reliability best_effort
timeout 12 ros2 topic hz /imu
# On a car expected to have a magnetometer:
timeout 12 ros2 topic echo /magneto --once --qos-reliability best_effort
```

`timeout` exiting 124 at the end of a rate window is normal; retain the measured
output. Signal checks need no motion/sweeps. For USS, sample all ten indices and
report positive/zero/negative counts per channel; do not treat -1/-2 as distance.

For customer containers read [CUSTOMER_INTRODUCTION.md](../../../CUSTOMER_INTRODUCTION.md).
Configure the ignored `customer-demo.env`, then run `scripts/setup_customer_demo.sh`
with driving stopped. It requires built packages and host J-Link, creates the
buttons, and starts only Portainer+micro. In order: Foxglove; camera then stop;
LiDAR then stop; prepared RC drive/IMU then stop; PDC; equipped lights demo then
off. Keep micro+Foxglove alive for shared data/TF. Portainer Start does not start
Compose dependencies. A lights launch that owns a new MCU agent keeps that agent
alive after the demo; when it reuses the persistent MCU service, the lights
container exits when its program finishes.

`kickstart` can command the vehicle, as can optional control packages added later.
Before an authorized test, verify the operator has wheels free, RC neutral in
Deadman and hardware prepared. Do not publish motor/servo commands as a build
test. Calibration requires neutral zero-speed RC messages and includes a steering
wiggle; read `vehicle_control` before diagnosing a delay. Stop control before reset
or hardware changes, and confirm commanded/measured stop at the end.

## Develop and validate

Inspect `git status`, relevant source/tests and package boundaries. Preserve ROS
message types, QoS and positional MCU array layouts. Keep vendor drivers in
`/opt/vendor_ws`, application packages in `src/`, host setup in MXcarkit. Use the
smallest change that addresses the task; keep new dependencies and helper layers
out unless needed. Do not infer magnetometer fusion or lighting hardware merely
from an installed package. Inspect actual source topic names before wiring
controllers together. RC driving uses `vehicle_control` directly; this checkout
does not require DriveManager or `mxck_interfaces`.

Focused existing behavior tests (inside the built container):

```bash
python3 -m pytest -q src/vehicle_control/test/test_micro_startup.py src/light_control/test/test_lights_control.py src/pdc_visualization/test/test_pointcloud.py
python tests/gpu_smoke.py
```

Run the GPU smoke test for image/GPU/perception dependency changes; it uses no
control nodes. It exercises CUDA, torchvision NMS, a fresh TensorRT/PyCUDA engine,
bundled YOLO and ROS conversions. Engine artifacts from older JetPack/TensorRT
versions must be rebuilt, not reused. Run the affected package's own checks for
other changes; report pre-existing lint failures separately from behavior tests.

Commit/push a changed submodule on its own branch first, then commit/push its
gitlink in the parent `orin_ws` repository. Never commit credentials, generated
builds, per-car environment or customer bundles. Image publishing is a separate
maintainer action: validate ARM64, then `docker push mxwilliam/mxck:mxck-jazzy-ubuntu-24.04`
when requested. End with changes, checks, hardware capability gaps and the final
running services; do not claim physical verification from software messages alone.
