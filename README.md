# MXcarkit ROS 2 Jazzy workspace

One development container for vehicle control, sensors and perception on the Orin Nano with JetPack 7.2.1. CUDA and ROS are installed in the image; the host needs Docker and the NVIDIA Container Toolkit.

The workspace contains five packages: `mxck_run`, `vehicle_control`, and the three public Git submodules `pdc_visualization`, `yolo_vision` and `light_control`. Manufacturer packages are installed under `/opt/vendor_ws` in the image. They do not belong in this repository's `src` directory.

For agent-assisted setup, sensor operation or development, invoke
`$mxck-development` in Codex or `/mxck-development` in Claude Code from this
clone. The shared [development skill](.agents/skills/mxck-development/SKILL.md)
maps packages, topics and launch commands, including 6-axis/9-axis MCU variants
and cars without lights. Claude's skill directory links to the canonical copy
under `.agents/skills/`, following the same layout as Horuspy.

## Fresh Jetson: clone, build and develop

First run the [MXcarkit host setup](https://github.com/william-mx/MXcarkit/tree/jetpack7-orin-nano),
including the official SEGGER J-Link ARM64 package for automatic MCU reset.
The Jetson needs JetPack 7.2.1 / Ubuntu 24.04 ARM64. The controller must already
have compatible ROS 2 firmware; the host/container setup never flashes it.

This branch and all three submodule repositories are public and use HTTPS for
cloning; customers do not need GitHub SSH keys or access to private development
repositories. The car's supplied SSH key is only for logging into the Jetson.

Pull the published ARM64 image on the Jetson, then build this clone's ROS
packages inside it:

```bash
git clone --recurse-submodules -b orin_ws https://github.com/william-mx/mxck2_ws.git ~/mxck2_ws
cd ~/mxck2_ws
docker pull mxwilliam/mxck:mxck-jazzy-ubuntu-24.04
docker compose -f .devcontainer/docker-compose.yml run --rm dev
```

Inside the container, build the student workspace once and source it:

```bash
colcon build --symlink-install --executor sequential
source install/setup.bash
```

To rebuild the image from source, replace the pull with
`docker build -t mxwilliam/mxck:mxck-jazzy-ubuntu-24.04 .` from the workspace root.
That downloads CUDA/ROS/vendor dependencies and compiles RealSense and the vendor
drivers, so it takes considerably longer. No manually patched image or files
from another car are required.

Application packages are mounted from this checkout rather than baked into the
image. Add another package or Git submodule under `src/`, run `colcon build`, then
source `install/setup.bash`. The image already supports the former optional
driving/odometry packages; adding them back needs no Dockerfile change. New
system or library dependencies can require an image update. Compose also mounts
this checkout's `.bash_aliases`, so alias changes need no image rebuild.

Repeat the build after changing packages. New container shells source an existing workspace installation automatically. Opening a shell never builds packages or starts sensors or motors.

For a persistent VS Code development container, connect to the Jetson with Remote SSH and choose **Reopen in Container**. For a terminal-only persistent container:

```bash
docker compose -f .devcontainer/docker-compose.yml up -d
./add_ros_docker.sh
```

`./run_ros_docker.sh` opens a temporary development shell. Set `MXCK_IMAGE` to use a different published tag. Set `ROS_DOMAIN_ID` to the domain compiled into your MCU firmware (default: 0, matching the supplied ROS 2 lights firmware).

## Maintainers: build, check and publish

Build on the ARM64 Jetson:

```bash
docker build -t mxwilliam/mxck:mxck-jazzy-ubuntu-24.04 .
docker compose -f .devcontainer/docker-compose.yml run --rm dev bash -c 'colcon build --symlink-install'
docker compose -f .devcontainer/docker-compose.yml run --rm dev python tests/gpu_smoke.py
```

The smoke test runs GPU calculations, torchvision NMS, a freshly built TensorRT engine through PyCUDA, YOLO inference with the bundled checkpoint, and ROS message conversions. It does not start vehicle nodes or import optional driving packages.

Commit and push each changed submodule on its own branch before updating and publishing the parent workspace gitlinks and `orin_ws` branch. This keeps a fresh recursive clone reproducible.

After validation, publish the image from your Docker Hub account:

```bash
docker login
docker push mxwilliam/mxck:mxck-jazzy-ubuntu-24.04
```

With a published image, students can pull it instead of compiling CUDA, RealSense or vendor ROS packages. Their own ROS packages still build explicitly in the mounted workspace.

The tag follows the existing `mxck-humble-ubuntu-22.04` naming style. The shorter
`mxwilliam/mxck:jazzy-orin` tag is also published as an alias for existing cars.
This image is ARM64 for the validated JetPack release, not a generic x86 image.

The image pins CUDA 13.2.1, PyTorch 2.10.0, torchvision 0.25.0, TensorRT 10.16.1.11, Ultralytics 8.4.215, RealSense SDK/wrapper 2.58.4/4.58.4, and upstream RPLIDAR ROS 2.1.4. The LiDAR driver is built under `/opt/vendor_ws`; the older Jazzy apt driver crashed with angle compensation enabled on the attached device. `ros2_pydata` is installed from its GitHub repository at the commit recorded in the Dockerfile. Rebuild TensorRT engines on this Jetson; engines from older JetPack/TensorRT versions are not portable.

TensorRT engines from other JetPack/TensorRT versions need rebuilding on the target
Jetson. PilotNet, parking, odometry, DriveManager, custom interfaces and speed-guard
packages are outside this customer branch; their standalone repositories are
unchanged. RC driving uses `vehicle_control` directly and does not need them.

YOLO uses `src/yolo_vision/models/best.pt` when supplied. Otherwise, it uses the image’s bundled YOLO11n COCO checkpoint at `/opt/models/yolo11n.pt`; no first-run download is needed. Your traffic-sign model still needs its own trained weights.

## Hardware access

The Compose service exposes USB, serial and input devices to the development container, uses the NVIDIA runtime, and shares the host network and IPC for ROS discovery and same-host Fast DDS data delivery. Host udev rules provide `/dev/vesc` and `/dev/stm32_nucleo`. Identify the LiDAR adapter and pass its stable serial path explicitly, for example `run_lidar lidar_port:=/dev/serial/by-id/YOUR_LIDAR_ID`. The launch is configured for A2M12 at 256000 baud; it does not guess a serial device.

RealSense uses RSUSB and needs no host SDK or patched camera kernel. On 2026-11-20, the attached D435IF produced RGB/depth near 15 Hz and IMU near 200 Hz, the LiDAR produced scans near 10.6 Hz, and VESC firmware 7.0 produced telemetry at 50 Hz. The host permissions worked without changing udev rules, including unprivileged container tests. The camera logged intermittent USB control-transfer warnings and missing IMU calibration, so precision calibration and prolonged reliability remain separate checks. Motor/servo commands and the existing microcontroller firmware were not tested. Do not flash firmware as part of an image build.

Aliases in `.bash_aliases` start individual functions explicitly. `kickstart` can activate vehicle control; only run it when the vehicle is prepared for operation.

## Portainer customer introduction

See [CUSTOMER_INTRODUCTION.md](CUSTOMER_INTRODUCTION.md) for the operator sequence.
Import [foxglove/layouts/mxck_demo.json](foxglove/layouts/mxck_demo.json) in Foxglove
for the demo panel layout.
The restored `.devcontainer/docker-compose.all.yml` uses the existing image and
launches; it does not build software when a customer presses Start. It supplies
Portainer CE 2.45.4 and named Foxglove, camera, LiDAR, micro, kickstart, PDC and
lights containers. Portainer and micro start with Docker; demo containers have
no automatic restart. They share host networking, IPC and one explicit ROS domain.
Kickstart reuses the persistent MCU service, so stopping driving leaves USS/IMU
available for PDC and lights. Foxglove supplies the fixed transforms throughout.

Provision on the Jetson after the explicit container image and colcon builds above.
The generated `build/`, `install/` and `log/` directories belong to this clone; do
not copy them from another car. The setup script checks for the workspace install
and host J-Link tool before creating the customer containers:

```bash
cp .devcontainer/customer-demo.env.example .devcontainer/customer-demo.env
# Edit ROS_DOMAIN_ID and LIDAR_PORT for the car; use the stable serial-by-id path.
./scripts/setup_customer_demo.sh
```

The script creates all containers and starts only Portainer and micro. Demo
services use the `demo` Compose profile, so an ordinary Compose `up` starts only
Portainer and micro. During provisioning, stop other MCU-owning containers first;
the customer names must not already belong to a different Compose project.
Provision only while driving is stopped. The initial Portainer admin password is
generated once in `.customer-demo/portainer-admin-password` (excluded from Git).
The persistent `mxck_portainer_data` volume retains the account and settings.
Portainer starts with Docker and is available directly at `http://<car-ip>:9000`
on the same Wi-Fi network or USB connection (`http://192.168.55.1:9000` over USB).
No SSH tunnel is required for Portainer. The optional `ssh_config_template`
forwards Portainer port 9000 and Foxglove port 8765. Supply a separate customer
SSH key, the car's verified host key, and the completed configuration through
the customer access bundle.

Validated on mxck0030 on 2026-11-27 with the body and VESC disconnected: 22
software tests passed, Portainer controlled the introduction sequence, camera
images and LiDAR scans reached Foxglove, MCU IMU stayed near 49.5 Hz, PDC
published empty clouds, and the light command sequence ended with both outputs
off. PDC and the three RC Python nodes stopped cleanly. A follow-up run on 2026-11-30 with body and VESC connected passed camera,
LiDAR, MCU IMU, real PDC data and remote reset. The operator confirmed wheels-free
RC forward rotation/stopping and the full lights demo. All ten USS channels had
positive readings initially; later BR stayed at -1 and BL was intermittent, so
continuous USS ranging remains open.

Starting/stopping containers through Portainer does not start their Compose
dependencies. Keep `mxck-micro` running and start `mxck-foxglove` before the demos.
If VESC is disconnected, kickstart exits before launching motor nodes. With no
body, PDC publishes empty clouds until positive USS readings become available.

## Customer lighting demonstration

After building and sourcing the workspace, run `run_lights` in the container.
It starts micro-ROS through the shared MCU launch, resets the MCU through J-Link,
waits ten seconds after reset succeeds, then runs a roughly one-minute sequence:
front headlights, high beam, left indicators, right indicators, all three rear
brake lights, off, then red/green/blue rear status LED and all off. Vehicle-light
stages last six seconds, indicators blink slowly, and each color lasts five
seconds. The agent stays running for ultrasonic and MCU IMU data until Ctrl+C.

An existing healthy MCU connection is reused without another reset. To run only
the demo program, use `ros2 run light_control switch_lights_on`.
The lighting launch does not start the motor driver or RC control.

Compose mounts the workspace aliases into interactive shells. After editing them
in an existing shell, run `source /mxck2_ws/.bash_aliases`.
The mxck0030 demonstration was validated with `ROS_DOMAIN_ID=0`; set
`export ROS_DOMAIN_ID=0` for its current firmware before starting the launch.

## MCU startup and remote reset

`run_micro`, `run_lights` and RC manual control share
`vehicle_control/launch/micro_launch.py`. A new connection starts the agent at
921600 baud, allows one second for serial startup, then runs `reset_micro`.
Reset success marks startup complete; failure shuts down the launch. An agent
that exits shuts down its owning launch instead of silently restarting without
reconnecting the MCU. Manual driving must be restarted explicitly after a fault.
No MCU firmware is rewritten.

The reset command is a standalone shell script, not a ROS node or service:

```bash
reset_micro
# Optional probe selection when more than one J-Link is attached:
JLINK_SERIAL=776143161 reset_micro
# Shared startup, without a reset:
ros2 launch vehicle_control micro_launch.py reset_micro:=false
# The same option is accepted by run_micro, run_lights and kickstart:
run_micro reset_micro:=false
```

The Jetson needs SEGGER J-Link installed at `/opt/SEGGER/JLink` and host USB
permissions for the probe. Compose mounts `/opt/SEGGER` read-only and places the
workspace script at `/usr/local/bin/reset_micro`; its existing `/dev` mount and
USB cgroup rule allow access to the probe. Recreate an existing container to apply
new mounts. `JLINK_EXE` can override the executable path. The script times out
after twenty seconds and propagates J-Link failures.

The shared launch discovers the firmware node `/MXcarkit` in the current ROS
domain before starting: a healthy existing connection is reused without reset.
Stop a stalled agent that holds the serial port but exposes no MCU node before
starting a fresh launch. Start MCU-owning launches sequentially; this discovery
check does not arbitrate simultaneous launches. An owning launch must remain
running while other launches reuse its connection. A direct `reset_micro` always
resets the MCU, interrupting USS, IMU and RC; use it with driving stopped.

Validated on mxck0030 on 2026-11-27: twenty software tests passed, including reset
failure, healthy-connection reuse and reset bypass. An unprivileged Docker process
reset J-Link probe 776143161 successfully without reflashing. The demo started
10.037 seconds after reset completed, preserved the slow light sequence, and
ended with both output payloads zero. The recording contained 1,456 USS and 3,780
MCU IMU samples (about 18.92 Hz and 49.12 Hz across the reset window). USS
messages contained `-2` on every channel both before reset (26 frames) and after
reset (1,430 frames); distance validity did not pass this check. A later ten-second
Compose startup check received USS at 19.21 Hz and IMU at 49.56 Hz, with USS still
all `-2`. Earlier distance validation remains recorded separately. `run_micro`
reused the existing connection without another reset. Motor control was not started.

Reproduce the software checks inside the sourced workspace container:

```bash
python3 -m pytest -q src/vehicle_control/test/test_micro_startup.py src/light_control/test
```
