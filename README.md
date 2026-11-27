# MXcarkit ROS 2 Jazzy workspace

One development container for vehicle control, sensors and perception on the Orin Nano with JetPack 7.2.1. CUDA and ROS are installed in the image; the host needs Docker and the NVIDIA Container Toolkit.

The workspace contains `mxck_run`, `vehicle_control`, and nine independent Git submodules, including `light_control`. Manufacturer packages are installed under `/opt/vendor_ws` in the image. They do not belong in this repository's `src` directory.

## Students: pull and develop

The maintainer must publish `mxwilliam/mxck:jazzy-orin` before the pull command below can work.

```bash
git clone --recurse-submodules -b orin_ws https://github.com/william-mx/mxck2_ws.git ~/mxck2_ws
cd ~/mxck2_ws
docker compose -f .devcontainer/docker-compose.yml pull
docker compose -f .devcontainer/docker-compose.yml run --rm dev
```

Inside the container, build the student workspace once and source it:

```bash
colcon build --symlink-install
source install/setup.bash
```

Repeat the build after changing packages. New container shells source an existing workspace installation automatically. Opening a shell never builds packages or starts sensors or motors.

For a persistent VS Code development container, connect to the Jetson with Remote SSH and choose **Reopen in Container**. For a terminal-only persistent container:

```bash
docker compose -f .devcontainer/docker-compose.yml up -d
./add_ros_docker.sh
```

`./run_ros_docker.sh` opens a temporary development shell. Set `MXCK_IMAGE` to use a different published tag. Set `ROS_DOMAIN_ID` to the domain assigned to your vehicle (default: 30).

## Maintainers: build, check and publish

Build on the ARM64 Jetson:

```bash
docker build -t mxwilliam/mxck:jazzy-orin .
docker compose -f .devcontainer/docker-compose.yml run --rm dev bash -c 'colcon build --symlink-install'
docker compose -f .devcontainer/docker-compose.yml run --rm dev python tests/gpu_smoke.py
```

The smoke test runs GPU calculations, torchvision NMS, a freshly built TensorRT engine through PilotNet's PyCUDA loader, YOLO inference with the bundled checkpoint, and ROS message conversions. It does not start vehicle nodes.

Commit and push each changed submodule on its own branch before updating and publishing the parent workspace gitlinks and `orin_ws` branch. This keeps a fresh recursive clone reproducible.

After validation, publish the image from your Docker Hub account:

```bash
docker login
docker push mxwilliam/mxck:jazzy-orin
```

Students pull the published image; they do not need to compile CUDA, RealSense or vendor ROS packages. Their own ROS packages still build explicitly in the mounted workspace.

The image pins CUDA 13.2.1, PyTorch 2.10.0, torchvision 0.25.0, TensorRT 10.16.1.11, Ultralytics 8.4.215, RealSense SDK/wrapper 2.58.4/4.58.4, and upstream RPLIDAR ROS 2.1.4. The LiDAR driver is built under `/opt/vendor_ws`; the older Jazzy apt driver crashed with angle compensation enabled on the attached device. `ros2_pydata` is installed from its GitHub repository at the commit recorded in the Dockerfile. Rebuild TensorRT engines on this Jetson; engines from older JetPack/TensorRT versions are not portable.

Before using PilotNet, rebuild its supplied engine inside the container:

```bash
python -m pilotnet.build_engine src/pilotnet/models/apricot-cherry-23/pilotnet.onnx
```

YOLO uses `src/yolo_vision/models/best.pt` when supplied. Otherwise, it uses the image’s bundled YOLO11n COCO checkpoint at `/opt/models/yolo11n.pt`; no first-run download is needed. Your traffic-sign model still needs its own trained weights.

## Hardware access

The Compose service exposes USB, serial and input devices to the development container, uses the NVIDIA runtime, and shares the host network and IPC for ROS discovery and same-host Fast DDS data delivery. Host udev rules provide `/dev/vesc` and `/dev/stm32_nucleo`. Identify the LiDAR adapter and pass its stable serial path explicitly, for example `run_lidar lidar_port:=/dev/serial/by-id/YOUR_LIDAR_ID`. The launch is configured for A2M12 at 256000 baud; it does not guess a serial device.

RealSense uses RSUSB and needs no host SDK or patched camera kernel. On 2026-11-20, the attached D435IF produced RGB/depth near 15 Hz and IMU near 200 Hz, the LiDAR produced scans near 10.6 Hz, and VESC firmware 7.0 produced telemetry at 50 Hz. The host permissions worked without changing udev rules, including unprivileged container tests. The camera logged intermittent USB control-transfer warnings and missing IMU calibration, so precision calibration and prolonged reliability remain separate checks. Motor/servo commands and the existing microcontroller firmware were not tested. Do not flash firmware as part of an image build.

Aliases in `.bash_aliases` start individual functions explicitly. `kickstart`, PilotNet, parking and speed-control aliases can activate vehicle control; only run them when the vehicle is prepared for operation.

## Customer lighting demonstration

After building and sourcing the workspace, run `run_lights` in the container.
It starts micro-ROS, waits ten seconds, then runs a roughly one-minute sequence:
front headlights, high beam, left indicators, right indicators, all three rear
brake lights, off, then red/green/blue rear status LED and all off. Vehicle-light
stages last six seconds, indicators blink slowly, and each color lasts five
seconds. The agent stays running for ultrasonic and MCU IMU data until Ctrl+C.

Do not start `run_micro` separately for this combined demonstration. If an agent
is already running, use `ros2 run light_control switch_lights_on` instead.
The lighting launch does not start the motor driver or RC control.

The alias is bundled when building the image. With an older image, load the
updated workspace aliases using `source /mxck2_ws/.bash_aliases`.
The mxck0030 demonstration was validated with `ROS_DOMAIN_ID=0`; set
`export ROS_DOMAIN_ID=0` for its current firmware before starting the launch.
