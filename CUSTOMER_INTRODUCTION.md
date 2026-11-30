# Customer introduction

Use the prepared car and its supplied SSH access files. Foxglove runs on the
customer computer. Portainer and the MCU agent already run on the Jetson.
The named demo containers are prepared but stopped. The supplied
[Foxglove demo layout](foxglove/layouts/mxck_demo.json) configures the demo panels.

## Connect

1. Copy the supplied private key and known-hosts file into `~/.ssh/`, then add the
   supplied SSH configuration to `~/.ssh/config`. On Linux/macOS, give the private
   key mode `600`.
2. Connect the car by USB and keep this command running in a terminal:

   ```bash
   ssh -N usb_mxck0030
   ```

   Use `wifi_mxck0030` instead when connected through Wi-Fi. Its configured IP
   address must match the car's current address. Open only one of these tunnels.
3. Open [Portainer](https://localhost:9443), accept the car's initial self-signed
   HTTPS certificate, and log in as `admin` using the supplied password.
4. Open the `primary` Docker environment and its containers. Use the exact names
   below; they belong to the `mxck-introduction` Compose project. Keep
   `mxck-portainer` and `mxck-micro` running throughout.

The tunnel keeps the same local addresses over USB and Wi-Fi:

| Application | Address |
| --- | --- |
| Portainer | `https://localhost:9443` |
| Foxglove WebSocket | `ws://localhost:8765` |

## Introduction order

1. **Prepare the car.** Put the wheels free and connect/power the VESC motor
   controller. Leave the body disconnected for the first checks.
2. **Foxglove:** start `mxck-foxglove`. Open a current Foxglove application and
   choose a Foxglove WebSocket connection to `ws://localhost:8765`. This container
   also supplies the car's fixed transforms. Keep it running until the end.
   Import [mxck_demo.json](foxglove/layouts/mxck_demo.json) using Foxglove's layout
   import action. Its 3D display frame is `base_link`. Panels receive data when
   their corresponding demo containers are running; you can also configure them
   manually as described below.
3. **Camera:** start `mxck-camera`. Add an Image panel and select
   `/camera/camera/color/image_raw`. Confirm live images, then stop `mxck-camera`.
4. **LiDAR:** start `mxck-lidar`. Add a 3D panel, use display frame `base_link`,
   and enable `/scan`. Confirm live scans, then stop `mxck-lidar`.
5. **Drive and IMU:** start `mxck-kickstart`. Check its logs for successful VESC
   connection. Keep the RC in Deadman mode with neutral throttle/steering for the
   startup check (nominally eight seconds), then wait for its completion log before
   switching to Manual and testing the RC controls with the wheels free. Add plots for
   `/imu.linear_acceleration.x` and `/imu.angular_velocity.z` (other axes can be
   added too). This is the MCU IMU; its current firmware provides acceleration
   and gyro signals but no valid orientation quaternion. Stop `mxck-kickstart`
   and confirm the wheels have stopped before proceeding. If VESC is absent,
   this container exits with a clear message; connect/power VESC and start again.
6. **Body and PDC:** with kickstart stopped, connect the body, then restart
   `mxck-micro` once using Portainer's Restart button. Wait for `MCU startup
   complete` in its logs and inspect `/uss_sensors`: connected sensors should
   produce positive distances in centimetres. Start `mxck-pdc`; in the 3D panel,
   enable `/pdc` using frame `base_link`. Bring an object near the sensors and
   observe the visualization. Stop `mxck-pdc` afterward. Missing or nonpositive
   ranges are omitted; with the body disconnected, an empty point cloud is expected.
7. **Lights:** start `mxck-lights`. After ten seconds it runs headlights, high
   beam, slow left/right indicators, all three brake lamps, RGB red/green/blue,
   and all off. It then exits successfully. The MCU container stays running.
8. **Finish:** stop `mxck-foxglove`. Camera, LiDAR, kickstart, PDC and lights
   should all be stopped. Keep Portainer and micro running for the next session.

Start and stop individual containers. The drive container is the only step here
that starts the motor-control nodes. Other development/control containers should
remain stopped during this introduction.

## If a step is blank

- Confirm `mxck-micro` and `mxck-foxglove` are running, and the SSH tunnel is open.
- Open the relevant container's logs. After connecting the body, restart micro
  and confirm actual USS distances before expecting PDC points.
- A missing VESC is expected while the motor controller is disconnected. The
  camera and LiDAR also need their USB connections and power.
- Reconnect the SSH tunnel after switching between USB and Wi-Fi. An old
  Foxglove client may reject this bridge's `foxglove.sdk.v1` protocol; use a
  current Foxglove client.
