# Customer introduction

Use the prepared car. Foxglove runs on the customer computer. Portainer and the
MCU agent already run on the Jetson. Portainer is accessible directly over Wi-Fi
or USB; the supplied SSH access files provide a tunnel for Foxglove.
The named demo containers are prepared but stopped. The supplied
[Foxglove demo layout](foxglove/layouts/mxck_demo.json) configures the demo panels.

## Connect

1. Connect the computer to the same Wi-Fi network as the car, to the car's
   hotspot, or directly to the car by USB.
2. Open Portainer at `http://<car-ip>:9000` and log in as `admin` using the
   supplied password. Over USB, open [Portainer](http://192.168.55.1:9000).
   For the car's hotspot, use `http://10.42.0.1:9000`. On another Wi-Fi network,
   use the car's current Wi-Fi address. Portainer starts automatically with
   Docker; no SSH connection is required.
3. Open the `primary` Docker environment and its containers. Use the exact names
   below; they belong to the `mxck-introduction` Compose project. Keep
   `mxck-portainer` and `mxck-micro` running throughout.
4. For Foxglove, copy the supplied private key and known-hosts file into
   `~/.ssh/`, then add the supplied SSH configuration to `~/.ssh/config`. On
   Linux/macOS, give the private key mode `600`. Keep this command running:

   ```bash
   ssh -N usb_mxck0030
   ```

   Use `wifi_mxck0030` instead when connected through Wi-Fi. Its configured IP
   address must match the car's current address. Open only one of these tunnels.
   The tunnel also provides optional Portainer access at `http://localhost:9000`.

| Application | Address |
| --- | --- |
| Portainer | `http://<car-ip>:9000` (USB: `http://192.168.55.1:9000`) |
| Foxglove WebSocket | `ws://localhost:8765` through the SSH tunnel |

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

- If Portainer is unreachable, check the car's current IP address and use HTTP
  on port 9000. The computer must be connected by USB or on the same network.
- For blank Foxglove panels, confirm `mxck-micro` and `mxck-foxglove` are running,
  and the SSH tunnel is open.
- Open the relevant container's logs. After connecting the body, restart micro
  and confirm actual USS distances before expecting PDC points.
- A missing VESC is expected while the motor controller is disconnected. The
  camera and LiDAR also need their USB connections and power.
- Reconnect the SSH tunnel after switching between USB and Wi-Fi. An old
  Foxglove client may reject this bridge's `foxglove.sdk.v1` protocol; use a
  current Foxglove client.
