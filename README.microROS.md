# Introduction to micro-ROS
> If you need a refresher on ROS concepts, review [this](README.ROS_refresher.md) first.

## ROS Networking
The networking layer ROS2 uses to enable node-to-node communication (via topics, services, etc) is DDS (Data Distribution Service). You don't need to know the details of this communication protocol.

We can't just flash an ESP32 with a regular C++ node script, because an ESP32 doesn't have enough RAM for full DDS. That's why we need micro-ROS. So there are three components here:

1. Firmware code that we flash to the ESP32: needs to #include the <micro_ros_platformio.h> library and other ROS libraries needed. The libraries give you the normal ROS 2 concepts (nodes, publishers, subscribers, timers).

    The ESP32 reads the IMU over I²C and publishes a ROS 2 message. On the wire it speaks a lightweight protocol called **Micro XRCE-DDS**.

2. **Upstream** micro-ROS Agent: a small program that talks XRCE-DDS to the ESP32 over serial or UDP and creates the *real* DDS entities on its behalf for our actual nodes to listen on. We call this agent in the host terminal or in a launch file with our other nodes (recommended).
3. Our other nodes (where we do bias correction bla bla bla): subscribe to `/imu/data` if they need the IMU data

### Overview (please see this in full screen lmao)
```
 ┌──────────── ESP32 ─────────────┐  USB   ┌──────── PC (Docker) ──────────┐        ┌──────── PC (Docker) ──────────────┐
 │ main.cpp (micro-ROS client):   │ serial │ micro-ROS Agent:              │        │ our nodes:                        │
 │  reads MPU-6500 (I2C)          │ (wire) │  translates XRCE-DDS <-> DDS  │        │  subscribes to /imu/data  topic   │
 │                                │ ─────> │                               │ ─────> │                                   │
 │  act as a node that            │XRCE-DDS│                               │  DDS   │                                   │
 │  publishes data at /imu/data   │        │                               │        │                                   │
 └────────────────────────────────┘        └───────────────────────────────┘        └───────────────────────────────────┘
```

## Run the wired wrist IMU

The ESP32 publishes `sensor_msgs/msg/Imu` on `/imu/data` at approximately 10 Hz. Messages use the `glove_imu` frame, m/s² for acceleration, and rad/s for angular velocity. The firmware timestamps each reading using the Agent clock and marks orientation as unavailable.

### Build and flash

1. Connect the ESP32 and IMU. Close any Serial Monitor using the board.
2. In PlatformIO, upload `firmware/wrist_imu` with the `esp32dev` environment. The firmware uses the USB serial port for micro-ROS traffic at 115200 baud.
3. From the repository root, start the ROS service and build the subscriber package.

   ```sh
   docker compose build ros
   docker compose up -d --no-deps ros
   docker compose exec -T ros /entrypoint.sh colcon build --packages-select imu_processing
   ```

### Linux and Windows

Use the serial device visible inside the container. For Windows USB forwarding, see the [USB/IP guide](docker/README.USBIP.md#check-and-run-the-esp32).

```sh
docker compose exec ros /entrypoint.sh ros2 launch imu_processing wrist_imu.launch.py serial_device:=/dev/ttyUSB0
```

### Verify the stream

The subscriber logs acceleration and angular velocity about once per second. In another terminal, read a complete message or see the stream rate.

```sh
docker compose exec ros /entrypoint.sh ros2 topic echo --once --qos-reliability best_effort /imu/data
docker compose exec ros /entrypoint.sh ros2 topic hz /imu/data
```

### Calibrate the gyroscope

Set the IMU down and keep it still after the raw stream starts. From another terminal run:

```sh
docker compose exec ros /entrypoint.sh ros2 service call /imu/calibrate_gyro std_srvs/srv/Trigger '{}'
```

The correction node averages 50 gyro samples (about five seconds). When the launch log reports `Gyro bias set`, read the corrected stream:

```sh
docker compose exec ros /entrypoint.sh ros2 topic echo --once --qos-reliability best_effort /imu/data_corrected
```

`/imu/data` carries the raw measurements. The corrected topic subtracts the three gyro offsets and carries the original acceleration and sample timestamp. Repeat the calibration after restarting the launch or moving to a different sensor. If the node detects motion during calibration, set the IMU down and retry.

Stop the launch before flashing again.
