# Wrist IMU over micro-ROS (ROS 2 Humble)

An ESP32 reads the wrist IMU over I²C and publishes `sensor_msgs/msg/Imu` on `/imu/data` using micro-ROS over USB serial. ROS 2 Humble, the micro-ROS Agent and our nodes run in the project's Docker container, so you don't install ROS 2 on the host.

```
ESP32 (node: wrist_imu) --USB serial, 115200--> micro-ROS Agent (Docker) --DDS--> /imu/data
```

More: [micro-ROS notes](README.microROS.md), [Docker guide](docker/README.Docker.md)

## 1. Hardware and wiring

ESP32 DevKit v1, IMU breakout (MPU-6500 family, I²C), jumper wires and a **data-capable** USB cable. No external pull-up resistors are used.

| IMU pin | ESP32 pin |
|---|---|
| VDD | **3V3** (not VIN/5V) |
| GND | GND |
| SDA | **GPIO21** |
| SCL | **GPIO22** |
| AD0 | GND (I²C address 0x68) |

## 2. One-time setup (fresh Ubuntu)

```bash
# System packages
sudo apt update
sudo apt install -y git curl cmake python3 python3-pip python3-venv

# PlatformIO
curl -fsSL -o get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
python3 get-platformio.py
echo 'export PATH="$PATH:$HOME/.platformio/penv/bin"' >> ~/.bashrc
source ~/.bashrc
pio --version

# Serial port permissions
curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules | sudo tee /etc/udev/rules.d/99-platformio-udev.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout $USER

# Docker
curl -fsSL https://get.docker.com | sudo sh
sudo usermod -aG docker $USER
```

**Log out and back in**, then check:

```bash
groups                   # should include dialout and docker
docker compose version
```

## 3. Get the code

```bash
git clone https://github.com/UBC-OpenRobotics/HETRA-Motion-Tracking.git
cd HETRA-Motion-Tracking
git checkout imu-tracking-ros
```

Run all `docker compose` commands from the repository root.

## 4. Build and flash the firmware

```bash
cd firmware/wrist_imu
pio run                  # first build is slow and needs internet
pio device list          # find the port, usually /dev/ttyUSB0
pio run -t upload        # add --upload-port /dev/ttyUSB0 if several devices are connected
cd ../..
```

If upload hangs at `Connecting...`, hold **BOOT** until `Writing at 0x...` appears.

## 5. Build the container and workspace

The first image build is slow and needs several GB of disk space.

```bash
docker compose build ros
docker compose up -d --no-deps ros
docker compose exec -T ros /entrypoint.sh colcon build --packages-select imu_processing
```

Rerun `colcon build` after changing `ros2_ws/src/imu_processing`.

## 6. Run the micro-ROS Agent (terminal 1)

With the ESP32 plugged in:

```bash
docker compose exec ros /entrypoint.sh ros2 launch imu_processing wrist_imu.launch.py serial_device:=/dev/ttyUSB0
```

This starts the Agent (defaults: `serial_device:=/dev/ttyUSB0`, `baud:=115200`) and `imu_listener`, which logs about one sample per second. Example output:

```
[imu_listener-2] [INFO] [1796266526.504755215] [imu_listener]: glove_imu accel [m/s^2] (-0.235, 0.223, 10.015) gyro [rad/s] (0.027, -0.048, -0.006)
[imu_listener-2] [INFO] [1796266527.507006341] [imu_listener]: glove_imu accel [m/s^2] (-0.271, 0.208, 10.020) gyro [rad/s] (0.029, -0.047, -0.003)
[imu_listener-2] [INFO] [1796266528.509400466] [imu_listener]: glove_imu accel [m/s^2] (-0.211, 0.235, 10.053) gyro [rad/s] (0.028, -0.050, -0.004)
```

To run the Agent without the listener:

```bash
docker compose exec ros /entrypoint.sh ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```

Start order doesn't matter. The ESP32 retries and reconnects automatically.

## 7. View readings (terminal 2)

```bash
docker compose exec ros /entrypoint.sh ros2 node list        # should include /wrist_imu
docker compose exec ros /entrypoint.sh ros2 topic list       # should include /imu/data
docker compose exec ros /entrypoint.sh ros2 topic echo --once --qos-reliability best_effort /imu/data
docker compose exec ros /entrypoint.sh ros2 topic hz /imu/data   # about 10 Hz
```

| Field | Meaning |
|---|---|
| `header.frame_id` | `glove_imu` |
| `header.stamp` | Time synchronised from the Agent (PC) |
| `linear_acceleration` | m/s², range ±2 g (±19.6 m/s²). Magnitude about 9.8 at rest. |
| `angular_velocity` | rad/s, range ±250 °/s (±4.36 rad/s). Near 0 at rest, no bias correction. |
| `orientation` | Not provided (`orientation_covariance[0] = -1`). Ignore `w: 1.0`. |
| Other covariances | 0 (unknown) |

To shut down, press Ctrl+C in terminal 1, then:

```bash
docker compose down --remove-orphans
```

## 8. Troubleshooting

| Symptom | Fix |
|---|---|
| Serial monitor shows garbage or the Agent can't use the port | Close all serial monitors. The port carries micro-ROS binary data and only one program should use it. |
| Upload fails: port busy | Stop the Agent before flashing. |
| No `/dev/ttyUSB*` | Try another data cable or USB port. Check `sudo dmesg -w` while plugging in. If it mentions `brltty`, run `sudo apt remove brltty` and replug. |
| `Permission denied` on the port or Docker | Check `groups` for `dialout` and `docker`, then log out and back in. |
| `/wrist_imu` never appears | The board connects only after the IMU replies, so check wiring first. Then check the port and baud rate, and press **EN**. If plugged in after the container started, run `docker compose restart ros` and launch again. |
| `/imu/data` stops publishing | Check for loose wires. The firmware retries the IMU automatically. |
| `ros2 topic echo` prints nothing | Add `--qos-reliability best_effort`. |
| `package 'imu_processing' not found` | Run the `colcon build` command in step 5. |
| Firmware build fails at the micro-ROS step | Check `git`, `cmake` and `python3-venv` are installed. In `firmware/wrist_imu`, run `pio run -t clean_microros`, then rebuild. |

## 9. Project layout

```
HETRA-Motion-Tracking/
├── README.microROS.md               # micro-ROS background
├── docker-compose.yaml              # 'ros' service and 'novnc' GUI
├── docker/
│   ├── Dockerfile                   # ros:humble-ros-base + micro-ROS Agent + dev tools
│   ├── entrypoint.sh                # sources ROS, Agent and workspace
│   ├── README.Docker.md             # Docker guide
│   └── README.USBIP.md              # USB forwarding for Windows hosts
├── firmware/wrist_imu/
│   ├── platformio.ini               # esp32dev, Arduino, micro-ROS humble, serial
│   └── src/main.cpp                 # IMU read and publisher
└── ros2_ws/src/imu_processing/
    ├── launch/wrist_imu.launch.py   # Agent + imu_listener
    └── imu_processing/imu_listener.py
```