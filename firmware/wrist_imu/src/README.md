# wrist_imu: ESP32 IMU firmware (no ROS)

This firmware runs on an ESP32, reads accelerometer and gyroscope data from an IMU over I²C, and prints it to your computer's serial terminal (115200 baud) about 10 times a second.

**ROS is not needed.** All you need is the ESP32, the IMU, a USB cable and PlatformIO.

---

## 1. Hardware

| Item | Notes |
|---|---|
| ESP32 DevKit v1 | PlatformIO board `esp32dev` |
| IMU breakout | MPU-6500 / MPU-9250 family, I²C |
| USB cable | Must be a **data** cable. Many cables are charge-only and won't show up as a serial port. |
| Jumper wires | 5 wires |

## 2. Wiring

| IMU pin | ESP32 DevKit v1 pin |
|---|---|
| VDD | **3V3** (not VIN/5V) |
| GND | GND |
| SDA | **GPIO21** (D21) |
| SCL | **GPIO22** (D22) |
| AD0 | GND (sets I²C address to 0x68) |

No other connections are needed.

---

## 3. One-time setup (fresh Ubuntu)

### 3.1 Install system packages

```bash
sudo apt update
sudo apt install -y git curl python3 python3-venv
```

### 3.2 Install PlatformIO Core (the build/flash tool)

```bash
curl -fsSL -o get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
python3 get-platformio.py
```

Add PlatformIO to your `PATH` so the `pio` command works in every terminal:

```bash
echo 'export PATH="$PATH:$HOME/.platformio/penv/bin"' >> ~/.bashrc
source ~/.bashrc
pio --version
```

> You can install the **PlatformIO IDE** extension in VS Code instead. It ships the same `pio` tool. The commands below work in its built-in terminal.

### 3.3 Serial port permissions

Install PlatformIO's udev rules and add yourself to the `dialout` group:

```bash
curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules | sudo tee /etc/udev/rules.d/99-platformio-udev.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo usermod -aG dialout $USER
```

**Log out and log back in** (or reboot) so the group change applies. Check it:

```bash
groups   # the list should include "dialout"
```

---

## 4. Build, flash and view readings

### 4.1 Get the code

```bash
git clone https://github.com/UBC-OpenRobotics/HETRA-Motion-Tracking.git
cd HETRA-Motion-Tracking
git checkout imu-firmware
cd firmware/wrist_imu
```

Run all the following commands from `firmware/wrist_imu` (the folder containing `platformio.ini`).

### 4.2 Build

```bash
pio run
```

### 4.3 Plug in the ESP32 and find its port

```bash
pio device list
```

The board usually shows up as `/dev/ttyUSB0`, or sometimes `/dev/ttyACM0`.

### 4.4 Flash

```bash
pio run -t upload
```

If more than one serial device is connected, name the port: `pio run -t upload --upload-port /dev/ttyUSB0`.

### 4.5 Open the serial monitor

```bash
pio device monitor -b 115200
```

(Add `-p /dev/ttyUSB0` if needed. Exit the monitor with **Ctrl+C**.)

The `WHO_AM_I` line prints **only once**, about 3 s after the board resets. If you opened the monitor too late and missed it, press the **EN** (reset) button on the ESP32.

---

## 5. Expected output

The format comes from `src/main.cpp`. The numbers below are illustrative, for a board lying flat and still:

```
WHO_AM_I: 0x70 (0x70 = MPU-6500)
acc[g] 0.012 -0.004 1.002 | gyro[dps] -0.53 0.84 0.11
acc[g] 0.011 -0.005 1.001 | gyro[dps] -0.61 0.76 0.15
...
```

| Field | Meaning | Unit | Range |
|---|---|---|---|
| `acc[g] x y z` | Linear acceleration | g (1 g ≈ 9.81 m/s²) | ±2 g |
| `gyro[dps] x y z` | Angular rate | degrees per second | ±250 °/s |



---

## 6. Troubleshooting

### Port not found / `pio device list` shows nothing
- Try another USB cable. Charge-only cables are the most common cause.
- Try another USB port, and avoid unpowered hubs.
- Run `sudo dmesg -w`, then plug the board in. You should see a `ttyUSB` or `ttyACM` line.
- If `dmesg` shows the device connecting and then immediately disconnecting (often mentioning `brltty`), the braille-display service is taking the port. Remove it with `sudo apt remove brltty`, then replug.

### `Permission denied` on `/dev/ttyUSB0`
- Make sure you did [step 3.3](#33-serial-port-permissions) and **logged out and back in**.
- `groups` must list `dialout`.

### Upload stuck at `Connecting........_____`
1. Run the upload again.
2. When `Connecting...` appears, press and **hold the BOOT button** on the ESP32.
3. Release it once `Writing at 0x...` appears.

Also close any open serial monitor first, because it holds the port.

### Garbled text in the monitor
- Make sure the baud rate is 115200 (`pio device monitor -b 115200`).
- A few garbage characters right after a reset are normal (boot messages). Only steady garbage is a problem.

### `read failed, check wiring` (repeating) or `WHO_AM_I: 0xFF`
The ESP32 is getting no reply from the IMU over I²C.
- Check SDA → **GPIO21** and SCL → **GPIO22**. Swapped SDA/SCL is common.
- Check that VDD goes to **3V3** and GND goes to GND.
- Check that **AD0 goes to GND**. If AD0 is floating or high, the IMU answers at 0x69 instead of 0x68.
- Check for loose jumpers or bad header solder joints on the breakout.
- Press **EN** to reset after fixing wiring. The wake-up command is only sent at startup.

---

## Project layout

```
firmware/wrist_imu/
├── platformio.ini   # board: esp32dev, framework: arduino, monitor_speed: 115200
├── src/main.cpp     # all firmware code
└── include/  lib/  test/   # PlatformIO default folders (unused)
```