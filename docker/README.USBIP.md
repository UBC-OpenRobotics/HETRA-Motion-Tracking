# Connecting USB devices to the ROS container (USB/IP)

Docker Desktop runs containers inside a small Linux virtual machine (VM). That VM can't see USB devices plugged into your laptop, so the **RealSense camera** and the **ESP32** won't show up in the ROS container by default.

To connect them, we use a **USB/IP server** that shares a USB device over a network connection. The Docker VM attaches it as if it were plugged in. Each device is shared and attached separately, so you can connect the camera, the ESP32, or both.

> The steps below have been tested on Windows with Docker (WSL2 backend) and a RealSense D435 camera.

| Device | Shows up in the container as | Used by |
|---|---|---|
| RealSense camera | `/dev/video*` | `marker_tracking` (realsense launch file) |
| ESP32 | `/dev/ttyUSB0` (CP210x / CH340 boards) or `/dev/ttyACM0` (native USB, e.g. ESP32-S3) | micro-ROS agent, see the [microROS README](../README.microROS.md) |

### One Time Setup
1. **Install usbipd-win.** Open **PowerShell as Administrator** (right click → *Run as administrator*) and run:
   ```powershell
   winget install --interactive --exact dorssel.usbipd-win
   ```
   If you don't have `winget`, use the `.msi` from the [usbipd-win releases page](https://github.com/dorssel/usbipd-win/releases). Reopen PowerShell afterwards.
2. **Plug in the device(s).** Connect the RealSense camera with a USB 3.2 cable, and/or the ESP32 with a **data** USB cable (some cheap cables are charge-only and won't show up at all).
3. **Find each device's BUSID:**
   ```powershell
   usbipd list
   ```
   The output should look something like this:
   ```
   BUSID  VID:PID    DEVICE                                                        STATE
   2-3    8086:0b3a  Intel(R) RealSense(TM) Depth Camera 435i Depth, Intel(R) ...  Not shared
   1-4    10c4:ea60  Silicon Labs CP210x USB to UART Bridge (COM5)                  Not shared
   ```
   Write down the BUSID of each device. The BUSID changes if you use a different USB port.
   - **Camera:** Intel devices have VID `8086` (`2-3` in this example).
   - **ESP32:** look for the USB-to-serial chip on your board. Common ones are `10c4:ea60` (Silicon Labs CP210x), `1a86:7523` (CH340), or `303a:xxxx` (Espressif native USB on ESP32-S3/C3). It usually also shows a `COMx` port (`1-4` in this example).
4. **Share each device.** In PowerShell as Administrator, run `bind` once per device, **using your own BUSIDs**:
   ```powershell
   usbipd bind --busid 2-3   # camera
   usbipd bind --busid 1-4   # ESP32
   ```
   `usbipd list` should now say `Shared`. This stays after a reboot.

### Every Session
1. **Start Docker Desktop** and wait for it to finish starting.
2. **Attach each device.** Open a separate terminal (regular PowerShell is fine) for **each** device you want to use:
   ```powershell
   usbipd attach --wsl --busid 2-3 --auto-attach   # window 1: camera
   ```
   ```powershell
   usbipd attach --wsl --busid 1-4 --auto-attach   # window 2: ESP32
   ```
   **Leave these windows open.** `--auto-attach` re-attaches a device whenever it disconnects. RealSense cameras do this when the driver starts, and ESP32s do it when they reset. `usbipd list` should now say `Attached`.

   > While the ESP32 is attached to the container, **Windows can't see its COM port**. To flash new firmware, see [Flashing the ESP32](#flashing-the-esp32).
3. If you already have a running container, stop it first (`docker compose down`). If not, continue to step 4.
4. Start the container:
   ```powershell
   docker compose up -d
   ```
   NOTE: simply running `docker compose restart ros` does NOT work. Devices have to be attached *before* the container is created, which is why you need step 3 if you already have a running container.
5. Go to [Check and run the camera](#check-and-run-the-camera) and/or [Check and run the ESP32](#check-and-run-the-esp32).

When you're done with a device, press `Ctrl+C` in its attach window and run `usbipd detach --busid <BUSID>`.

---

## Check and run the camera

1. Open the ros terminal:

    ```
    docker compose exec ros bash
    ```
    The subsequent steps are all done within this terminal.

2. Inside the ros terminal, check that the RealSense SDK can see the camera:

    ```bash
    rs-enumerate-devices --compact
    ```

    You should see the camera name and serial number. If the command isn't found, run `ls /dev/video*` instead. You should see several `/dev/videoX` entries.

3. Build the workspace and load it into this terminal:

    ```bash
    cd ~/ros2_ws
    colcon build --packages-select marker_tracking
    source install/setup.bash
    ```

    You only need to rebuild the first time, and again after you change anything in `marker_tracking`, including `config/realsense_params.yaml` and the launch file. ROS runs the installed copy in `install/`, not the files in `src/`, so an edit without a rebuild has no effect. You do need `source install/setup.bash` in every new terminal.

4. Launch the realsense camera launch file:

    ```bash
    ros2 launch marker_tracking realsense_camera.launch.py
    ```

5. In a second container terminal, check that images are arriving:

    ```bash
    ros2 topic list            # should include /camera/camera/color/image_raw
    ros2 topic hz /camera/camera/color/image_raw
    ```

6. To look at the frames/image, run rviz and open the display at http://localhost:8080/vnc.html
    ```
    rviz2
    ```

7. Set the **fixed frame** to **camera_color_frame**
8. **Add Display**: click Add → By topic tab → /camera → /camera → /color → image_raw → choose Image and click OK. You should see a new display in the bottom left corner.

---

## Check and run the ESP32

The ESP32 should already be flashed with the micro-ROS firmware (`firmware/wrist_imu/`). For how the firmware and agent work, see the [microROS README](../README.microROS.md).

1. Open the ros terminal:

    ```
    docker compose exec ros bash
    ```

2. Check that the serial port shows up:

    ```bash
    ls -l /dev/ttyUSB* /dev/ttyACM*
    ```

    You should see `/dev/ttyUSB0` (CP210x / CH340 boards) or `/dev/ttyACM0` (native USB boards). Use whichever one appears in the next step. The line should also show the group `dialout`.

3. Start the micro-ROS agent. You can use a launch file or call it directly in the terminal. The baud rate (`-b`) **must match** `UROS_BAUD` in the firmware:

    ```bash
    ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600 -v4
    ```

    Within a few seconds you should see the agent log a new session and a publisher being created. If nothing happens, press the ESP32's **EN/RST** button to restart it. On the board, the LED turns on once it's connected.

4. In a second container terminal, check that IMU data is arriving:

    ```bash
    ros2 topic list               # should include /imu/data
    ros2 topic hz /imu/data       # should be ~100 Hz
    ros2 topic echo /imu/data --qos-reliability best_effort
    ```

---

## Flashing the ESP32

A USB device can only be used by **one side at a time**: Windows *or* the container. Flash from Windows (PlatformIO in VS Code), so you need to give the ESP32 back to Windows first:

1. Stop the micro-ROS agent in the container (`Ctrl+C`).
2. In the ESP32's attach window, press `Ctrl+C`, then run:
   ```powershell
   usbipd detach --busid 1-4
   ```
   The ESP32 now shows up as a `COMx` port on Windows again.
3. Build and upload with PlatformIO as usual.
4. Re-attach it to the container:
   ```powershell
   usbipd attach --wsl --busid 1-4 --auto-attach
   ```
5. If the serial port doesn't appear in the container, recreate the container (`docker compose down`, then `docker compose up -d`), then go back to [Check and run the ESP32](#check-and-run-the-esp32).

You don't need to `unbind` to flash. `detach` is enough, and the device stays `Shared`.

---

## Common issues

### Both devices

- **The device doesn't show up in `usbipd list` / `usbip list`.** Try another USB port or cable, and close any app using the device (camera apps, Arduino/PlatformIO serial monitor).

- **`usbipd bind` says the device is in use (Windows).** Close camera apps and serial monitors and try again. As a last resort, run `usbipd bind --busid <BUSID> --force` (Administrator), then unplug and replug.

- **`usbipd attach --wsl` fails with a WSL or distribution error (WSL 2 engine).** Make sure Docker Desktop is fully started, then update WSL by running `wsl --update` in PowerShell and restarting Docker Desktop. If it still fails, install Ubuntu with `wsl --install -d Ubuntu`, open it once to finish setup, then try again.

- **`usbip list -r host.docker.internal` hangs or can't connect (B, C).** Check that the server is running: on Windows, `usbipd list` shows `Shared`; on Mac, the `host` window is still open. On Windows, allow inbound TCP port 3240 in Windows Defender Firewall. On Mac, if you changed the address to `127.0.0.1` and it can't connect, change it back to `0, 0, 0, 0`, rebuild, and only run the server on a trusted network.

- **The server crashes on startup (C).** Run it with `sudo`. If it still crashes, unplug other USB devices so it has fewer devices to open.

- **The device attached, but it isn't in the container.** The device has to be attached *before* the container is created. Run `docker compose down`, then `docker compose up -d`. (`docker compose restart ros` isn't enough.)

- **Sharing on public Wi-Fi.** While a device is shared, other computers on the network may be able to attach it. On Windows, run `usbipd unbind --busid <BUSID>` when you're finished. On Mac, stop the server with `Ctrl+C`.

### Camera

- **`Cannot open '/dev/video0' Last Error: Permission denied`.** The `ros` user isn't in the `video` group. Make sure your `docker-compose.yaml` has `video` in `group_add` under the `ros` service (pull the latest version of the repo), then recreate the container with `docker compose up -d`. A plain `restart` doesn't apply compose changes. Inside the container, `id` should list `44(video)`.

- **"Frames didn't arrive within 5 seconds" or "Incomplete video frame detected" or dropped frames.** USB/IP is slower than a direct USB connection. Keep the resolution and frame rate low (640x480 at 30 fps, like in `config/realsense_params.yaml`), keep the point cloud off, and make sure the camera is on a USB 3 port. `rs-enumerate-devices` should show the USB type as `3.2`. If it says `2.1`, try another port or cable. If it still doesn't work, try to lower the resolution by half.

### ESP32

- **`Permission denied` on `/dev/ttyUSB0`.** The `ros` user isn't in the `dialout` group. Make sure `group_add` includes `dialout` (see [One Time Setup](#one-time-setup) step 5), then recreate the container. Inside the container, `id` should list `dialout`. If it does and it still fails, run `ls -ln /dev/ttyUSB0` and check that the group ID shown matches the `dialout` ID from `id`. If it doesn't, put that number in `group_add` instead (e.g. `group_add: [video, "20"]`).

- **No `/dev/ttyUSB*` or `/dev/ttyACM*` in the container, but `usbipd list` says `Attached`.** First recreate the container (see above). If it's still missing, run `dmesg | tail -n 20` in the container right after attaching. If you don't see a line mentioning `cp210x`, `ch341` or `cdc_acm`, the Docker VM doesn't have the driver for your board's USB chip. Update WSL (`wsl --update`) and Docker Desktop, or try a board with a different USB-to-serial chip.

- **The agent starts but never shows a session.** In order of likelihood:
  1. The baud rate doesn't match between `-b` and the firmware's `UROS_BAUD`.
  2. The firmware's `board_microros_distro` doesn't match the container's ROS distro (`echo $ROS_DISTRO`).
  3. Something else has the port open, such as a second agent or a serial monitor. Only one program can use the port at a time.
  4. The firmware prints debug text on the same serial port micro-ROS uses.

  Press the ESP32's EN/RST button after fixing any of these.

- **The agent connects, then the session keeps dropping.** Check the cable and port first. Then make sure nothing in the firmware blocks for a long time (long `delay()` calls), which stops micro-ROS from responding to the agent.

- **PlatformIO can't find the COM port when flashing.** The ESP32 is still attached to the container. Detach it first, as described in [Flashing the ESP32](#flashing-the-esp32).

- **`ros2 topic echo /imu/data` shows nothing, but `ros2 topic list` has the topic.** The firmware publishes with best-effort QoS. Add `--qos-reliability best_effort` to `echo`, and use `qos_profile_sensor_data` in your subscriber nodes.
