# Introduction to micro-ROS
> If you need a refresher on ROS concepts, review [this](README.ROS_refresher.md) first.

## ROS Networking
The networking layer ROS2 uses to enable node-to-node communication (via topics, services, etc) is DDS (Data Distribution Service). You don't need to know the details of this communication protocol.

We can't just flash an ESP32 with a regular C++ node script, because an ESP32 doesn't have enough RAM for full DDS. That's why we need micro-ROS. So there are three components here:

1. Firmware code that we flash to the ESP32: needs to #include the <micro_ros_platformio.h> library and other ROS libraries needed. The libraries give you the normal ROS 2 concepts (nodes, publishers, subscribers, timers).

    You don't need to rewrite our firmware code. You just need to add the micro-ROS library and modify it so it publishes the data as a ROS 2 Message instead of printing it. On the wire it speaks a lightweight protocol called **Micro XRCE-DDS**.

2. **Upstream** micro-ROS Agent: a small program that talks XRCE-DDS to the ESP32 over serial or UDP and creates the *real* DDS entities on its behalf for our actual nodes to listen on. We call this agent in the host terminal or in a launch file with our other nodes (recommended).
3. Our other nodes (where we do bias correction bla bla bla): subscribe to /imu/data/ if they need the IMU data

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

## Your tasks (setting up microROS)
> I put the actual firmware coding part as the very last task as that requires setting up USBIP first, which can be a bit annoying.

0. Put micro-ROS in our Dockerfile and sourcing. The code below is from claude for your reference but I haven't tested this.
    ```bash
    # --- micro-ROS agent underlay ---
    WORKDIR /opt/uros_ws
    RUN git clone -b $ROS_DISTRO https://github.com/micro-ROS/micro-ROS-Agent.git src/micro-ROS-Agent \
    && git clone -b $ROS_DISTRO https://github.com/micro-ROS/micro_ros_msgs.git src/micro_ros_msgs \
    && apt-get update \
    && rosdep update && rosdep install --from-paths src --ignore-src -y \
    && . /opt/ros/$ROS_DISTRO/setup.sh \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log src \
    && rm -rf /var/lib/apt/lists/*
    ```

    ```bash
    # Interactive shells (docker compose exec ros bash) get the same environment.
    RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc \
    && echo "source /opt/uros_ws/install/local_setup.bash" >> ~/.bashrc #add this line after the ROS sourcing
    ```

1. [Create a ROS package](README.ROS_refresher.md#creating-a-package) for IMU processing. It could be in python or C++, up to you.

2. Make a node that subscribes to /imu/data and receives an [IMU message](https://docs.ros.org/en/humble/p/sensor_msgs/msg/Imu.html) and print it to the ROS terminal. Don't forget to add it to setup.py or CMakeLists.txt first and [rebuild](README.ROS_refresher.md#building-a-package). To test the node:

    1.) Call it on a terminal:
    ```bash
    # in terminal 1:
    ros2 run imu_processing <executable_name>
    ```

    2.) Manually send a fake IMU data at /imu/data:
    ```bash
    # in terminal 2:
    ros2 topic pub -r 100 --qos-reliability best_effort /imu/data sensor_msgs/msg/Imu "{
            header: {frame_id: 'glove_imu'},
            orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0},
            angular_velocity: {x: 0.0, y: 0.0, z: 0.0},
            linear_acceleration: {x: 0.0, y: 0.0, z: 9.81}
    }"
    ```

    3.) The data should get printed on terminal 1.


3. Make a launch file that calls 2 nodes: the IMU subscriber node in task 2, and the upstream micro-ROS agent. A tutorial on launch files can be found [here](https://docs.ros.org/en/foxy/Tutorials/Intermediate/Launch/Creating-Launch-Files.html).

    Since we built the micro-ROS agent in our ROS2 workspace (Task 0), we can call the agent just like any other node (haven't tested this tho):
    ```python
    Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            arguments=['serial', '--dev', '[YOUR BOARD PORT]', '-b', '115200'] # '-b 115200' is to pass in baud rate
            #add '-v6' to increase console output when troubleshooting
        )

    ```

4. Try launching the launch file from task 3, and test the IMU subscriber node again by sending a fake IMU data like in task 2. Make sure the node is called properly and is doing what you intend it to do.


5. Modify the firmware to make it a micro-ROS client that publishes IMU data at /imu/data topic instead of printing it.

    Add these fields in platformio.ini :
    ```bash
    board_microros_distro = humble # our ROS2 distribution is humble
    board_microros_transport = serial # either WiFi or serial
    lib_deps = https://github.com/micro-ROS/micro_ros_platformio # library dependency
    ```

    Refer to [micro-ROS documentation](https://github.com/micro-ROS/micro_ros_platformio) and [firmware examples](https://github.com/micro-ROS/micro_ros_platformio#examples) for reference.

6. Make sure you flash the ESP32 with the updated firmware before Task 7.

7. Configure USB/IP so Docker can see the ESP32 connection....good luck, hopefully it's not as bad as connecting the camera. Refer to [this guide](docker/README.USBIP.md).

8. Test everything all together and document.
