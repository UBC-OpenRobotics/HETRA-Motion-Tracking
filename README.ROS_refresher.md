# ROS Refresher

This markdown summarizes the ROS2 workshop the leads gave. Check out the [full slides](https://docs.google.com/presentation/d/1Pvd3_3ERxqLjC3g2Sj_btkzDb2jGymXr_zjMt3YL_xk/edit?slide=id.h5729570bf4990784_30_148#slide=id.h5729570bf4990784_30_148) for more in depth explanation.

## Project Structure
Here's how our repository tree should look like:

```bash
HETRA-Motion-Tracking/
    docker/
    firmware/wrist_imu/         # platformio.ini and firmware code to flash the ESP32 with
    ros2_ws/
        src/                    # where all of our source code should be, each subfolder is a package
            marker_tracking/    # the camera stream package: ament_python (in python)
            imu_processing/     # the IMU processing package: either ament_python or ament_cmake
            sensor_fusion/      # sensor fusion package: ament_python
            bringup/            # global launch files across packages (not needed now)
            motion_tracking_interfaces/    # custom interfaces (optional): ament_cmake
        build/ install/ log/    # colcon/build output, should be gitignored
```

## Package Structure
I have merged the changes in main to this branch. Currently, we only have the marker-tracking package. To understand the main components of a ROS2 package, checkout the marker-tracking package tree:
```bash
ros2_ws/src/marker_tracking/    # the camera stream package: ament_python (in python)
    config/
    launch/
    marker_tracking/
    resource/
    test/
    package.xml
    setup.cfg
    setup.py

```

| Path | What it's for |
|---|---|
| `config/` | Parameters in `.yaml` files, loaded by launch files. |
| `launch/` | Launch files that start several nodes at once (including nodes from other packages), so we don't run them one by one. |
| `marker_tracking/` | **All** our Python source code and nodes. Can have subfolders. |
| `resource/` | Lowk don't know what this is for but I've never had the need to touch it |
| `test/` | Tests. |
| `package.xml` | Dependencies. Every library we `import` / `#include` goes here. `rosdep` reads it when the Docker image is built. |
| `setup.cfg` | Setup config. Usually no need to touch it. |
| `setup.py` | Most importantly, `entry_points`: every node is listed as `'executable_name = package_name.node_filename:main'`, which lets us run `ros2 run <package_name> <executable_name>`. If the package is in C++ (ament_cmake) then this would be a CMakeLists.txt file. |

## Creating a package
You don't have to make the folders yourselves. We can create a standard ROS2 package tree with either of these commands:
```bash
cd ~/ros2_ws/src   # packages must be created inside src/
ros2 pkg create <package_name> --build-type ament_python --dependencies rclpy # for python packages (uses rclpy client library)

# OR

cd ~/ros2_ws/src
ros2 pkg create <package_name> --build-type ament_cmake --dependencies rclcpp # for C++ packages (uses rclcpp client library)
```

## Building a package
After creating the package, build it and source it afterwards:
```bash
colcon build --packages-select <package_name> --symlink-install #the --symlink-install flag makes edits to existing Python script / Launch / YAML files apply instantly. New files and entry points still need a rebuild.

source install/setup.bash
```

If you add any new files or entry points, you want to rebuild (and source again):
```bash
colcon build --packages-select <package_name>

source install/setup.bash
```

## Sourcing ROS2 installation
Usually, you need to source ROS2 installation and the build every time you open a new ROS terminal, but I configured the Dockerfile to source those for you so you don't need to do that manually every time. If, for some reason, the terminal still does not recognize ros2, you could try sourcing it yourself: `source /opt/ros/humble/setup.bash`.

## Messages
The data that a publisher sends and a subscriber receives through a topic is called a Message. You can think of a Message type as a class/struct with just fields (no methods). For example, the [header message type](https://docs.ros.org/en/noetic/api/std_msgs/html/msg/Header.html) has three fields:
```bash
uint32 seq #sequence ID: consecutively increasing ID
time stamp
string frame_id
```

We can make a Message object with the Header type and fill in the fields:
```cpp
// in C++
auto msg = std_msgs::msg::Header();
msg.stamp = this->get_clock()->now();
msg.frame_id = "glove_imu";
```
```python
# in Python
msg = Header()
msg.stamp = self.get_clock().now().to_msg() # In Python, `now()` returns an `rclpy.time.Time`, so we call `.to_msg()` to convert it to the message type. In C++, `rclcpp::Time` converts automatically.
msg.frame_id = 'glove_imu'
```

We can make custom message types (i.e., interfaces) if we need to. For our project, we can just use the built in [IMU Message type](https://docs.ros.org/en/humble/p/sensor_msgs/msg/Imu.html) and [PoseStamped Message type](https://docs.ros2.org/foxy/api/geometry_msgs/msg/PoseStamped.html).


## Nodes
A node is just a script that we can call in a terminal or in a launch file. For the implementation details of a node, refer to the tutorial linked here:
- [Python node](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.html)
- [C++ node](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html)


## ROS Networking and Connecting to an MCU
Refer to the [microROS README](README.microROS.md).
