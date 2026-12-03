import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuListener(Node):
    def __init__(self):
        super().__init__('imu_listener')
        self.subscription = self.create_subscription(
            Imu, '/imu/data', self.log_sample, qos_profile_sensor_data
        )

    def log_sample(self, message):
        accel = message.linear_acceleration
        gyro = message.angular_velocity
        self.get_logger().info(
            f'{message.header.frame_id} '
            f'accel [m/s^2] ({accel.x:.3f}, {accel.y:.3f}, {accel.z:.3f}) '
            f'gyro [rad/s] ({gyro.x:.3f}, {gyro.y:.3f}, {gyro.z:.3f})',
            throttle_duration_sec=1.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = ImuListener()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
