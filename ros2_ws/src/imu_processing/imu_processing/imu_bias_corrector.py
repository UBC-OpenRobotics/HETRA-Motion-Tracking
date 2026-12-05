from statistics import fmean
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger


CALIBRATION_SAMPLES = 50
CALIBRATION_TIMEOUT_S = 10.0
MAX_GYRO_SPAN_RAD_S = 0.10


class ImuBiasCorrector(Node):
    def __init__(self):
        super().__init__('imu_bias_corrector')
        self.bias = None
        self.calibration_samples = []
        self.calibration_deadline = None
        self.publisher = self.create_publisher(Imu, '/imu/data_corrected', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            Imu, '/imu/data', self.correct_sample, qos_profile_sensor_data
        )
        self.calibration_service = self.create_service(
            Trigger, '/imu/calibrate_gyro', self.start_calibration
        )
        self.calibration_timer = self.create_timer(1.0, self.check_calibration_timeout)

    def start_calibration(self, _request, response):
        self.calibration_samples.clear()
        self.calibration_deadline = monotonic() + CALIBRATION_TIMEOUT_S
        response.success = True
        response.message = f'Collecting {CALIBRATION_SAMPLES} samples. Keep the IMU still.'
        return response

    def check_calibration_timeout(self):
        if self.calibration_deadline is not None and monotonic() >= self.calibration_deadline:
            self.calibration_deadline = None
            self.calibration_samples.clear()
            self.get_logger().warning('Gyro calibration timed out. Check /imu/data and retry.')

    def finish_calibration(self):
        axes = tuple(zip(*self.calibration_samples))
        self.calibration_deadline = None
        self.calibration_samples.clear()
        if any(max(axis) - min(axis) > MAX_GYRO_SPAN_RAD_S for axis in axes):
            self.get_logger().warning('Gyro readings changed during calibration. Hold still and retry.')
            return

        self.bias = tuple(fmean(axis) for axis in axes)
        x, y, z = self.bias
        self.get_logger().info(f'Gyro bias set to ({x:.4f}, {y:.4f}, {z:.4f}) rad/s.')

    def correct_sample(self, message):
        self.check_calibration_timeout()
        gyro = message.angular_velocity
        if self.calibration_deadline is not None:
            self.calibration_samples.append((gyro.x, gyro.y, gyro.z))
            if len(self.calibration_samples) == CALIBRATION_SAMPLES:
                self.finish_calibration()

        if self.bias is not None:
            bias_x, bias_y, bias_z = self.bias
            gyro.x -= bias_x
            gyro.y -= bias_y
            gyro.z -= bias_z
            self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ImuBiasCorrector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
