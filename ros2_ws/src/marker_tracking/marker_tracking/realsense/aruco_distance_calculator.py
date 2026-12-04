import json
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ArucoDistanceCalculator(Node):

  def __init__(self):
    super().__init__('aruco_distance_calculator')
    self.subscription = self.create_subscription(
        String, '/aruco/transforms', self.listener_callback, 10
    )
    self.get_logger().info(
        'Aruco Distance Calculator started. Waiting for Marker 0 and Marker 1...'
    )

  def listener_callback(self, msg):
    try:
      data = json.loads(msg.data)
      markers = data.get('markers', [])

      # Create a dictionary to easily grab markers by their ID
      marker_dict = {}
      for m in markers:
        marker_dict[m['id']] = np.array(m['T_camera_marker'])

      # Check if both Marker 0 and Marker 1 are visible in the current frame
      if 0 in marker_dict and 1 in marker_dict:
        T_cam_marker0 = marker_dict[0]
        T_cam_marker1 = marker_dict[1]

        # Step 1: Invert Marker 0's matrix to change perspective
        T_marker0_cam = np.linalg.inv(T_cam_marker0)

        # Step 2: Multiply inverted Matrix 0 by Matrix 1 to get Marker 1 relative to Marker 0
        T_marker0_marker1 = np.dot(T_marker0_cam, T_cam_marker1)

        # Step 3: Extract translation components (x, y, z) from the last column
        x = T_marker0_marker1[0, 3]
        y = T_marker0_marker1[1, 3]
        z = T_marker0_marker1[2, 3]

        # Step 4: Calculate Euclidean distance (sqrt(x^2 + y^2 + z^2))
        distance = np.sqrt(x**2 + y**2 + z**2)

        self.get_logger().info(
            f'Distance between Marker 0 and 1: {distance:.4f} meters'
            f' (x={x:.3f}, y={y:.3f}, z={z:.3f})'
        )

    except json.JSONDecodeError as e:
      self.get_logger().error(f'Failed to parse JSON: {e}')
    except Exception as e:
      self.get_logger().error(f'Error computing relative pose: {e}')


def main(args=None):
  rclpy.init(args=args)
  node = ArucoDistanceCalculator()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()