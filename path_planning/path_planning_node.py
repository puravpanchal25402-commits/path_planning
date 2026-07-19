"""ROS 2 Path Planning component."""

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray


class PathPlanningNode(Node):
    """Receive planning inputs and publish a planned path."""

    def __init__(self):
        """Initialize subscribers, publisher, and stored input data."""
        super().__init__('path_planning_node')

        # Latest received data
        self.static_map = None
        self.vehicle_state = None
        self.target_available = False
        self.obstacle_detections = None

        # Subscriber: Map Server
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            '/static_map',
            self.static_map_callback,
            10,
        )

        # Subscriber: Localization
        self.localization_subscription = self.create_subscription(
            Odometry,
            '/localization/vehicle_state',
            self.vehicle_state_callback,
            10,
        )

        # Subscriber: Decision Module
        self.target_subscription = self.create_subscription(
            Bool,
            '/target_available',
            self.target_available_callback,
            10,
        )

        # Subscriber: Obstacle Detection Module
        self.obstacle_subscription = self.create_subscription(
            Detection2DArray,
            '/obstacle_detection',
            self.obstacle_detection_callback,
            10,
        )

        # Publisher: Trajectory Planning
        self.path_publisher = self.create_publisher(
            Path,
            '/planned_path',
            10,
        )

        self.get_logger().info('Path Planning Node Started')

    def static_map_callback(self, message):
        """Store the latest static occupancy-grid map."""
        self.static_map = message

        self.get_logger().info(
            f'Static map received: '
            f'{message.info.width} x {message.info.height}',
        )

    def vehicle_state_callback(self, message):
        """Store the latest vehicle state from Localization."""
        self.vehicle_state = message

        position = message.pose.pose.position

        self.get_logger().info(
            f'Vehicle position received: '
            f'x={position.x:.2f}, y={position.y:.2f}',
        )

    def target_available_callback(self, message):
        """Store the target availability state from Decision Module."""
        self.target_available = message.data

        self.get_logger().info(
            f'Target available: {self.target_available}',
        )

        if self.target_available:
            self.try_plan_path()

    def obstacle_detection_callback(self, message):
        """Store the latest obstacle detections."""
        self.obstacle_detections = message

        self.get_logger().info(
            f'Obstacle detections received: '
            f'{len(message.detections)}',
        )

    def try_plan_path(self):
        """Check required inputs and publish a temporary empty path."""
        if self.static_map is None:
            self.get_logger().warning(
                'Cannot plan path: static map is missing.',
            )
            return

        if self.vehicle_state is None:
            self.get_logger().warning(
                'Cannot plan path: vehicle state is missing.',
            )
            return

        path_message = Path()

        path_message.header.stamp = self.get_clock().now().to_msg()
        path_message.header.frame_id = 'map'

        self.path_publisher.publish(path_message)

        self.get_logger().info(
            'Temporary planned path published.',
        )


def main(args=None):
    """Run the Path Planning ROS 2 node."""
    rclpy.init(args=args)

    node = PathPlanningNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
