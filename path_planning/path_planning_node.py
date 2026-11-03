
"""ROS 2 Path Planning component."""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray


class PathPlanningNode(Node):
    """Receive planning inputs and publish a planned path."""

    def __init__(self):
        super().__init__("path_planning_node")

        # Store incoming data
        self.static_map = None
        self.vehicle_state = None
        self.target_available = False
        self.obstacle_detections = None

        # Path length parameter (metres)
        self.declare_parameter("straight_path_length", 2.0)

        # Subscribers
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            "/static_map",
            self.static_map_callback,
            10,
        )

        self.localization_subscription = self.create_subscription(
            Odometry,
            "/localization/vehicle_state",
            self.vehicle_state_callback,
            10,
        )

        self.target_subscription = self.create_subscription(
            Bool,
            "/target_available",
            self.target_available_callback,
            10,
        )

        self.obstacle_subscription = self.create_subscription(
            Detection2DArray,
            "/obstacle_detection",
            self.obstacle_detection_callback,
            10,
        )

        # Publisher
        self.path_publisher = self.create_publisher(
            Path,
            "/planned_path",
            10,
        )

        self.get_logger().info("Path Planning Node Started")

    def static_map_callback(self, message):
        """Receive and store the static map."""
        self.static_map = message

        self.get_logger().info(
            f"Static map received: "
            f"{message.info.width} x {message.info.height}"
        )

    def vehicle_state_callback(self, message):
        """Receive and store the vehicle state from Localization."""
        self.vehicle_state = message

        position = message.pose.pose.position

        self.get_logger().info(
            f"Vehicle position received: "
            f"x={position.x:.2f}, y={position.y:.2f}"
        )

    def target_available_callback(self, message):
        """Receive target availability and trigger path planning."""
        self.target_available = message.data

        self.get_logger().info(
            f"Target available: {self.target_available}"
        )

        if self.target_available:
            self.try_plan_path()

    def obstacle_detection_callback(self, message):
        """Receive and store obstacle detections."""
        self.obstacle_detections = message

        self.get_logger().info(
            f"Obstacle detections received: "
            f"{len(message.detections)}"
        )

    def try_plan_path(self):
        """Generate and publish a temporary straight path."""

        # Check whether required inputs are available
        if self.static_map is None:
            self.get_logger().warning(
                "Cannot plan path: static map is missing."
            )
            return

        if self.vehicle_state is None:
            self.get_logger().warning(
                "Cannot plan path: vehicle state is missing."
            )
            return

        # Get current vehicle position and orientation
        position = self.vehicle_state.pose.pose.position
        orientation = self.vehicle_state.pose.pose.orientation

        # Convert quaternion orientation into yaw
        yaw = math.atan2(
            2.0 * (
                orientation.w * orientation.z
                + orientation.x * orientation.y
            ),
            1.0 - 2.0 * (
                orientation.y ** 2
                + orientation.z ** 2
            ),
        )

        # Get the configured path length
        distance = float(
            self.get_parameter("straight_path_length").value
        )

        # Create a new Path message
        path_message = Path()
        path_message.header.stamp = self.get_clock().now().to_msg()
        path_message.header.frame_id = "map"

        # Generate 11 evenly spaced waypoints
        for i in range(11):
            step = distance * i / 10.0

            pose = PoseStamped()
            pose.header = path_message.header

            # Calculate waypoint position
            pose.pose.position.x = (
                position.x + step * math.cos(yaw)
            )
            pose.pose.position.y = (
                position.y + step * math.sin(yaw)
            )
            pose.pose.position.z = position.z

            # Set waypoint orientation
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)

            # Add waypoint to the path
            path_message.poses.append(pose)

        # Publish the generated path
        self.path_publisher.publish(path_message)

        self.get_logger().info(
            f"Temporary planned path published with "
            f"{len(path_message.poses)} waypoints."
        )


def main(args=None):
    """Initialize and run the Path Planning node."""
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


if __name__ == "__main__":
    main()
