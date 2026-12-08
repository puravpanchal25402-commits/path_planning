"""ROS 2 Path Planning node: A* path from the vehicle position to a goal.

Inputs:
    /goal_pose                   geometry_msgs/PoseStamped (RViz or decision)
    /localization/vehicle_state  nav_msgs/Odometry (start of the path)
    /obstacle_detection          vision_msgs/Detection2DArray (stored, later)
Output:
    /planned_path                nav_msgs/Path (points only, no speed)

Smoothing and the speed profile are done by the trajectory planning node.
"""

import math
import os
import time

import rclpy
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray

from path_planning import map_tools

# warn if start or goal had to be moved further than this to reach the road
OFF_ROAD_WARNING_M = 0.30


def yaw_from_quaternion(q):
    """Return the yaw angle (rad) of a geometry_msgs Quaternion."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def default_map_yaml():
    """Return the path of the mc26 map installed with the package."""
    try:
        share = get_package_share_directory("path_planning")
    except PackageNotFoundError:
        # not installed (e.g. pytest from the source folder)
        share = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    return os.path.join(share, "maps", "mc26.yaml")


def group_rectangles(values):
    """Group a flat list [x0, y0, x1, y1, x0, y0, ...] into 4-tuples."""
    return [
        tuple(int(values[i + k]) for k in range(4))
        for i in range(0, len(values) - 3, 4)
    ]


class PathPlanningNode(Node):
    """Plan an A* path on the static map and publish it as /planned_path."""

    def __init__(self, **kwargs):
        """Initialize the Path Planning node and prepare the map."""
        super().__init__("path_planning_node", **kwargs)

        # Parameters
        self.declare_parameter("map_yaml", default_map_yaml())
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("half_width", map_tools.HALF_WIDTH)
        self.declare_parameter("margin", map_tools.MARGIN)
        self.declare_parameter("centre_dist", map_tools.CENTRE_DIST)
        self.declare_parameter("centre_weight", map_tools.CENTRE_WEIGHT)
        self.declare_parameter("line_width_px", map_tools.LINE_WIDTH)
        self.declare_parameter("min_blob_px", map_tools.MIN_BLOB_PX)
        self.declare_parameter("wall_borders", list(map_tools.WALL_BORDERS))
        self.declare_parameter(
            "no_margin_areas",
            [v for area in map_tools.NO_MARGIN_AREAS for v in area],
        )
        # m, the path first goes this far straight ahead of the car (0 = off)
        self.declare_parameter("start_straight", 0.5)

        # Latest received data
        self.map_data = None
        self.vehicle_state = None
        self.goal = None
        self.obstacle_detections = None

        # Subscribers
        self.goal_subscription = self.create_subscription(
            PoseStamped,
            "/goal_pose",
            self.goal_callback,
            10,
        )

        self.localization_subscription = self.create_subscription(
            Odometry,
            "/localization/vehicle_state",
            self.vehicle_state_callback,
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

        self.load_map()

        self.get_logger().info("Path Planning Node Started")

    def load_map(self):
        """Load and prepare the map given by the map_yaml parameter."""
        yaml_path = self.get_parameter("map_yaml").value
        areas = list(self.get_parameter("no_margin_areas").value)
        self.get_logger().info(f"Preparing map {yaml_path} (a few seconds) ...")
        try:
            self.map_data = map_tools.prepare_map(
                yaml_path,
                half_width=float(self.get_parameter("half_width").value),
                margin=float(self.get_parameter("margin").value),
                centre_dist=float(self.get_parameter("centre_dist").value),
                centre_weight=float(self.get_parameter("centre_weight").value),
                line_width=int(self.get_parameter("line_width_px").value),
                min_blob_px=int(self.get_parameter("min_blob_px").value),
                wall_borders=list(self.get_parameter("wall_borders").value),
                no_margin_areas=group_rectangles(areas),
            )
        except Exception as error:  # keep the node alive and report the problem
            self.map_data = None
            self.get_logger().error(f"Cannot load map {yaml_path}: {error}")
            return False

        height, width = self.map_data.blocked.shape
        self.get_logger().info(
            f"Map ready: {width} x {height} cells, "
            f"resolution {self.map_data.resolution} m"
        )
        return True

    def goal_callback(self, message):
        """Receive a goal and plan a path to it."""
        frame_id = self.get_parameter("frame_id").value
        if message.header.frame_id and message.header.frame_id != frame_id:
            self.get_logger().warning(
                f"Goal is in frame '{message.header.frame_id}', "
                f"expected '{frame_id}'. Using it without transform."
            )

        self.goal = (message.pose.position.x, message.pose.position.y)
        self.get_logger().info(
            f"Goal received: x={self.goal[0]:.2f}, y={self.goal[1]:.2f}"
        )

        self.try_plan_path()

    def vehicle_state_callback(self, message):
        """Receive and store the vehicle state from Localization."""
        first = self.vehicle_state is None
        self.vehicle_state = message

        if first:
            position = message.pose.pose.position
            self.get_logger().info(
                f"Vehicle position received: x={position.x:.2f}, y={position.y:.2f}"
            )

    def obstacle_detection_callback(self, message):
        """Receive and store obstacle detections (for later replanning)."""
        self.obstacle_detections = message

        self.get_logger().debug(
            f"Obstacle detections received: {len(message.detections)}"
        )

    def try_plan_path(self):
        """Plan an A* path from the vehicle to the goal and publish it.

        Return the published Path message, or None if no path was published.
        """
        if self.map_data is None:
            self.get_logger().warning("Cannot plan path: map is not loaded.")
            return None

        if self.vehicle_state is None:
            self.get_logger().warning("Cannot plan path: vehicle state is missing.")
            return None

        if self.goal is None:
            self.get_logger().warning("Cannot plan path: no goal received.")
            return None

        position = self.vehicle_state.pose.pose.position
        start = (position.x, position.y)
        yaw = yaw_from_quaternion(self.vehicle_state.pose.pose.orientation)
        straight = float(self.get_parameter("start_straight").value)

        t0 = time.perf_counter()
        points, info = map_tools.plan_path(
            self.map_data, start, self.goal, start_yaw=yaw, start_straight=straight
        )
        duration = time.perf_counter() - t0

        if straight > 0.0 and points is not None and not info["straight_start"]:
            self.get_logger().warning(
                "Path does not start in the car's direction (road ahead blocked "
                "or goal behind the car): the car has to turn at the start."
            )

        for name, moved in zip(("Vehicle position", "Goal"), info["moved"]):
            if moved > OFF_ROAD_WARNING_M:
                self.get_logger().warning(
                    f"{name} is {moved:.2f} m away from the drivable road "
                    "and was moved onto it. Does localization use the same map?"
                )

        if points is None:
            self.get_logger().error("No path found from the vehicle to the goal.")
            return None

        path_message = self.build_path_message(points)
        self.path_publisher.publish(path_message)

        self.get_logger().info(
            f"Planned path published: {info['length']:.2f} m, "
            f"{len(path_message.poses)} points, planned in {duration:.2f} s"
            + (", straight start" if info.get("straight_start") else "")
        )
        return path_message

    def build_path_message(self, points):
        """Build a nav_msgs/Path; each pose faces the next point."""
        path_message = Path()
        path_message.header.stamp = self.get_clock().now().to_msg()
        path_message.header.frame_id = self.get_parameter("frame_id").value

        yaw = 0.0
        for i, (x, y) in enumerate(points):
            if i + 1 < len(points):
                next_x, next_y = points[i + 1]
                yaw = math.atan2(next_y - y, next_x - x)

            pose = PoseStamped()
            pose.header = path_message.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            path_message.poses.append(pose)

        return path_message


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
