"""Tests for the A* Path Planning ROS 2 node."""

import math
from unittest.mock import Mock

import pytest
import rclpy
from conftest import TEST_MAP_SETTINGS
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from vision_msgs.msg import Detection2DArray

from path_planning.path_planning_node import (
    PathPlanningNode,
    default_map_yaml,
    group_rectangles,
    yaw_from_quaternion,
)


def make_node(map_yaml, **settings):
    """Create a node that uses the given map and settings."""
    overrides = [Parameter("map_yaml", value=map_yaml)]
    overrides += [Parameter(name, value=v) for name, v in settings.items()]
    node = PathPlanningNode(parameter_overrides=overrides)
    node.path_publisher = Mock()  # inspect published messages
    return node


@pytest.fixture
def node(test_map_yaml):
    """Create a Path Planning node on the small test map."""
    test_node = make_node(test_map_yaml, **TEST_MAP_SETTINGS)

    yield test_node

    test_node.destroy_node()


def odometry(x, y, yaw=0.0):
    """Return an Odometry message at (x, y) facing yaw (rad)."""
    message = Odometry()
    message.pose.pose.position.x = x
    message.pose.pose.position.y = y
    message.pose.pose.orientation.z = math.sin(yaw / 2.0)
    message.pose.pose.orientation.w = math.cos(yaw / 2.0)
    return message


def goal_pose(x, y, frame_id="map"):
    """Return a PoseStamped goal at (x, y)."""
    message = PoseStamped()
    message.header.frame_id = frame_id
    message.pose.position.x = x
    message.pose.position.y = y
    return message


def published_path(node):
    """Return the Path given to the (mocked) publisher."""
    node.path_publisher.publish.assert_called_once()
    return node.path_publisher.publish.call_args.args[0]


def test_initial_state(node):
    """The map is loaded, no pose, goal or detections yet."""
    assert node.get_name() == "path_planning_node"
    assert node.map_data is not None
    assert node.vehicle_state is None
    assert node.goal is None
    assert node.obstacle_detections is None


def test_goal_triggers_path_publication(node):
    """Vehicle pose + goal publishes an A* path from the car to the goal."""
    node.vehicle_state_callback(odometry(0.5, 2.5))

    node.goal_callback(goal_pose(4.5, 2.5))

    path = published_path(node)
    assert isinstance(path, Path)
    assert path.header.frame_id == "map"
    first, last = path.poses[0].pose.position, path.poses[-1].pose.position
    assert (first.x, first.y) == pytest.approx((0.5, 2.5))
    assert (last.x, last.y) == pytest.approx((4.5, 2.5), abs=0.05)


def test_path_avoids_the_obstacle(node):
    """No point of the path lies inside the obstacle block."""
    node.vehicle_state_callback(odometry(0.5, 2.5))
    node.goal_callback(goal_pose(4.5, 2.5))

    path = published_path(node)

    for pose in path.poses:
        p = pose.pose.position
        assert not (1.5 <= p.x <= 3.5 and 1.5 <= p.y <= 3.5)


def test_path_orientation_faces_next_point(node):
    """Each pose faces the next point of the path."""
    node.vehicle_state_callback(odometry(0.5, 0.5))
    node.goal_callback(goal_pose(4.5, 0.5))

    poses = published_path(node).poses

    for current, nxt in zip(poses[:-1], poses[1:]):
        a, b = current.pose.position, nxt.pose.position
        yaw = 2.0 * math.atan2(current.pose.orientation.z, current.pose.orientation.w)
        expected = math.atan2(b.y - a.y, b.x - a.x)
        assert math.cos(yaw - expected) == pytest.approx(1.0)


def test_no_path_without_vehicle_state(node):
    """A goal without a vehicle pose publishes nothing."""
    node.goal_callback(goal_pose(4.5, 2.5))

    node.path_publisher.publish.assert_not_called()
    assert node.goal == (4.5, 2.5)


def test_no_path_without_goal(node):
    """Planning without a goal publishes nothing."""
    node.vehicle_state_callback(odometry(0.5, 2.5))

    assert node.try_plan_path() is None
    node.path_publisher.publish.assert_not_called()


def test_no_path_without_map():
    """A missing map file keeps the node alive but nothing is published."""
    test_node = make_node("/does/not/exist.yaml")
    try:
        assert test_node.map_data is None

        test_node.vehicle_state_callback(odometry(0.5, 2.5))
        test_node.goal_callback(goal_pose(4.5, 2.5))

        test_node.path_publisher.publish.assert_not_called()
    finally:
        test_node.destroy_node()


def test_no_path_when_route_is_blocked(node):
    """If A* finds no route, nothing is published."""
    node.map_data.blocked[:, 50] = True  # wall through the whole map
    node.vehicle_state_callback(odometry(0.5, 0.5))

    node.goal_callback(goal_pose(4.5, 0.5))

    node.path_publisher.publish.assert_not_called()


def test_goal_off_road_still_plans(node):
    """A goal inside the obstacle is moved to the road and planned."""
    node.vehicle_state_callback(odometry(0.5, 0.5))

    node.goal_callback(goal_pose(2.5, 2.5, frame_id="odom"))

    last = published_path(node).poses[-1].pose.position
    assert not (1.5 <= last.x <= 3.5 and 1.5 <= last.y <= 3.5)


def test_vehicle_state_callback(node):
    """The latest vehicle state is stored."""
    first, second = odometry(1.0, 1.0), odometry(1.5, 2.5)

    node.vehicle_state_callback(first)
    node.vehicle_state_callback(second)

    assert node.vehicle_state is second


def test_obstacle_detection_callback(node):
    """Obstacle detections are stored."""
    message = Detection2DArray()

    node.obstacle_detection_callback(message)

    assert node.obstacle_detections is message


def test_path_starts_in_the_car_direction(node):
    """The first 0.5 m of the path go straight ahead of the car."""
    node.vehicle_state_callback(odometry(0.75, 0.75, yaw=0.0))  # faces right

    node.goal_callback(goal_pose(4.25, 4.25))

    poses = published_path(node).poses
    near = [
        p.pose.position
        for p in poses
        if math.hypot(p.pose.position.x - 0.75, p.pose.position.y - 0.75) <= 0.5
    ]
    assert len(near) > 10
    assert all(p.y == pytest.approx(0.75) for p in near)


def test_start_straight_can_be_switched_off(test_map_yaml):
    """start_straight = 0 plans directly towards the goal."""
    test_node = make_node(test_map_yaml, start_straight=0.0, **TEST_MAP_SETTINGS)
    try:
        test_node.vehicle_state_callback(odometry(0.75, 0.75, yaw=0.0))
        test_node.goal_callback(goal_pose(0.75, 4.25))

        poses = published_path(test_node).poses
        assert poses[5].pose.position.x == pytest.approx(0.75, abs=0.06)
    finally:
        test_node.destroy_node()


def test_yaw_from_quaternion():
    """The yaw is read back from an orientation."""
    for yaw in (0.0, 1.2, -2.5):
        q = odometry(0.0, 0.0, yaw).pose.pose.orientation
        assert yaw_from_quaternion(q) == pytest.approx(yaw)


def test_default_map_is_mc26():
    """The default map parameter points to the shipped mc26 map."""
    assert default_map_yaml().endswith("maps/mc26.yaml")


def test_group_rectangles():
    """A flat list is grouped into rectangles, leftovers are ignored."""
    assert group_rectangles([1, 2, 3, 4, 5, 6, 7, 8, 9]) == [(1, 2, 3, 4), (5, 6, 7, 8)]
    assert group_rectangles([]) == []


def test_ros2_node_spin_up(node):
    """The node spins in an executor and receives a goal over ROS 2."""
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    helper = rclpy.create_node("goal_sender")
    odom_pub = helper.create_publisher(Odometry, "/localization/vehicle_state", 10)
    goal_pub = helper.create_publisher(PoseStamped, "/goal_pose", 10)
    executor.add_node(helper)
    try:
        end = time_now(node) + 5.0
        while time_now(node) < end and node.goal is None:
            odom_pub.publish(odometry(0.5, 2.5))
            if node.vehicle_state is not None:
                goal_pub.publish(goal_pose(4.5, 2.5))
            executor.spin_once(timeout_sec=0.05)

        published_path(node)
    finally:
        executor.remove_node(helper)
        executor.remove_node(node)
        helper.destroy_node()


def time_now(node):
    """Return the node clock time in seconds."""
    return node.get_clock().now().nanoseconds / 1e9
