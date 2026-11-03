"""Tests for straight-path generation in Path Planning."""

import math
from unittest.mock import Mock

import pytest
import rclpy

from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray
from path_planning.path_planning_node import PathPlanningNode


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    """Initialize ROS 2 for the test module."""
    initialized_here = not rclpy.ok()

    if initialized_here:
        rclpy.init()

    yield

    if initialized_here and rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def node():
    """Create a Path Planning node for testing."""
    test_node = PathPlanningNode()

    # Mock the publisher so we can inspect published messages
    test_node.path_publisher = Mock()

    yield test_node

    test_node.destroy_node()


def prepare_inputs(node, x=1.0, y=2.0, yaw=0.0):
    """Provide a static map and vehicle state."""

    node.static_map = OccupancyGrid()

    odometry = Odometry()
    odometry.pose.pose.position.x = x
    odometry.pose.pose.position.y = y

    # Convert yaw into quaternion orientation
    odometry.pose.pose.orientation.z = math.sin(yaw / 2.0)
    odometry.pose.pose.orientation.w = math.cos(yaw / 2.0)

    node.vehicle_state = odometry


def test_try_plan_path_publishes_11_waypoints(node):
    """Check that a 2-metre path contains 11 waypoints."""

    prepare_inputs(node)

    node.try_plan_path()

    node.path_publisher.publish.assert_called_once()

    published_path = node.path_publisher.publish.call_args.args[0]

    assert isinstance(published_path, Path)
    assert published_path.header.frame_id == "map"
    assert len(published_path.poses) == 11

    # Check starting position
    assert published_path.poses[0].pose.position.x == pytest.approx(1.0)
    assert published_path.poses[0].pose.position.y == pytest.approx(2.0)

    # Check ending position (2 metres ahead)
    assert published_path.poses[-1].pose.position.x == pytest.approx(3.0)
    assert published_path.poses[-1].pose.position.y == pytest.approx(2.0)


def test_path_follows_vehicle_heading(node):
    """Check that waypoints follow the vehicle's orientation."""

    prepare_inputs(node, x=1.0, y=2.0, yaw=math.pi / 2.0)

    node.try_plan_path()

    published_path = node.path_publisher.publish.call_args.args[0]

    # Vehicle faces positive Y direction
    assert published_path.poses[-1].pose.position.x == pytest.approx(1.0)
    assert published_path.poses[-1].pose.position.y == pytest.approx(4.0)


def test_path_uses_configured_length(node):
    """Check that the path length can be configured."""

    prepare_inputs(node)

    node.set_parameters([Parameter("straight_path_length", value=4.0)])

    node.try_plan_path()

    published_path = node.path_publisher.publish.call_args.args[0]

    # Starting at x=1.0, path should end at x=5.0
    assert len(published_path.poses) == 11
    assert published_path.poses[-1].pose.position.x == pytest.approx(5.0)


def test_path_waypoints_are_evenly_spaced(node):
    """Check that consecutive waypoints are 0.2 metres apart."""

    prepare_inputs(node)

    node.try_plan_path()

    published_path = node.path_publisher.publish.call_args.args[0]

    for i in range(10):
        current_x = published_path.poses[i].pose.position.x
        next_x = published_path.poses[i + 1].pose.position.x

        assert next_x - current_x == pytest.approx(0.2)


def test_try_plan_path_without_static_map(node):
    """Check that path generation stops when the map is missing."""

    node.vehicle_state = Odometry()

    node.try_plan_path()

    node.path_publisher.publish.assert_not_called()


def test_try_plan_path_without_vehicle_state(node):
    """Check that path generation stops when vehicle state is missing."""

    node.static_map = OccupancyGrid()

    node.try_plan_path()

    node.path_publisher.publish.assert_not_called()


def test_target_available_triggers_path_generation(node):
    """Check that a true target flag triggers path generation."""

    prepare_inputs(node)

    node.target_available_callback(Bool(data=False))
    node.path_publisher.publish.assert_not_called()

    node.target_available_callback(Bool(data=True))
    node.path_publisher.publish.assert_called_once()

    published_path = node.path_publisher.publish.call_args.args[0]

    assert len(published_path.poses) == 11


def test_static_map_callback(node):
    """Test receiving a static map."""
    message = OccupancyGrid()
    message.info.width = 20
    message.info.height = 20

    node.static_map_callback(message)

    assert node.static_map is message


def test_vehicle_state_callback(node):
    """Test receiving vehicle position from Localization."""
    message = Odometry()
    message.pose.pose.position.x = 1.5
    message.pose.pose.position.y = 2.5

    node.vehicle_state_callback(message)

    assert node.vehicle_state is message


def test_obstacle_detection_callback(node):
    """Test receiving obstacle detections."""
    message = Detection2DArray()

    node.obstacle_detection_callback(message)

    assert node.obstacle_detections is message
