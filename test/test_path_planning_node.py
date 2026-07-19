"""Unit and ROS 2 spin-up tests for the Path Planning node."""

import threading
import time
import unittest
from unittest.mock import MagicMock

import rclpy
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray

from path_planning.path_planning_node import PathPlanningNode


class TestPathPlanningNode(unittest.TestCase):
    """Test the Path Planning node and its ROS 2 execution."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS 2 before running the tests."""
        cls.started_rclpy = False

        if not rclpy.ok():
            rclpy.init()
            cls.started_rclpy = True

    @classmethod
    def tearDownClass(cls):
        """Shut down ROS 2 after all tests finish."""
        if cls.started_rclpy and rclpy.ok():
            rclpy.shutdown()

    def setUp(self):
        """Create the Path Planning node before every test."""
        self.node = PathPlanningNode()

    def tearDown(self):
        """Destroy the Path Planning node after every test."""
        self.node.destroy_node()

    def test_node_creation(self):
        """Verify that the node is created with the correct name."""
        self.assertEqual(
            self.node.get_name(),
            "path_planning_node",
        )

    def test_initial_state(self):
        """Verify the initial state of the Path Planning node."""
        self.assertIsNone(self.node.static_map)
        self.assertIsNone(self.node.vehicle_state)
        self.assertFalse(self.node.target_available)
        self.assertIsNone(self.node.obstacle_detections)

    def test_static_map_callback(self):
        """Verify that the static map callback stores the message."""
        message = OccupancyGrid()

        self.node.static_map_callback(message)

        self.assertIs(self.node.static_map, message)

    def test_vehicle_state_callback(self):
        """Verify that the vehicle state callback stores the message."""
        message = Odometry()

        self.node.vehicle_state_callback(message)

        self.assertIs(self.node.vehicle_state, message)

    def test_target_available_callback_true(self):
        """Verify that an available target is stored."""
        message = Bool()
        message.data = True

        self.node.target_available_callback(message)

        self.assertTrue(self.node.target_available)

    def test_target_available_callback_false(self):
        """Verify that an unavailable target is stored."""
        message = Bool()
        message.data = False

        self.node.target_available_callback(message)

        self.assertFalse(self.node.target_available)

    def test_obstacle_detection_callback(self):
        """Verify that obstacle detections are stored."""
        message = Detection2DArray()

        self.node.obstacle_detection_callback(message)

        self.assertIs(self.node.obstacle_detections, message)

    def test_try_plan_path_without_static_map(self):
        """Verify that no path is published without a static map."""
        self.node.static_map = None
        self.node.vehicle_state = Odometry()
        self.node.path_publisher = MagicMock()

        self.node.try_plan_path()

        self.node.path_publisher.publish.assert_not_called()

    def test_try_plan_path_without_vehicle_state(self):
        """Verify that no path is published without vehicle state."""
        self.node.static_map = OccupancyGrid()
        self.node.vehicle_state = None
        self.node.path_publisher = MagicMock()

        self.node.try_plan_path()

        self.node.path_publisher.publish.assert_not_called()

    def test_try_plan_path_publish(self):
        """Verify that a path is published when inputs are available."""
        self.node.static_map = OccupancyGrid()
        self.node.vehicle_state = Odometry()
        self.node.path_publisher = MagicMock()

        self.node.try_plan_path()

        self.node.path_publisher.publish.assert_called_once()

        published_path = self.node.path_publisher.publish.call_args.args[0]

        self.assertIsInstance(published_path, Path)
        self.assertEqual(
            published_path.header.frame_id,
            "map",
        )

    def test_ros2_node_spin_up(self):
        """Verify that the ROS 2 node can spin inside an executor."""
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)

        spin_thread = threading.Thread(
            target=executor.spin,
            daemon=True,
        )

        try:
            spin_thread.start()
            time.sleep(1.0)

            self.assertTrue(
                spin_thread.is_alive(),
                "The ROS 2 Path Planning node failed to spin.",
            )

            self.assertTrue(
                rclpy.ok(),
                "The ROS 2 context is not running.",
            )

            self.assertEqual(
                self.node.get_name(),
                "path_planning_node",
            )
        finally:
            executor.shutdown(timeout_sec=2.0)
            spin_thread.join(timeout=2.0)
            executor.remove_node(self.node)

        self.assertFalse(
            spin_thread.is_alive(),
            "The ROS 2 executor did not stop correctly.",
        )
