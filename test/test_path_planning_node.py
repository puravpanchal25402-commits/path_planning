import unittest
from unittest.mock import MagicMock

from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray

from path_planning.path_planning_node import PathPlanningNode


class TestPathPlanningNode(unittest.TestCase):
    """Test the Path Planning ROS 2 node."""

    def setUp(self):
        """Create the node before every test."""
        self.node = PathPlanningNode()

    def tearDown(self):
        """Destroy the node after every test."""
        self.node.destroy_node()

    def test_node_creation(self):
        """Verify that the node is created with the correct name."""
        self.assertEqual(
            self.node.get_name(),
            "path_planning_node",
        )

    def test_initial_state(self):
        """Verify the initial internal state of the node."""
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
        """Verify that a true target message is stored."""
        message = Bool()
        message.data = True

        self.node.target_available_callback(message)

        self.assertTrue(self.node.target_available)

    def test_target_available_callback_false(self):
        """Verify that a false target message is stored."""
        message = Bool()
        message.data = False

        self.node.target_available_callback(message)

        self.assertFalse(self.node.target_available)

    def test_obstacle_detection_callback(self):
        """Verify that obstacle detections are stored."""
        message = Detection2DArray()

        self.node.obstacle_detection_callback(message)

        self.assertIs(self.node.obstacle_detections, message)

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
        self.assertEqual(published_path.header.frame_id, "map")
