import unittest

from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray

from path_planning.path_planning_node import PathPlanningNode


class TestPathPlanningNode(unittest.TestCase):

    def setUp(self):
        self.node = PathPlanningNode()

    def tearDown(self):
        self.node.destroy_node()

    def test_node_creation(self):
        self.assertEqual(
            self.node.get_name(),
            "path_planning_node",
        )

    def test_initial_state(self):
        self.assertIsNone(self.node.static_map)
        self.assertIsNone(self.node.vehicle_state)
        self.assertFalse(self.node.target_available)
        self.assertIsNone(self.node.obstacle_detections)

    def test_static_map_callback(self):
        message = OccupancyGrid()

        self.node.static_map_callback(message)

        self.assertIs(self.node.static_map, message)

    def test_vehicle_state_callback(self):
        message = Odometry()

        self.node.vehicle_state_callback(message)

        self.assertIs(self.node.vehicle_state, message)

    def test_target_available_callback_true(self):
        message = Bool()
        message.data = True

        self.node.target_available_callback(message)

        self.assertTrue(self.node.target_available)

    def test_target_available_callback_false(self):
        message = Bool()
        message.data = False

        self.node.target_available_callback(message)

        self.assertFalse(self.node.target_available)

    def test_obstacle_detection_callback(self):
        message = Detection2DArray()

        self.node.obstacle_detection_callback(message)

        self.assertIs(self.node.obstacle_detections, message)
