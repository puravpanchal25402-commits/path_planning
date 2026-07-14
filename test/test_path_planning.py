import unittest

import rclpy

from path_planning.path_planning_node import PathPlanningNode


class TestPathPlanningNode(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_node_creation(self):

        node = PathPlanningNode()

        self.assertIsNotNone(node)

        node.destroy_node()


if __name__ == '__main__':
    unittest.main()
