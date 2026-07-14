import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path


class PathPublisher(Node):

    def __init__(self):

        super().__init__('path_publisher')

        self.publisher = self.create_publisher(
            Path,
            '/planned_path',
            10
        )

        self.get_logger().info(
            "Path Publisher Started"
        )


def main(args=None):

    rclpy.init(args=args)

    node = PathPublisher()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
