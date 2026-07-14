import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class GoalSubscriber(Node):

    def __init__(self):

        super().__init__('goal_subscriber')

        self.subscription = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )

        self.get_logger().info(
            "Goal Subscriber Started"
        )

    def goal_callback(self, msg):

        self.get_logger().info(
            "New goal position received"
        )


def main(args=None):

    rclpy.init(args=args)

    node = GoalSubscriber()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
