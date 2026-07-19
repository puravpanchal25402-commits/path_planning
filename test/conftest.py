"""Pytest configuration for Path Planning ROS 2 tests."""

import pytest
import rclpy


@pytest.fixture(scope='session', autouse=True)
def ros2_context():
    """Initialize the ROS 2 context for the complete test session."""
    rclpy.init()

    yield

    rclpy.shutdown()
