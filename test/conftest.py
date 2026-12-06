"""Pytest configuration for Path Planning ROS 2 tests."""

import numpy as np
import pytest
import rclpy
import yaml
from PIL import Image

# Test map: 5 m x 5 m at 5 cm per pixel, with a 2 m x 2 m block in the middle
# (x and y from 1.5 m to 3.5 m). Settings that fit this small map:
TEST_MAP_SETTINGS = {
    "half_width": 0.10,
    "margin": 0.05,
    "min_blob_px": 100,
}


@pytest.fixture(scope="session", autouse=True)
def ros2_context():
    """Initialize the ROS 2 context for the complete test session."""
    rclpy.init()

    yield

    rclpy.shutdown()


@pytest.fixture(scope="session")
def test_map_yaml(tmp_path_factory):
    """Write a small map_server map (.yaml + .png) and return the yaml path."""
    folder = tmp_path_factory.mktemp("map")
    image = np.full((100, 100), 255, dtype=np.uint8)  # white = free
    image[30:70, 30:70] = 0  # black = obstacle block
    Image.fromarray(image).save(folder / "test_map.png")

    meta = {
        "image": "test_map.png",
        "resolution": 0.05,
        "origin": [0.0, 0.0, 0.0],
        "negate": 0,
        "occupied_thresh": 0.6,
        "free_thresh": 0.3,
        "mode": "trinary",
    }
    yaml_path = folder / "test_map.yaml"
    yaml_path.write_text(yaml.safe_dump(meta))
    return str(yaml_path)
