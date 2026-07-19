# Path Planning

Part of the autonomous train cleaning robot system.

This repository contains the Path Planning component responsible for generating a safe path for the cleaning robot.

The component receives map information, vehicle position, target availability, and obstacle detections. Based on these inputs, it generates a planned path and publishes it for the robot controller.

The project demonstrates a ROS 2 Python component managed with Poetry and validated using a GitLab CI pipeline.

## Component Responsibilities

The Path Planning component:

- receives the static environment map
- receives the current robot position
- checks whether a cleaning target is available
- receives detected obstacle information
- generates a safe path toward the target
- publishes the calculated path

## ROS 2 Interfaces

### Subscribed Topics

| Topic | Message Type | Description |
|---|---|---|
| `/static_map` | `nav_msgs/msg/OccupancyGrid` | Static environment map |
| `/localization/vehicle_state` | `nav_msgs/msg/Odometry` | Current robot position and orientation |
| `/target_available` | `std_msgs/msg/Bool` | Indicates whether a cleaning target is available |
| `/obstacle_detection` | `vision_msgs/msg/Detection2DArray` | Detected obstacles around the robot |

### Published Topics

| Topic | Message Type | Description |
|---|---|---|
| `/planned_path` | `nav_msgs/msg/Path` | Generated path for the robot |

## Project Structure

```text
path_planning/
├── path_planning/
│   ├── __init__.py
│   └── path_planning_node.py
├── resource/
│   └── path_planning
├── test/
│   ├── conftest.py
│   ├── test_flake8.py
│   ├── test_path_planning.py
│   └── test_pep257.py
├── .gitignore
├── .gitlab-ci.yml
├── .pre-commit-config.yaml
├── package.xml
├── poetry.lock
├── pyproject.toml
├── setup.cfg
├── setup.py
└── README.md