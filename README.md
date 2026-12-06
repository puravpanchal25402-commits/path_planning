> **About this repository**
> Path planning module of the SwachhBot autonomous robot project (M.Eng. Autonomous Driving, Hochschule Coburg), user story M5-US4.
> **My part:** A* search with obstacle inflation and road-centre cost, map preparation tools, the ROS 2 path planning node, and the unit and node tests.
> Developed during the winter semester 2026/27; original repository (university GitLab): https://gitlab.hs-coburg.de/swachhbot/swachhbot_path_planning

# SwachhBot Path Planning ROS 2 Package

ROS 2 Humble Path Planning Component for the SwachhBot Autonomous Cleaning Robot.

## Overview
The **Path Planning component** is a ROS 2 Humble Python package developed for the **SwachhBot autonomous cleaning robot**.

The responsibility of this component is to plan a collision-free **A\* path** on the static map from the robot's current position (localization) to a goal (RViz "2D Goal Pose" or the decision module).

The node publishes the path as points only. The **trajectory planning node** turns it into a smooth trajectory with a speed profile for the controller.

The project demonstrates:

- ROS 2 publisher and subscriber communication
- Python-based ROS 2 node development
- Grid A\* path planning on a map_server map
- Map cleanup, obstacle inflation and road-centre cost
- Automated testing using Pytest
- ROS 2 node spin-up testing
- Code coverage validation
- Code-quality validation using Pre-Commit
- Continuous Integration using GitLab CI

---

# Component Overview

The Path Planning node sits between the localization / decision modules and the trajectory planning component.

## System Workflow

```text
   Goal (RViz / decision)       Localization (EKF)
            |                          |
       /goal_pose          /localization/vehicle_state
            |                          |
            v                          v
       +-------------------------------------+
       |         Path Planning Node          |
       |                                     |
       |  map (maps/mc26.yaml, loaded once)  |
       |  - clean up + inflate walls         |
       |  - A* from vehicle to goal          |
       |  - publish points (no speed)        |
       +-------------------------------------+
                        |
                  /planned_path
                        v
            Trajectory Planning Node
       (smoothing + speed profile -> /trajectory)
                        v
                   Controller
```

---

# Features

## Implemented

- Map loading from a map_server `.yaml` + image (default: `maps/mc26.yaml`)
- Map cleanup: thin painted lines and small noise spots are removed
- Wall inflation by car half-width + safety margin
- Road-centre cost so the path keeps away from walls
- 8-connected A\* without corner cutting
- Start / goal moved to the nearest drivable point if needed (with warning)
- Planning triggered by `/goal_pose`, start from `/localization/vehicle_state`
- `/planned_path` (`nav_msgs/Path`) with each pose facing the next point
- All planning settings as ROS 2 parameters
- Unit tests for A\* and map tools, node tests, ROS 2 spin-up test
- Pre-Commit (Black, Flake8, Pydocstyle) and GitLab CI

## Future Improvements

- Replanning when `/obstacle_detection` reports a blocking obstacle
- Conveyor legs and labels (`conveyor.py`)
- Publish planning status and failure information
- Map from the `/map` topic as an alternative to the file
- Test with real localization data in the lab

---

# Dependencies

## ROS 2 Packages

| Package | Purpose |
|---|---|
| `rclpy` | ROS 2 Python client library |
| `nav_msgs` | Map, vehicle-state, and path-related message definitions |
| `std_msgs` | Standard ROS 2 message definitions |
| `vision_msgs` | Obstacle-detection message definitions |
| `geometry_msgs` | Pose and geometry information used by navigation messages |
| `ament_index_python` | Finds the installed default map |

## Python Packages

| Package | Purpose |
|---|---|
| `numpy` | Grid operations for A\* and map preparation |
| `pyyaml` | Reading the map `.yaml` |
| `pillow` | Reading the map image |

## Development Tools

- ROS 2 Humble
- Python 3.10
- Poetry
- Pytest
- Pytest-Cov
- Coverage
- Colcon
- Pre-Commit
- Black
- Flake8
- Pydocstyle
- GitLab CI/CD

---

# Repository Structure

```text
swachhbot_path_planning/
├── path_planning/
│   ├── __init__.py
│   ├── astar_core.py           # A* search, obstacle inflation, centre cost (no ROS)
│   ├── map_tools.py            # map loading, map cleanup, planning in metres (no ROS)
│   ├── path_planning_node.py   # ROS 2 node
│   └── utils.py
│
├── maps/
│   ├── mc26.yaml               # default map (map_server format)
│   └── mc26_v1.1.2__main.png
│
├── test/
│   ├── conftest.py             # ROS 2 context + small generated test map
│   ├── test_astar_core.py
│   ├── test_map_tools.py
│   ├── test_path_planning_node.py
│   ├── test_component.py
│   └── test_node_basics.py
│
├── resource/path_planning
├── package.xml
├── setup.py
├── setup.cfg
├── pyproject.toml
├── poetry.lock
├── .pre-commit-config.yaml
├── .gitlab-ci.yml
└── README.md
```

---

# ROS 2 Interfaces

```text
/goal_pose ──────────────────┐
/localization/vehicle_state ─┼─► path_planning_node ──► /planned_path ──► trajectory planning
/obstacle_detection ─────────┘
```

## Subscribed Topics

| Topic | Type | Purpose |
|---|---|---|
| `/goal_pose` | `geometry_msgs/PoseStamped` | Goal (RViz "2D Goal Pose" or decision module). Triggers planning |
| `/localization/vehicle_state` | `nav_msgs/Odometry` | Current vehicle position = start of the path |
| `/obstacle_detection` | `vision_msgs/Detection2DArray` | Stored for later replanning (not used yet) |

## Published Topics

| Topic | Type | Purpose |
|---|---|---|
| `/planned_path` | `nav_msgs/Path` | A* path in frame `map`, points only (no speed). Smoothing and the speed profile are done by the trajectory planning node |

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `map_yaml` | `<share>/path_planning/maps/mc26.yaml` | Map file (map_server `.yaml` + image) |
| `frame_id` | `map` | Frame of the published path |
| `half_width` | `0.20` | Half of the car width (m) |
| `margin` | `0.05` | Extra safety margin to walls (m) |
| `centre_dist` | `0.30` | Distance from walls where the centre cost fades out (m) |
| `centre_weight` | `3.0` | How strongly the path prefers the road centre |
| `line_width_px` | `6` | Painted lines thinner than this are ignored (px) |
| `min_blob_px` | `2000` | Black spots smaller than this are removed as noise (px) |
| `wall_borders` | `[left, top, right]` | Map edges that count as walls |
| `no_margin_areas` | `[320, 0, 880, 125]` | Rectangles `x0, y0, x1, y1` (px) whose walls get no margin |

The localization must use the **same map** (same origin and resolution) as `map_yaml`.

---

# Path Planning Logic

At start-up the node loads and prepares the map once (a few seconds):

1. Load the map image; occupied and unknown pixels are blocked.
2. Remove thin painted lines and small noise spots.
3. Add the chosen map edges as walls.
4. Inflate the walls by car half-width + margin.
5. Build a centre cost so the path keeps to the middle of the road.
6. Keep only the largest connected drivable area.

For every goal on `/goal_pose`:

1. Check that the map, the vehicle state and a goal are available.
2. Move start or goal to the nearest drivable point if needed (warning if more than 30 cm).
3. Run A* (8-connected, no corner cutting, centre cost).
4. Convert the cells to metres; the first point is the exact vehicle position.
5. Publish the path on `/planned_path`; each pose faces the next point.

If the map, the vehicle state or the goal is missing, or no route exists, nothing is published and a warning or error is logged.

---


# Installation

## Prerequisites

The following software is required:

- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10
- Colcon
- Poetry

Verify Python:

```bash
python3 --version
```

Source ROS 2:

```bash
source /opt/ros/humble/setup.bash
```

---

## Clone the Repository

```bash
cd ~/ros2_ws/src
git clone https://github.com/puravpanchal25402-commits/path_planning.git
cd path_planning
```

When the repository already exists locally:

```bash
cd ~/ros2_ws/src/path_planning
```

---

## Install Poetry Dependencies

Configure Poetry to create the virtual environment inside the project:

```bash
poetry config virtualenvs.in-project true
```

Allow access to ROS 2 packages installed on the system:

```bash
poetry config virtualenvs.options.system-site-packages true
```

Install the dependencies:

```bash
poetry install
```

---

# Build the Package

From the ROS 2 workspace root:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select path_planning
```

Source the workspace:

```bash
source install/setup.bash
```

---

# Running the Node

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run path_planning path_planning_node
```

With another map or settings:

```bash
ros2 run path_planning path_planning_node --ros-args \
    -p map_yaml:=/path/to/map.yaml -p margin:=0.08
```

Expected log:

```text
[path_planning_node]: Preparing map .../maps/mc26.yaml (a few seconds) ...
[path_planning_node]: Map ready: 880 x 990 cells, resolution 0.01 m
[path_planning_node]: Path Planning Node Started
```

---

# Manual ROS 2 Test Procedure

Open a second terminal (source ROS 2 and the workspace in every terminal).

## Check the Node and its Interfaces

```bash
ros2 node list                         # -> /path_planning_node
ros2 node info /path_planning_node     # subscribers, publisher, topic types
```

## Watch the Planned Path

```bash
ros2 topic echo /planned_path --field header
```

## Send a Vehicle Position and a Goal

Without localization running, publish a fake vehicle position, then a goal:

```bash
ros2 topic pub --once /localization/vehicle_state nav_msgs/msg/Odometry \
    "{header: {frame_id: map}, pose: {pose: {position: {x: 1.5, y: -0.6}}}}"

ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: map}, pose: {position: {x: 7.0, y: 6.9}}}"
```

Expected log:

```text
[path_planning_node]: Goal received: x=7.00, y=6.90
[path_planning_node]: Planned path published: 12.21 m, 1058 points, planned in 1.60 s
```

## Visualise in RViz

1. Start `rviz2`, set the fixed frame to `map`.
2. Add -> By topic -> `/planned_path` -> Path.
3. Use the "2D Goal Pose" tool to click a goal; a new path appears from the vehicle.

---


# Automated Testing

The package contains unit, component, and ROS 2 node tests.

## Run Pytest

From the package directory:

```bash
cd ~/ros2_ws/src/path_planning
source /opt/ros/humble/setup.bash
poetry run pytest -v
```

## Run Tests with Coverage

```bash
poetry run pytest \
    --cov=path_planning \
    --cov-report=term-missing \
    --cov-report=xml \
    --cov-fail-under=80
```

## Run ROS 2 Tests

From the workspace root:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select path_planning
source install/setup.bash
colcon test --packages-select path_planning
```

Display the complete test result:

```bash
colcon test-result --verbose
```

---

# Current Test Results

```text
pytest:       39 passed
colcon test:  39 tests, 0 errors, 0 failures, 0 skipped
coverage:     96 % (minimum 80 %)
```

| Test file | What it checks |
|---|---|
| `test_astar_core.py` | A* on small grids: straight line, detour, no route, no corner cutting, centre cost, inflation |
| `test_map_tools.py` | Map loading, line and noise removal, inflation, planning around an obstacle, the real mc26 map |
| `test_path_planning_node.py` | Node: goal -> path published, obstacle avoided, missing map / pose / goal -> nothing published, spin-up over real ROS 2 topics |
| `test_component.py`, `test_node_basics.py` | Template tests |

The node tests use a small 5 m x 5 m map generated in `conftest.py`, so they run in seconds.

---


# ROS 2 Node Spin-Up Test

The project includes an automated ROS 2 node spin-up test.

The test:

1. Initializes ROS 2 using `rclpy`.
2. Creates the Path Planning node.
3. Adds the node to a `SingleThreadedExecutor`.
4. Spins the node during the test.
5. Confirms that the node starts successfully.
6. Removes and destroys the node after testing.
7. Shuts down the ROS 2 context correctly.

This verifies that the component is not only importable but can also run as an actual ROS 2 node in the automated test environment.

The test is included as:

```text
test_ros2_node_spin_up
```

---

# Pre-Commit Checks

Run all configured checks:

```bash
cd ~/ros2_ws/src/path_planning
poetry run pre-commit run --all-files
```

The project includes the following checks:

- Trailing-whitespace validation
- End-of-file fixing
- YAML validation
- Large-file validation
- Black formatting
- Flake8 linting
- Pydocstyle validation

Expected result:

```text
trim trailing whitespace................................Passed
fix end of files........................................Passed
check yaml..............................................Passed
check for added large files.............................Passed
black...................................................Passed
flake8..................................................Passed
pydocstyle..............................................Passed
```

---

# GitLab CI Pipeline

The project uses GitLab CI/CD for automatic validation.

## Pipeline Workflow

```text
Install Dependencies
        |
        v
Pre-Commit Checks
        |
        v
Python Component Tests
        |
        v
Coverage Validation
        |
        v
ROS 2 Package Build
        |
        v
ROS 2 Component Tests
        |
        v
Upload Coverage Report
        |
        v
Pipeline Passed
```

The GitLab pipeline performs:

- ROS 2 Humble environment setup
- Installation of Python and Colcon dependencies
- Installation of Poetry
- Poetry dependency installation
- Pre-Commit checks
- Black validation
- Flake8 validation
- Pydocstyle validation
- Python component tests
- ROS 2 node spin-up test
- Code-coverage validation
- ROS 2 package build
- ROS 2 component tests
- Coverage XML generation
- Coverage-artifact upload

## Pipeline Job

```text
component-test
└── run-path-planning-test
```

The successful pipeline verifies that:

```text
Pre-Commit checks: Passed
Python tests: Passed
ROS 2 build: Passed
ROS 2 tests: Passed
Coverage requirement: Passed
Pipeline status: Passed
```

---

# Component Role in SwachhBot

```text
Perception and Map Information
              |
              v
      Obstacle Detection
              |
              v
        Decision Module
              |
              v
       Path Planning
              |
              v
     Trajectory Planning
              |
              v
       Robot Controller
              |
              v
        Robot Movement
```

The Path Planning component provides the spatial navigation path required by the downstream trajectory-planning and robot-control components.

It connects high-level navigation decisions with lower-level motion generation by determining where the robot should travel through the environment.

---

# Technologies

- ROS 2 Humble
- Ubuntu 22.04
- Python 3.10
- `rclpy`
- `nav_msgs`
- `std_msgs`
- `vision_msgs`
- `geometry_msgs`
- Poetry
- Pytest
- Pytest-Cov
- Coverage
- Colcon
- Pre-Commit
- Black
- Flake8
- Pydocstyle
- GitLab CI/CD

---

# Development

Before committing changes, run:

```bash
poetry run pre-commit run --all-files
```

Run component tests:

```bash
poetry run pytest -v
```

Run coverage validation:

```bash
poetry run pytest \
    --cov=path_planning \
    --cov-report=term-missing \
    --cov-fail-under=80
```

Build and test the ROS 2 package:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select path_planning
source install/setup.bash
colcon test --packages-select path_planning
colcon test-result --verbose
```

---

# Repository

```text
https://github.com/puravpanchal25402-commits/path_planning.git
```

---

# References, AI usage and license

**Responsible**

- Path planning (M5-US4): Puravkumar Panchal, Dhruvinkumar Khasakiya

**References**

- L. Liu, X. Wang, X. Yang, H. Liu, J. Li and P. Wang, "Path planning techniques for mobile robots: Review and prospect", *Expert Systems With Applications*, vol. 227, 120254, 2023. https://doi.org/10.1016/j.eswa.2023.120254
- V. Shahapur, B. Dixon and U. Bharti, "Robotic Path Planning Implementation using Search Algorithms", arXiv:2405.16445, 2024. https://arxiv.org/abs/2405.16445

**AI usage**

AI tools were used for help with writing and reviewing code and tests, explaining results and improving the wording of this documentation.

**License**

This project is developed as part of the **SwachhBot academic project**. Refer to the associated course or project documentation for licensing information.
