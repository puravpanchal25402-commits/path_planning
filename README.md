cat > README.md <<'EOF'
# SwachhBot Path Planning ROS 2 Package

ROS 2 Humble Path Planning Component for the SwachhBot Autonomous Cleaning Robot.

## Overview

The **Path Planning component** is a ROS 2 Humble Python package developed for the **SwachhBot autonomous cleaning robot**.

The responsibility of this component is to generate a navigation path for the robot using the available map, current vehicle state, target availability, and obstacle-detection information.

The node receives information from other SwachhBot components through ROS 2 topics, stores the latest system state, checks whether the required planning inputs are available, and publishes a planned path for downstream trajectory-planning and control components.

The project demonstrates:

- ROS 2 publisher and subscriber communication
- Python-based ROS 2 node development
- Processing of map, vehicle-state, target, and obstacle information
- Path publication using ROS 2 messages
- Automated testing using Pytest
- ROS 2 node spin-up testing
- Code coverage validation
- Code-quality validation using Pre-Commit
- Continuous Integration using GitLab CI

---

# Component Overview

The Path Planning node acts as an intermediate navigation component between the robot's perception and decision modules and the downstream trajectory-planning component.

The node receives:

- Static-map information
- Current vehicle-state information
- Target-availability information
- Obstacle-detection information

When the required inputs are available, the node generates and publishes a planned path.

## System Workflow

```text
Static Map             Vehicle State
    |                       |
    |                       |
    +-----------+-----------+
                |
                v

       +-------------------------+
       |                         |
       |   Path Planning Node    |
       |                         |
       | - Receive map           |
       | - Receive robot state   |
       | - Check target status   |
       | - Process obstacles     |
       | - Plan navigation path  |
       | - Publish path          |
       |                         |
       +-------------------------+

                ^
                |
       +--------+--------+
       |                 |
Target Available   Obstacle Detection

                |
                v

          Planned Path

                |
                v

       Trajectory Planning
```

---

# Features

## Implemented

- ROS 2 subscriber for static-map information
- ROS 2 subscriber for vehicle-state information
- ROS 2 subscriber for target-availability information
- ROS 2 subscriber for obstacle-detection information
- ROS 2 publisher for the planned path
- Internal storage of the latest received input messages
- Input-availability checks before path publication
- Target-state processing
- Obstacle-detection callback processing
- Path-planning trigger logic
- ROS 2 node creation testing
- ROS 2 node spin-up testing
- Unit and component tests using Pytest
- Test-coverage measurement
- Pre-Commit validation
- Black code formatting
- Flake8 linting
- Pydocstyle validation
- GitLab CI pipeline integration
- ROS 2 package build and test execution in CI

## Future Improvements

- Replace the current basic path output with a complete planning algorithm
- Implement A*, Dijkstra, Hybrid A*, or another suitable planner
- Generate alternative paths when the ideal route is blocked
- Use obstacle position and dimensions during replanning
- Add collision checking using map occupancy data
- Add path smoothing
- Add configurable planning parameters
- Add destination and goal-pose handling
- Publish planning status and failure information
- Add RViz path visualization
- Integrate localization data from the complete SwachhBot system
- Test with real map and sensor data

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
path_planning/
├── path_planning/
│   ├── __init__.py
│   ├── path_planning_node.py
│   └── utils.py
│
├── test/
│   ├── conftest.py
│   ├── test_component.py
│   ├── test_node_basics.py
│   └── test_path_planning_node.py
│
├── resource/
│   └── path_planning
│
├── scripts/
│
├── package.xml
├── setup.py
├── setup.cfg
├── pyproject.toml
├── poetry.lock
├── .pre-commit-config.yaml
├── .gitlab-ci.yml
└── README.md
```

The project follows the standard ROS 2 Python package structure. The executable component source is located directly inside the `path_planning` Python package.

---

# ROS 2 Interfaces

The exact active interfaces can be checked after starting the node with:

```bash
ros2 node info /path_planning_node
```

## Subscribed Information

| Input | Purpose |
|---|---|
| Static map | Provides the environment map required for planning |
| Vehicle state | Provides the current robot position and motion state |
| Target availability | Indicates whether path planning should be activated |
| Obstacle detection | Provides detected obstacle information for safe navigation |

## Published Information

| Output | Purpose |
|---|---|
| Planned path | Provides the generated navigation path to the trajectory-planning component |

---

# Path Planning Logic

The component processes incoming ROS 2 messages through separate callback functions.

The general workflow is:

1. Start the Path Planning ROS 2 node.
2. Receive and store the static map.
3. Receive and store the current vehicle state.
4. Receive the target-availability state.
5. Receive obstacle-detection information.
6. Verify that the required map and vehicle-state inputs are available.
7. Check whether path planning is currently required.
8. Generate the planned path.
9. Publish the path for downstream processing.

The node avoids publishing a path when essential planning information is missing.

## Input Validation

Before publishing a path, the component checks whether:

- Static-map data has been received
- Vehicle-state data has been received
- The target is available
- The node is ready to perform path planning

If the required inputs are unavailable, the path-planning operation returns without publishing an invalid path.

---

# Callback Functions

## Static Map Callback

The static-map callback receives the latest environment map and stores it inside the node.

This information is required before path planning can be performed.

The callback is validated by:

```text
test_static_map_callback
```

## Vehicle State Callback

The vehicle-state callback receives and stores the current vehicle-state information.

This provides the robot's current state for path generation.

The callback is validated by:

```text
test_vehicle_state_callback
```

## Target Available Callback

The target-availability callback controls whether path planning should be active.

The component tests both possible conditions:

```text
test_target_available_callback_true
test_target_available_callback_false
```

## Obstacle Detection Callback

The obstacle-detection callback receives obstacle information and stores or processes the latest detection state.

The callback is validated by:

```text
test_obstacle_detection_callback
```

## Path-Planning Function

The path-planning function checks the internal node state and publishes a path only when the required inputs are available.

The following cases are tested:

```text
test_try_plan_path_publish
test_try_plan_path_without_static_map
test_try_plan_path_without_vehicle_state
```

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
git clone git@gitlab.hs-coburg.de:swachhbot/swachhbot_path_planning.git
cd swachhbot_path_planning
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

Source ROS 2 and the workspace:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

Run the component:

```bash
ros2 run path_planning path_planning_node
```

The node should remain active and wait for incoming ROS 2 messages.

---

# Manual ROS 2 Test Procedure

## Check the Running Node

Open another terminal and run:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 node list
```

Expected node:

```text
/path_planning_node
```

## Check Node Interfaces

```bash
ros2 node info /path_planning_node
```

This command displays:

- Subscribers
- Publishers
- Services
- Topic names
- Message types

## Check Available Topics

```bash
ros2 topic list -t
```

## Monitor the Planned Path

Use the path topic name shown by `ros2 node info`:

```bash
ros2 topic echo /planned_path
```

## Display Topic Information

```bash
ros2 topic info /planned_path
```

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

## Python Component Tests

```text
11 tests passed
```

The Python test suite includes:

- Initial node-state test
- Node-creation test
- ROS 2 node spin-up test
- Static-map callback test
- Vehicle-state callback test
- Obstacle-detection callback test
- Target-available true test
- Target-available false test
- Successful path-publication test
- Missing-static-map test
- Missing-vehicle-state test

## ROS 2 Test Result

```text
14 tests
0 errors
0 failures
0 skipped
```

## Code Coverage

```text
82.46%
```

The project requires a minimum code coverage of:

```text
80%
```

The current component therefore satisfies the configured coverage requirement.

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

# Implemented Test Cases

The Path Planning component includes tests for:

- Correct node creation
- Correct initial internal state
- Static-map message handling
- Vehicle-state message handling
- Obstacle-detection message handling
- Target-available true condition
- Target-available false condition
- Path publication when required inputs are available
- No path publication when the static map is unavailable
- No path publication when the vehicle state is unavailable
- ROS 2 node spin-up using an executor

The test names are:

```text
test_initial_state
test_node_creation
test_obstacle_detection_callback
test_ros2_node_spin_up
test_static_map_callback
test_target_available_callback_false
test_target_available_callback_true
test_try_plan_path_publish
test_try_plan_path_without_static_map
test_try_plan_path_without_vehicle_state
test_vehicle_state_callback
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
git@gitlab.hs-coburg.de:swachhbot/swachhbot_path_planning.git
```

---

# Author

**Sai Ganesh Sudigali**

M.Sc. Autonomous Driving  
Hochschule Coburg – University of Applied Sciences and Arts
