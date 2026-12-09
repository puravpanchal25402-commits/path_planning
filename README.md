> **About this repository**
> Path planning module of the SwachhBot autonomous robot project (M.Eng. Autonomous Driving, Hochschule Coburg), user story M5-US4.
> **My part:** A* search with obstacle inflation and road-centre cost, map preparation tools, the ROS 2 path planning node, and the unit and node tests.
> Developed during the winter semester 2026/27; original repository (university GitLab): https://gitlab.hs-coburg.de/swachhbot/swachhbot_path_planning

# SwachhBot Path Planning ROS 2 Package

ROS 2 Humble Path Planning Component for the SwachhBot Autonomous Cleaning Robot.

## Overview
The **Path Planning component** is a ROS 2 Humble Python package developed for the **SwachhBot autonomous cleaning robot**.

The responsibility of this component is to plan a collision-free **A\* path** on the static map from the robot's current position (localization) to a goal (RViz "2D Goal Pose" or the decision module).

The path starts straight ahead along the car's heading (`start_straight`), so the car can drive off without turning on the spot. The node publishes the path as points only. The **trajectory planning node** turns it into a smooth trajectory with a speed profile for the controller.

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
- Straight start: the path begins `start_straight` metres along the car's heading; skipped when a wall is in the way or the goal lies behind the car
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
- Use the map generated with SLAM in the next modules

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
├── docs/images/               # RViz images used in this README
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
| `/localization/vehicle_state` | `nav_msgs/Odometry` | Current vehicle position and heading = start of the path |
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
| `start_straight` | `0.5` | Length of the straight start along the car's heading (m), 0 = off; car 5 launch file: 1.0 |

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
4. Start with a straight piece of `start_straight` metres along the car's heading, then run A\* from its end (falls back to plain A\* if the piece is blocked or the goal lies behind the car; a warning is logged if the path does not start in the car's direction).
5. Convert the cells to metres; the first point is the exact vehicle position.
6. Publish the path on `/planned_path`; each pose faces the next point.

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

With the straight start the line ends with `, straight start`.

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
pytest:       47 passed
coverage:     at least 80 % (enforced in the GitLab pipeline with --cov-fail-under=80)
```

The test files and what they check are listed in [Test Overview](#test-overview). The node tests use a small 5 m x 5 m map generated in `conftest.py`, so they run in seconds.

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

<!-- swachhbot-experiments-section -->
# Driving Stack: Three Repositories

Path planning is the first of three ROS 2 packages that drive the SwachhBot model car (car 5, scale 1:5) from a goal click in RViz to the motor. Each package has its own repository, CI pipeline and tests; this README also documents the experiments that tuned all three together.

| Step | Package | Repository | Input → output |
| --- | --- | --- | --- |
| 1 | Path planning (A\*) | [swachhbot_path_planning](https://gitlab.hs-coburg.de/swachhbot/swachhbot_path_planning) | `/goal_pose` + `/localization/vehicle_state` → `/planned_path` |
| 2 | Trajectory planner | [trajectory_planner](https://gitlab.hs-coburg.de/swachhbot/trajectory_planner) | `/planned_path` (+ `/scan`) → `/trajectory`, `/trajectory_path` |
| 3 | Controller (Pure Pursuit + PI) | [longitudinal_transverse_controller](https://gitlab.hs-coburg.de/swachhbot/longitudinal_transverse_controller) | `/trajectory` + `/ackermann_drive_feedback` → `/ackermann_drive` |

`ros2arduino` turns `/ackermann_drive` into motor and steering commands; localisation (OptiTrack rigid body "5", EKF, 20 Hz) publishes `/localization/vehicle_state`.

## Running the Full Stack on Car 5

All terminals use ROS 2 Humble and `export ROS_DOMAIN_ID=5`.

| Where | Command | Purpose |
| --- | --- | --- |
| Lab PC | `ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$HOME/maps/map_no_lines.yaml` | Map for RViz |
| Lab PC | `ros2 run nav2_util lifecycle_bringup map_server` | Activates the map server (runs once) |
| Lab PC | `rviz2` | Fixed Frame `map`, TopDownOrtho; displays `/map`, `/planned_path`, `/trajectory_path`, `/localization/vehicle_state`, `/trajectory_planner/obstacles` |
| Car 5 | `ros2 launch ydlidar_ros2_driver ydlidar_launch.py` | LiDAR (`/scan`), needed for the obstacle stop |
| Car 5 | `cd ~/swachhbot_ws && ros2 launch ./swachhbot.launch.py` | Localisation, path planning, trajectory planner, controller |
| Car 5 | `ros2 run ros2arduino ros2arduino_node` | Motor and steering; the car only moves while this runs |

A goal is set with **2D Goal Pose** in RViz. Before each run the car is placed on the road facing the direction the route starts.

# Experiments and Parameter Tuning

The final settings come from one simulation and about 20 test drives on car 5. Each run changed one parameter; the result was judged from the RViz top view and the controller log.

## Test Setup

| Item | Value |
| --- | --- |
| Vehicle | Car 5, 0.80 × 0.40 m, wheelbase 0.50 m, steering ±30° |
| Minimum turning radius | 0.50 m / tan 30° = 0.87 m (0.89 m used with margin) |
| Localisation | OptiTrack rigid body "5" + EKF, 20 Hz |
| Map | `mc26.yaml` for planning, `map_no_lines.yaml` in RViz, 0.01 m per cell |
| Measured values | `lateral error` and `steer` from the controller log (2 Hz), `tightest curve R` from the trajectory planner log |

Colours in all RViz images: **green** = A\* path (`/planned_path`), **red arrows** = driven path (`/localization/vehicle_state`). The smoothed trajectory (`/trajectory_path`, blue) was added to RViz after these runs; the last image below shows all three lines.

Controller log line used for every run:

```text
v_ref 0.60 v 0.62 cmd 0.50 m/s -> sent 0.60 | steer 21.4 deg | lateral error 12.3 cm
```

`v_ref` = speed the trajectory asks for, `v` = measured speed, `cmd` = PI output, `sent` = command to the motor, `steer` = steering angle, `lateral error` = distance between car and trajectory.

## Phase 1: Simulation

Before the car, path planning and a Pure Pursuit controller were run together in a simple Python simulation (kinematic car model, not part of this repository) on the model city map (start (1.5, −0.6), goal (7.0, 6.9)).

![Simulation: A* path and simulated car](docs/images/simulation_result.png)

Result: goal reached in 20.9 s, no collision with the map, mean lateral error 2.6 cm.

## Phase 2: Car Calibration (Controller)

The first drives showed that the simulation assumptions did not match the car. Each problem was isolated with a single test and fixed by a parameter in the [controller](https://gitlab.hs-coburg.de/swachhbot/longitudinal_transverse_controller).

| Problem seen | Test | Finding | Parameter change |
| --- | --- | --- | --- |
| Car does not start | Fixed speed commands 0.3 / 0.6 / 1.0 m/s | Motor deadband: 0.6 m/s borderline, 1.0 m/s reliable | `min_cmd` 0.9 → later 0.6 → 0.4 |
| Speed controller over-reacts | Read the `ros2arduino` source, checked `/ackermann_drive_feedback` | `ros2arduino` reports m/s, not RPS (speed was read 0.44× too low) | `feedback_is_rps: False` |
| Zigzag on straights (car 6) | Longer lookahead | Short lookahead over-steers | `ld_min 0.8`, `ld_gain 0.8` |
| Noisy speed feedback | Logged feedback | Single values jump | `feedback_window: 5` (moving average) |

## Phase 3: Path and Trajectory Tuning on Car 5

| Run | Changed | Result | Image |
| --- | --- | --- | --- |
| 1 | `ld 0.6/0.6`, `smoothing_window 51` | Follows the path, cuts corners by about 10–20 cm | — |
| 2 | `ld 0.45/0.5` | Overshoot, car left the road | — |
| 3 | Car placed facing the route | Much better than all earlier runs | — |
| 4 | Car facing up, route starts to the right | Wide arc across the island, lateral error up to 338 cm | [image](docs/images/run_wrong_start_heading.png) |
| 5 | **Straight start** (path planning), curve limit off | Clean start (steer −2°, error 0 cm); S-curve −36 to +41 cm; tightest curve 0.20 m | [image](docs/images/run_straight_start.png) |
| 6 | **Curve limit on** (trajectory planner) | Tightest curve 0.89 m, no warning; S-curve −32 to +44 cm; goal reached | [image](docs/images/run_curve_limit_on.png) |
| 7 | Repeat of run 6 | −31 to +44 cm, goal reached: result is reproducible | [image](docs/images/run_repeat.png) |
| 8 | Route up the left road | Straight part on the path, overshoot in the top bend | [image](docs/images/run_left_road.png) |
| 9 | S-curve again | Overshoot in both bends | [image](docs/images/run_s_curve.png), [zoom](docs/images/run_s_curve_zoom.png) |
| 10 | `ld 0.6/0.6`, `min_cmd 0.4` | Car starts at 0.4 m/s; full steering at the start, then stopped after about 1.5 m (cause not confirmed) | [image](docs/images/run_lookahead_0_6.png) |

![Car not facing the route](docs/images/run_wrong_start_heading.png)

*Run 4. The car faced up while the route started to the right. Pure Pursuit steers only 10–18° when its target lies behind the car, so the car drove a wide arc across the island.*

![Straight start](docs/images/run_straight_start.png)

*Run 5. With the straight start the path begins along the car's heading; the start is clean. The S-curve still swings by about ±40 cm.*

![Curve limit on](docs/images/run_curve_limit_on.png)

*Run 6. The curve limit removes curves tighter than 0.89 m from the trajectory; the swing in the S-curve stays about the same.*

![S-curve, zoomed](docs/images/run_s_curve_zoom.png)

*S-curve zoom. The car swings outward in the first bend and cuts the second.*

![Raw path, smoothed trajectory and driven path](docs/images/rviz_trajectory_path.png)

*Final RViz view: thin green = raw A\* path, blue = smoothed trajectory (`/trajectory_path`), red = driven path. The car follows the blue trajectory; the largest deviation remains in the S-curve.*

## Findings

1. **The start heading mattered most.** A\* knows the car's position but not its heading, so the path could start at 90° to the car. A car with a 0.87 m turning radius cannot follow that and drives a wide arc. The **straight start** (path planning, `start_straight` 1.0 m) makes the path begin along the car's heading.
2. **Curves tighter than the turning radius cannot be driven.** Smoothing alone left curves of 0.16–0.30 m. The **curve limit** (trajectory planner, `limit_curves`) widens them to at least 0.89 m.
3. **The S-curve still overshoots by about ±40 cm.** Its two bends are about 1 m apart, shorter than the lookahead (0.96–1.28 m), the steering is at its limit (29° of 30°), and `min_cmd` forced 0.6 m/s in curves. `min_cmd 0.4` now lets the car slow down in curves.
4. **A target behind the car makes Pure Pursuit steer too little** (only 10–18° while the error grew to 338 cm). The car must be placed facing the route; the planner warns `Path does not start in the car's direction` when it is not.
5. **A blocked car keeps a high command** (`v 0.00`, `sent 0.95` for > 15 s). `ros2arduino` is stopped before the car is touched.

## Final Parameters

| Package | Parameter | Value | Reason |
| --- | --- | --- | --- |
| Path planning | `start_straight` | 1.0 m | Longer than the lookahead, so the car starts straight |
| Path planning | `half_width` + `margin` | 0.20 + 0.05 m | Car half width plus a safety margin to walls |
| Trajectory planner | `max_velocity` | 0.6 m/s | Speed at which the car still tracks the curves |
| Trajectory planner | `smoothing_window` | 25 | 51 cut corners towards the inner edge; 21 left sharper curves |
| Trajectory planner | `limit_curves` / `min_turn_radius` | True / 0.89 m | Only drivable curves |
| Controller | `ld_min` / `ld_gain` / `ld_max` | 0.6 / 0.6 / 1.5 | 0.45/0.5 overshoots; 0.8/0.8 cuts the S-curve |
| Controller | `min_cmd` | 0.4 m/s | Car starts reliably and can slow down in curves |
| Controller | `steering_in_degrees` / `steering_sign` | True / 1.0 | Car 5's `ros2arduino` |

## Phase 4: LiDAR Obstacle Stop (Trajectory Planner)

The trajectory planner stops the car 0.4 m in front of objects on its route, detected with the car's own LiDAR (YDLIDAR G2, `/scan`, 10 Hz, 500 points). Before the code was written the LiDAR was measured on car 5:

| Measurement | Method | Result |
| --- | --- | --- |
| Direction of the car's front in the scan | `ros2 run trajectory_planner scan_check`: reference scan, then a person 0.5 m in front | **+123°** (LiDAR mounted turned) → `scan_forward_angle` |
| Points blocked by the car itself | Count of ranges < 0.25 m | 36 of 500 → `scan_min_range` 0.25 m |
| Message QoS | Subscriber with default QoS received nothing | Best Effort → `qos_profile_sensor_data` |

Details and parameters: [trajectory planner README](https://gitlab.hs-coburg.de/swachhbot/trajectory_planner).

# Test Overview

All tests run in the GitLab CI pipeline (Pytest + coverage, Black, Flake8, Pydocstyle). Locally: `poetry run pytest test/ -v`.

| Test file | Tests | What is checked |
| --- | --- | --- |
| `test/test_astar_core.py` | 11 | A\* on grids: straight line, detour around a wall, no route, start/goal blocked, points outside the map, no corner cutting, centre cost, obstacle inflation, map clipping |
| `test/test_map_tools.py` | 16 | Map loading, cell ↔ metre conversion, removal of thin lines and small blobs, largest free region, inflation, path around a block, goal moved out of an obstacle, no route, **straight start** (follows heading, skipped at a wall, skipped for a goal behind the car), heading change, real `mc26` map |
| `test/test_path_planning_node.py` | 17 | Node state, goal → path, path avoids the obstacle, pose orientation, nothing without pose/goal/map/route, goal off the road, callbacks, **straight start** in the node and switched off, yaw from quaternion, default map, ROS 2 spin-up with a real executor |
| `test/test_node_basics.py` | 2 | Node creation, publisher/subscriber round trip |
| `test/test_component.py` | 1 | Template input validation |

---

# References, AI usage and license

**Responsible**

- Path planning (M5-US4): **Puravkumar Panchal** (A* algorithm, map tools, ROS 2 node, tests, experiments on car 5); Dhruvinkumar Khasakiya (package setup and CI)

**References**

- L. Liu, X. Wang, X. Yang, H. Liu, J. Li and P. Wang, "Path planning techniques for mobile robots: Review and prospect", *Expert Systems With Applications*, vol. 227, 120254, 2023. https://doi.org/10.1016/j.eswa.2023.120254
- V. Shahapur, B. Dixon and U. Bharti, "Robotic Path Planning Implementation using Search Algorithms", arXiv:2405.16445, 2024. https://arxiv.org/abs/2405.16445

**AI usage**

AI tools were used for help with writing and reviewing code and tests, explaining results and improving the wording of this documentation.

**License**

This project is developed as part of the **SwachhBot academic project**. Refer to the associated course or project documentation for licensing information.
