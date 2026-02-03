# cell_ops_cpp

ROS 2 C++ package for robot cell manipulation tasks using MoveIt: point-to-point (PTP) motion and pick-and-place of box-shaped objects with a configurable gripper.

---

## Table of Contents

- [Overview](#overview)
- [Features](#features)
- [Dependencies](#dependencies)
- [Build](#build)
- [Configuration](#configuration)
- [Running](#running)
- [Architecture](#architecture)
- [API Documentation](#api-documentation)
- [Troubleshooting](#troubleshooting)

---

## Overview

**cell_ops_cpp** runs a single robot task per launch. The task is chosen by the ROS parameter `task` (`ptp` or `pick_place`). All parameters for the arm, PTP goal, pick/place strategy, and gripper are loaded from one YAML config file.

- **PTP**: Moves the end-effector from the current state to a goal pose (from config). Start is currently “current state”; named start (e.g. home) can be extended later.
- **Pick-and-place**: Picks a box object from the planning scene (by ID), places it on a configured surface (by collision object ID), then returns to home. Uses OMPL for approach/retreat and Cartesian moves for approach/grasp/place/retreat vertically.

---

## Features

- **Point-to-point (PTP)**  
  Single goal pose (position + RPY) in a fixed frame (e.g. `world`). Plan and execute with MoveIt.

- **Pick-and-place**  
  - **Grasp strategies**: `top_down` (fixed yaw), `top_down_align_obj` (yaw from object).  
  - **Place strategies**: `on_surface_xy` (Z from surface + object height + clearance), `on_surface_xy_align` (yaw from surface), `keep_grasp_rpy` (keep grasp orientation).  
  - Box objects only (from MoveIt collision objects with BOX primitive).  
  - Gripper open/close via `FollowJointTrajectory` action.  
  - Attach/detach object to the EE for collision-aware retreat/place.

- **Configuration**  
  Single YAML file: arm group, EE link, world frame, named poses (e.g. home), PTP goal, pick/place object/surface and strategy parameters, gripper action and joint.

---

## Dependencies

- **ROS 2**: `rclcpp`, `rclcpp_action`, `moveit_ros_planning_interface`, `moveit_msgs`, `geometry_msgs`, `tf2`, `tf2_geometry_msgs`, `control_msgs`, `trajectory_msgs`
- **System**: `yaml-cpp`

Ensure MoveIt and your robot description are running (e.g. `move_group`) and the planning scene contains the object and surface for pick_place.

---

## Build

From the workspace root:

```bash
cd /path/to/ws
source /opt/ros/<distro>/setup.bash
colcon build --packages-select cell_ops_cpp
source install/setup.bash
```

Optional: build API docs (requires Doxygen):

```bash
cd build/cell_ops_cpp
make doc
# HTML output: build/cell_ops_cpp/doc/output/html/index.html
```

---

## Configuration

Config is passed as a file path via the `config` parameter. The YAML must contain the following.

### Top-level

| Key            | Required | Description |
|----------------|----------|-------------|
| `arm_group`    | No       | MoveIt planning group (default: `arm`) |
| `ee_link`      | No       | End-effector link for pose targets (default: `lbr_link_ee`) |
| `world_frame`  | No       | Planning frame (default: `world`) |
| `named_poses`  | Yes      | At least `home`: 7 joint values |
| `ptp`          | Yes      | PTP goal (see below) |
| `pick_place`   | Yes      | Object ID, grasp and place blocks |
| `gripper`      | Yes      | Action name, driver joint, open/close positions, duration |

### `named_poses`

```yaml
named_poses:
  home: [0.0, 0.436332, 0.0, 1.5708, 0.0, 0.0, 0.0]   # 7 joints
```

### `ptp`

```yaml
ptp:
  start: home   # currently only "home" supported
  goal_pose:
    xyz: [-0.30, -0.20, 0.75]
    rpy: [3.14159, 0.0, 0.0]
```

### `pick_place`

```yaml
pick_place:
  object_id: part_1

  grasp:
    strategy: top_down   # or top_down_align_obj
    approach_offset: 0.20
    retreat_offset: 0.20
    grasp_clearance: 0.03
    tcp_z_offset: 0.00
    yaw: 0.0

  place:
    strategy: on_surface_xy   # or on_surface_xy_align, keep_grasp_rpy
    surface_id: table_top_2
    xy: [0.05, -0.50]
    approach_offset: 0.20
    retreat_offset: 0.20
    place_clearance: 0.002
    rpy: [3.14159, 0.0, 0.0]
```

### `gripper`

```yaml
gripper:
  controller_action: /gripper_trajectory_controller/follow_joint_trajectory
  driver_joint: rq_robotiq_85_left_knuckle_joint
  open:  0.0
  close: 0.79
  seconds: 1.0
```

See `config/tasks.yaml` in this package for a full example.

---

## Running

**Required parameter**: `config` — path to the YAML config file.

**Optional parameter**: `task` — `ptp` (default) or `pick_place`.

Examples:

```bash
# PTP
ros2 run cell_ops_cpp cell_ops_node --ros-args \
  -p config:="$(ros2 pkg prefix cell_ops_cpp)/share/cell_ops_cpp/config/tasks.yaml" \
  -p task:=ptp

# Pick-and-place (same config; object/surface must be in the planning scene)
ros2 run cell_ops_cpp cell_ops_node --ros-args \
  -p config:="$(ros2 pkg prefix cell_ops_cpp)/share/cell_ops_cpp/config/tasks.yaml" \
  -p task:=pick_place
```

Using a custom path:

```bash
ros2 run cell_ops_cpp cell_ops_node --ros-args \
  -p config:=/path/to/my_tasks.yaml \
  -p task:=pick_place
```

Exit code: `0` on success, non-zero on failure (e.g. `3` when the scenario returns false).

---

## Architecture

- **cell_ops_node**  
  Parses `config` and `task`, loads YAML with `loadConfig()`, builds `MoveItContext` with `makeContext()`, creates a scenario with `makeScenario(ctx, cfg, task)`, runs `scenario->run()` once, then shuts down.

- **Scenarios**  
  Implement `IScenario` (`name()`, `run()`).  
  - **ScenarioPTP**: Sets current state as start, sets pose target from `cfg.ptp_goal`, plans and executes.  
  - **ScenarioPickPlace**: Waits for object and surface in the planning scene, computes pick/place poses via `computePickTopDown()` and `computePlaceOnSurface()`, then: open gripper → approach (OMPL) → grasp (Cartesian down) → close gripper → attach → retreat (Cartesian up) → place approach (OMPL) → place (Cartesian down) → open gripper → detach → retreat (Cartesian up) → home.

- **Libraries**  
  - **config_loader**: YAML → `Config` (see `types.hpp`).  
  - **moveit_context**: Holds node, `MoveGroupInterface`, `PlanningSceneInterface`, group/link/frame names.  
  - **gripper_client**: `FollowJointTrajectory` client; `sendPosition(pos, seconds)` for open/close.  
  - **pick_place_math**: `getBoxInfo()`, `computePickTopDown()`, `computePlaceOnSurface()` for approach/grasp/retreat and place poses.

---

## API Documentation

C++ API is documented in the headers with Doxygen. To generate HTML docs:

- **From CMake (recommended)**:  
  `colcon build --packages-select cell_ops_cpp` then `make doc` in `build/cell_ops_cpp`, or build the `doc` target from your IDE.  
  Open `build/cell_ops_cpp/doc/output/html/index.html`.

- **Standalone**:  
  From the package root, run `doxygen Doxyfile`. Output is under `doc/output/html/`.

Main components:

| Header / component   | Description |
|----------------------|-------------|
| `types.hpp`          | `Config`, `GraspSpec`, `PlaceSpec`, `PoseRPY`, `GripperConfig`, `GraspStrategy`, `PlaceStrategy` |
| `scenario.hpp`       | `IScenario` interface |
| `scenario_factory.hpp` | `ScenarioPTP`, `ScenarioPickPlace`, `makeScenario()` |
| `moveit_context.hpp` | `MoveItContext`, `makeContext()` |
| `config_loader.hpp`  | `loadConfig()` |
| `gripper_client.hpp` | `GripperClient` |
| `pick_place_math.hpp`| `PickPlan`, `PlacePlan`, `BoxInfo`, `getBoxInfo()`, `computePickTopDown()`, `computePlaceOnSurface()` |

---

## Troubleshooting

- **"Parameter 'config' is required"**  
  Pass a non-empty path: `-p config:=/path/to/tasks.yaml`.

- **"Missing objects in scene"**  
  For `pick_place`, the planning scene must contain the collision objects for `pick_place.object_id` and `pick_place.place.surface_id`. Start MoveIt and any node that adds these objects (e.g. from perception or static config).

- **"Gripper action server not available"**  
  Start the gripper controller so that the `FollowJointTrajectory` action in `gripper.controller_action` is advertised.

- **"Object/surface is not BOX primitive"**  
  Pick/place math expects a single BOX primitive per object/surface. Use box collision objects or extend the code for other shapes.

- **Plan/execution fails**  
  Check joint limits, collision geometry, and that the goal is reachable. Increase `arm.setPlanningTime()` / `setNumPlanningAttempts()` in the scenario if needed.

- **Build: yaml-cpp not found**  
  Install the system package, e.g. `sudo apt install libyaml-cpp-dev`.

- **Doxygen target missing**  
  Install Doxygen and ensure CMake finds it (`find_package(Doxygen)`). The `doc` target is only added when Doxygen is found.

---

## License

See `package.xml` for license and maintainer information.
