# cell_bringup

Launch and configuration for bringing up the **cell** workcell: a robot arm (default: KUKA LBR iiwa7) with an end effector (default: Robotiq 2F-85 gripper). This package starts the robot description, ROS 2 controllers, and optionally MoveIt, scene loading, task execution, and RViz so you can visualize and control the cell.

---

## Table of Contents

- [New to ROS? Start Here](#new-to-ros-start-here)
- [What This Package Does](#what-this-package-does)
- [Prerequisites](#prerequisites)
- [Quick Start](#quick-start)
- [Launch Files](#launch-files)
- [Usage Examples](#usage-examples)
- [Package Layout](#package-layout)
- [How to Add More Robots](#how-to-add-more-robots)
- [How to Add More End Effectors](#how-to-add-more-end-effectors)
- [Configuration Reference](#configuration-reference)
- [Documentation](#documentation)
- [Troubleshooting](#troubleshooting)

---

## New to ROS? Start Here

If you have little or no experience with ROS, these concepts will help you use this package.

### What is ROS 2?

**ROS 2** (Robot Operating System, version 2) is a set of libraries and tools for building robot software. You don’t need to know everything—just enough to run the cell and understand the basics below.

### Key terms

| Term | Meaning |
|------|--------|
| **Workspace** | A folder (e.g. `/home/ws`) that contains `src/` (your packages), `build/`, and `install/`. All your ROS packages live under `src/`. |
| **Package** | A unit of software (e.g. `cell_bringup`) with its own `package.xml` and files. This package is a **launch** package: it starts other programs. |
| **Launch file** | A script that starts one or more ROS **nodes** (programs). Running a launch file is how you “start” the cell. |
| **Node** | A running program that does one job (e.g. publish robot state, run a controller). |
| **Topic** | A channel for messages (e.g. joint positions). Nodes publish and subscribe to topics. |
| **Parameter** | A configuration value (e.g. robot type, file path) that nodes read at startup. |

### What you will do

1. **Build** the workspace once (compile and install packages).
2. **Source** the workspace so your shell knows where to find packages.
3. **Launch** the cell with one command; that starts the robot description, controllers, and (optionally) MoveIt and RViz.

You do **not** need to write code to use the default cell; the README below walks you through the exact commands.

---

## What This Package Does

- **Builds the robot description** from URDF/xacro (from `cell_description`) using the chosen `robot` and `ee` (end effector).
- **Starts ROS 2 control**: `robot_state_publisher`, `controller_manager`, and spawns the joint-state and trajectory controllers (arm + gripper).
- **Optionally** starts the full stack: MoveIt (motion planning), scene loader, task node, and RViz for visualization.

The actual robot **geometry** and **planning config** live in other packages (`cell_description`, `cell_moveit_config`). This package only **launches** them and provides the controller config (`config/ros2_controllers.yaml`).

---

## Prerequisites

- **ROS 2** (tested with Humble or newer).  
  [Install ROS 2](https://docs.ros.org/en/humble/Installation.html) if you don’t have it.
- A **workspace** that contains (and has been built):
  - `cell_description` – robot and end effector URDF/xacro
  - `cell_moveit_config` – MoveIt config (SRDF, kinematics, controllers)
  - For the full MoveIt launch: `cell_scene_cpp`, `cell_ops_cpp`, and MoveIt 2 packages

**Important:** Before any `ros2 launch` or `ros2 run` command, you must **source** your workspace so the shell can find the packages:

```bash
source /path/to/your/workspace/install/setup.bash
```

Example if your workspace is `/home/ws`:

```bash
source /home/ws/install/setup.bash
```

If you don’t source, you’ll get “Package not found” errors.

---

## Quick Start

### 1. Build the workspace

From your workspace root (e.g. `/home/ws`):

```bash
cd /home/ws
colcon build --packages-select cell_bringup
```

To build the cell and all packages it depends on:

```bash
colcon build
```

### 2. Source the workspace

```bash
source install/setup.bash
```

### 3. Launch the cell

**Option A – Control only (robot + controllers, no MoveIt/RViz)**

```bash
ros2 launch cell_bringup bringup_cell_control.launch.py
```

**Option B – Full stack (control + MoveIt + scene + task node + RViz)**

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py
```

After launching Option B, you should see RViz with the robot model. You can use the Motion Planning plugin to plan and (if connected to hardware or a simulator) execute motions.

---

## Launch Files

| Launch file | What it starts |
|-------------|----------------|
| `bringup_cell_control.launch.py` | `robot_state_publisher`, `controller_manager`, joint-state and trajectory controllers (arm + gripper). No MoveIt, no RViz. |
| `bringup_cell_moveit.launch.py` | Everything in control, plus: `bringup_cell_control` (included), `scene_loader_node`, `cell_ops_node`, `move_group`, and `rviz2` with a saved layout. |

### Launch arguments

Both launch files accept:

| Argument | Default | Description |
|----------|---------|-------------|
| `robot` | `iiwa7` | Robot arm type (must be supported in `cell_description` and `cell_moveit_config`). |
| `ee` | `robotiq_2f85` | End effector type (gripper/tool; must be supported in description and MoveIt config). |

The MoveIt launch file also accepts:

| Argument | Description |
|----------|-------------|
| `scene_yaml` | Path to scene YAML for `cell_scene_cpp`. |
| `config` | Path to tasks/config YAML for `cell_ops_cpp`. |
| `task` | Task name for `cell_ops_cpp` (e.g. `pick_place`). |

---

## Usage Examples

### Use default robot and end effector

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py
```

### Use a different robot or end effector (if already supported)

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py robot:=iiwa7 ee:=robotiq_2f85
```

### Control-only bringup (no MoveIt/RViz)

```bash
ros2 launch cell_bringup bringup_cell_control.launch.py
```

### Full bringup with custom scene and task config

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py \
  scene_yaml:=/path/to/scene.yaml \
  config:=/path/to/tasks.yaml \
  task:=pick_place
```
### Example Pick Place task for Kuka with robotiq gripper
```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py robot:=iiwa7 ee:=robotiq_2f85 task:=pick_place
```

Adding **new** `robot` or `ee` options requires adding support in `cell_description`, `cell_moveit_config`, and (for new joints/controllers) in this package’s config and launch files—see [How to Add More Robots](#how-to-add-more-robots) and [How to Add More End Effectors](#how-to-add-more-end-effectors).

---

## Package Layout

```
cell_bringup/
├── package.xml
├── setup.py
├── README.md
├── config/
│   └── ros2_controllers.yaml   # Controller manager, joint/gripper trajectory controllers
├── launch/
│   ├── bringup_cell_control.launch.py   # Robot + ROS 2 control only
│   └── bringup_cell_moveit.launch.py   # Full stack (control + MoveIt + scene + ops + RViz)
└── rviz/
    └── cell_layout.rviz        # Saved RViz layout for the cell
```

---

## How to Add More Robots

To support another arm (e.g. a different KUKA model or another manufacturer) in the same cell:

### 1. Add the robot in `cell_description`

- Add a new xacro file under `cell_description/urdf/robots/<robot_name>.xacro` that defines a macro (e.g. `robot_iiwa14`).
- In `cell_description/urdf/cells/cell.xacro`:
  - Add `xacro:include` for the new robot xacro.
  - In the `cell` macro, add a conditional (e.g. `xacro:if value="${robot == 'iiwa14'}"`) that instantiates your new robot macro.

See **cell_description** README for detailed steps.

### 2. Add MoveIt config in `cell_moveit_config`

- Add SRDF: `config/srdf/<robot_name>.srdf.xacro` and register it in `config/srdf/cell.srdf.xacro`.
- Add kinematics: `config/kinematics/<robot_name>.yaml` (and optionally `config/joint_limits/<robot_name>.yaml`).

See **cell_moveit_config** README for detailed steps.

### 3. Add controller config in **cell_bringup** (if joint names differ)

- Edit `config/ros2_controllers.yaml`:
  - If the new arm has different joint names, add or duplicate the `joint_trajectory_controller` section with the correct `joints` list for that robot.  
  - You may need to make the controller config **robot-dependent** (e.g. separate YAML files per robot or conditional includes) if you support multiple arms in one workspace.

### 4. Wire kinematics in **cell_bringup** launch file

- In `launch/bringup_cell_moveit.launch.py`, the kinematics (and optionally joint_limits) are currently **hardcoded** to `iiwa7`. To support multiple robots:
  - Use the `robot` launch argument to select the correct config file.
  - Replace the hardcoded `PathJoinSubstitution([moveit_cfg, "config", "kinematics", "iiwa7.yaml"])` with a path that depends on `robot` (e.g. `config/kinematics/<robot>.yaml`).
  - Do the same for the RViz node if it loads kinematics.
  - If you use joint_limits, load the appropriate `config/joint_limits/<robot>.yaml` for the selected robot.

After that, you can run:

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py robot:=<robot_name> ee:=<ee_name>
```

---

## How to Add More End Effectors

To support another gripper or tool (end effector) in the same cell:

### 1. Add the end effector in `cell_description`

- Add a new xacro under `cell_description/urdf/end_effectors/<ee_name>.xacro` that defines a macro (e.g. `ee_robotiq_140`).
- In `cell_description/urdf/cells/cell.xacro`, add the include and a conditional (e.g. `xacro:if value="${ee == 'robotiq_140'}"`) that instantiates your new EE macro.

See **cell_description** README for detailed steps.

### 2. Add MoveIt config in `cell_moveit_config`

- Add SRDF: `config/srdf/<ee_name>.srdf.xacro` and register it in `config/srdf/cell.srdf.xacro`.
- In `config/controllers/moveit_controllers.yaml`, add the new gripper/tool controller and map it to the correct action interface.

See **cell_moveit_config** README for detailed steps.

### 3. Add ROS 2 control in **cell_description**

- In `cell_description/urdf/ros2_control/cell_ros2_control.xacro`, add the joints and interfaces for the new end effector (or use a separate xacro included conditionally by `ee`).

### 4. Add controller config in **cell_bringup**

- In `config/ros2_controllers.yaml`:
  - Add a new controller block for the new end effector (e.g. `gripper_140_trajectory_controller`) with the correct `joints` and interface types.
  - The launch file spawns `joint_state_broadcaster`, `joint_trajectory_controller`, and `gripper_trajectory_controller` by name. If you use a **different controller name** for the new EE (e.g. `gripper_140_trajectory_controller`), you must update `launch/bringup_cell_control.launch.py` to spawn that controller (e.g. by making the spawner list depend on the `ee` argument or by spawning all gripper controllers you define).

After that, you can run:

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py robot:=iiwa7 ee:=<ee_name>
```

---

## Configuration Reference

| File | Purpose |
|------|--------|
| `config/ros2_controllers.yaml` | Controller manager update rate; definitions for `joint_state_broadcaster`, `joint_trajectory_controller` (arm), and `gripper_trajectory_controller` (gripper joints and interfaces). |
| `rviz/cell_layout.rviz` | Saved RViz display configuration used by `bringup_cell_moveit.launch.py`. |

---

## Documentation

This package is **launch and configuration only** (Python launch files and YAML). There is no C++ or Python library API to document, so **Doxygen is not used** for this package. For day-to-day use, this README and the comments in the launch and config files are sufficient.

For design and “how to add robots/end effectors” details:

- **cell_description** – URDF/xacro layout and how to add new robots and end effectors.
- **cell_moveit_config** – MoveIt SRDF, kinematics, and controller config and how to add new robots and end effectors.

Some packages in this workspace (e.g. `cell_ops_cpp`, `cell_moveit_config`, `cell_description`) provide Doxygen for their config or code; see their READMEs if you need generated HTML docs.

---

## Troubleshooting

### “Package 'cell_bringup' not found”

- You didn’t source the workspace. Run:  
  `source /path/to/workspace/install/setup.bash`
- The package wasn’t built. From the workspace root:  
  `colcon build --packages-select cell_bringup`  
  then source again.

### “Package 'cell_description' not found” (or cell_moveit_config, etc.)

- Build and source the whole workspace:  
  `colcon build`  
  `source install/setup.bash`

### RViz shows no robot / wrong model

- Make sure you launched `bringup_cell_moveit.launch.py` (which starts `robot_state_publisher` and passes the robot description to RViz).
- Check that the `robot` and `ee` arguments match what’s implemented in `cell_description` and `cell_moveit_config`.

### Controllers don’t load / spawner errors

- Check that the joint names in `config/ros2_controllers.yaml` match the URDF produced by `cell_description` for your chosen `robot` and `ee`. For a new robot or EE, update the controller config and (if needed) the spawner list in `bringup_cell_control.launch.py`.

### MoveIt doesn’t plan or can’t find kinematics

- For a new robot, ensure `cell_moveit_config` has the correct SRDF and kinematics YAML, and that **cell_bringup**’s MoveIt launch file loads the right kinematics (and joint_limits) file for the selected `robot` (see [How to Add More Robots](#how-to-add-more-robots)).

---

## Summary

- **cell_bringup** starts the cell: robot description, ROS 2 control, and (optionally) MoveIt, scene, task node, and RViz.
- **Quick start:**  
  `source install/setup.bash`  
  `ros2 launch cell_bringup bringup_cell_moveit.launch.py`
- **Arguments:** `robot:=<name>` and `ee:=<name>` to choose arm and end effector (if supported).
- **Adding robots/end effectors:** add description and MoveIt config in **cell_description** and **cell_moveit_config**, then add or adjust controller config and launch logic in **cell_bringup** as described above.

For more on ROS 2 and MoveIt, see the [ROS 2 Documentation](https://docs.ros.org/) and [MoveIt 2 Documentation](https://moveit.picknik.ai/main/doc/index.html).
