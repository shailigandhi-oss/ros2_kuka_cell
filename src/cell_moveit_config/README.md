# cell_moveit_config

MoveIt configuration for the **cell** robot workcell: a KUKA LBR iiwa7 arm with a Robotiq 2F-85 gripper. This package defines planning groups, kinematics, controllers, and semantic (SRDF) data so that MoveIt can plan and execute motions for your robot.

---

## Table of Contents

- [What You Need to Know (ROS / MoveIt Basics)](#what-you-need-to-know-ros--moveit-basics)
- [Prerequisites](#prerequisites)
- [Building the Workspace](#building-the-workspace)
- [Usage](#usage)
- [Package Layout](#package-layout)
- [How to Add More Robots](#how-to-add-more-robots)
- [How to Add More End Effectors](#how-to-add-more-end-effectors)
- [Configuration Files Reference](#configuration-files-reference)
- [Documentation (Doxygen)](#documentation-doxygen)

---

## What You Need to Know (ROS / MoveIt Basics)

If you are new to ROS or MoveIt, here are the essentials:

| Term | Meaning |
|------|--------|
| **ROS 2** | Robot Operating System (version 2). A framework of tools and libraries for building robot software. |
| **Workspace** | A folder (e.g. `/home/ws`) containing `src/`, `build/`, and `install/`. Your packages live in `src/`. |
| **Package** | A unit of software (e.g. `cell_moveit_config`) with its own `package.xml` and `CMakeLists.txt`. |
| **MoveIt** | A motion-planning framework. It uses a **URDF** (robot geometry) and **SRDF** (semantic info: groups, collisions) to plan collision-free trajectories. |
| **URDF** | Unified Robot Description Format. Describes the robot’s links and joints. |
| **SRDF** | Semantic Robot Description Format. Describes planning groups, end effectors, and which collisions to ignore. |
| **xacro** | XML macro language. Used to build URDF/SRDF from reusable pieces (e.g. different arms or grippers). |
| **Launch file** | A script that starts ROS nodes (e.g. `move_group`, RViz). |

This package (**cell_moveit_config**) only holds **configuration files** for MoveIt. It does not start the robot by itself; the **cell_bringup** package launches the system (controllers + MoveIt + RViz) and loads these configs.

---

## Prerequisites

- **ROS 2** (tested with Humble or newer; use your distro’s install instructions).
- A **workspace** that already contains:
  - `cell_description` (URDF/xacro for the cell)
  - `cell_bringup` (launch files that start the cell and MoveIt)
  - MoveIt 2 packages: `moveit_ros_move_group`, etc.
- Optional: **RViz 2** for visualization.

Make sure your workspace is built and that you source the overlay before running any commands:

```bash
source /path/to/your/install/setup.bash
```

---

## Building the Workspace

From your workspace root (e.g. `/home/ws`):

```bash
cd /home/ws
colcon build --packages-select cell_moveit_config
source install/setup.bash
```

To build the whole workspace (including `cell_bringup` and `cell_description`):

```bash
colcon build
source install/setup.bash
```

---

## Usage

You do **not** launch `cell_moveit_config` by itself. The **cell_bringup** package starts the cell (robot description, controllers, MoveIt, and RViz) and loads the config from this package.

### Start the cell with MoveIt and RViz

From the workspace root, after sourcing:

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py
```

Default: **robot** = `iiwa7`, **end effector** = `robotiq_2f85`.

### Use a different robot or end effector

If your launch file supports it, pass arguments:

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py robot:=iiwa7 ee:=robotiq_2f85
```

(Adding new `robot` or `ee` options requires adding the corresponding config and SRDF as described below.)

### What you should see

- **Terminal**: `move_group` and other nodes running.
- **RViz**: The robot model. You can use the Motion Planning plugin to plan and (if connected to hardware or a simulator) execute motions.

---

## Package Layout

```
cell_moveit_config/
├── CMakeLists.txt
├── package.xml
├── README.md
└── config/
    ├── controllers/
    │   └── moveit_controllers.yaml    # MoveIt → joint/gripper controllers
    ├── joint_limits/
    │   └── iiwa7.yaml                 # Optional joint limits
    ├── kinematics/
    │   └── iiwa7.yaml                 # IK solver for the arm
    ├── planning_pipelines/
    │   └── ompl_planning.yaml         # OMPL planning pipeline
    └── srdf/
        ├── cell.srdf.xacro           # Composes robot + end effector SRDF
        ├── iiwa7.srdf.xacro          # Arm planning group & collision defaults
        └── robotiq_2f85.srdf.xacro   # Gripper group & end-effector definition
```

Launch files that start MoveIt for the cell live in **cell_bringup**, not in this package.

---

## How to Add More Robots

To support another arm (e.g. a different KUKA model or another manufacturer) in the same “cell” setup:

### 1. Add a new SRDF xacro for the arm

Create `config/srdf/<robot_name>.srdf.xacro` (e.g. `config/srdf/iiwa14.srdf.xacro`). In it:

- Define a **macro** (e.g. `srdf_iiwa14`) that contains:
  - A **planning group** for the arm (e.g. `group name="arm"` with a `chain` from `base_link` to `tip_link`).
  - **Disabled collisions** between adjacent links (`disable_collisions` with reason `Adjacent`).
  - Optional **group states** (e.g. `home`).

Use `config/srdf/iiwa7.srdf.xacro` as a template; adjust link/joint names to match your robot’s URDF.

### 2. Register the robot in the cell SRDF

In `config/srdf/cell.srdf.xacro`:

- Add:  
  `xacro:include filename="$(find cell_moveit_config)/config/srdf/<robot_name>.srdf.xacro"/>`
- In the `cell_semantic` macro, add a conditional that invokes your new macro when `robot` equals your robot name, e.g.  
  `xacro:if value="${robot == 'iiwa14'}">`  
  `  <xacro:srdf_iiwa14/>`  
  `</xacro:if>`

### 3. Add kinematics and (optional) joint limits

- Add `config/kinematics/<robot_name>.yaml` with the `arm` group and kinematics solver (e.g. KDL). Copy from `config/kinematics/iiwa7.yaml` and adapt.
- Optionally add `config/joint_limits/<robot_name>.yaml` and reference it from your launch logic if needed.

### 4. Wire the new robot in the launch file

In **cell_bringup** (e.g. `bringup_cell_moveit.launch.py`), ensure:

- The `robot` launch argument can be set to your new robot name.
- The URDF is built with that `robot` argument (your `cell_description` must support it).
- The correct kinematics (and optionally joint_limits) config file is loaded for that robot (e.g. by selecting the yaml based on the `robot` argument).

After that, you can run:

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py robot:=<robot_name> ee:=<ee_name>
```

---

## How to Add More End Effectors

To support another gripper or tool (end effector) in the same cell:

### 1. Add a new SRDF xacro for the end effector

Create `config/srdf/<ee_name>.srdf.xacro` (e.g. `config/srdf/robotiq_140.srdf.xacro`). In it:

- Define a **macro** (e.g. `srdf_robotiq_140`) that contains:
  - A **group** for the gripper/tool (all joints that move the end effector).
  - An **end_effector** block linking that group to the arm’s tool link (e.g. `parent_link="lbr_link_ee"`).
  - **disable_collisions** between the arm’s last links and the end effector (reason `Mounted`) and between adjacent links of the end effector (reason `Adjacent`).

Use `config/srdf/robotiq_2f85.srdf.xacro` as a template; adjust joint/link names to match your URDF.

### 2. Register the end effector in the cell SRDF

In `config/srdf/cell.srdf.xacro`:

- Add:  
  `xacro:include filename="$(find cell_moveit_config)/config/srdf/<ee_name>.srdf.xacro"/>`
- In the `cell_semantic` macro, add a conditional that invokes your new macro when `ee` equals your end effector name, e.g.  
  `xacro:if value="${ee == 'robotiq_140'}">`  
  `  <xacro:srdf_robotiq_140/>`  
  `</xacro:if>`

### 3. Add controller config for the new end effector

In `config/controllers/moveit_controllers.yaml`:

- Add an entry under `controller_names` for the new gripper/tool controller.
- Define that controller (e.g. `gripper_140_trajectory_controller`) with the same structure as `gripper_trajectory_controller`, using the correct joint names and `default: false` so the arm remains the default.

### 4. Ensure URDF and launch support the new EE

In **cell_description**, the main cell xacro must support the new `ee` argument. In **cell_bringup**, the launch file should already pass `ee` through; if you use different controller names or parameters per EE, extend the launch file to load the right config for the selected `ee`.

Then you can run:

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py robot:=iiwa7 ee:=<ee_name>
```

---

## Configuration Files Reference

| File | Purpose |
|------|--------|
| `config/srdf/cell.srdf.xacro` | Top-level SRDF: includes robot and EE SRDFs and composes them via the `cell_semantic` macro. |
| `config/srdf/iiwa7.srdf.xacro` | Arm: planning group `arm`, adjacent link collisions, optional `home` state. |
| `config/srdf/robotiq_2f85.srdf.xacro` | Gripper: group `gripper`, end_effector, mounted/adjacent collision disables. |
| `config/controllers/moveit_controllers.yaml` | MoveIt controller manager and mapping to `FollowJointTrajectory` actions (arm + gripper). |
| `config/kinematics/iiwa7.yaml` | IK solver (e.g. KDL) and settings for the `arm` group. |
| `config/joint_limits/iiwa7.yaml` | Optional joint limits for the arm. |
| `config/planning_pipelines/ompl_planning.yaml` | OMPL planning pipeline and request adapters for motion planning. |

---

## Documentation (Doxygen)

This package contains **only configuration data** (YAML and xacro files). There is no C++ or Python source code, so Doxygen is only used to turn this README into HTML if desired. To generate the doc:

```bash
cd /path/to/cell_moveit_config
doxygen Doxyfile
```

Then open `doc/html/index.html`. For day-to-day use, this README and the comments in the config/xacro files are sufficient.

---

## Summary

- **cell_moveit_config** holds MoveIt config (SRDF, kinematics, controllers, planning) for the cell (iiwa7 + Robotiq 2F-85).
- You **launch** the system with:  
  `ros2 launch cell_bringup bringup_cell_moveit.launch.py`  
  (optionally with `robot:=` and `ee:=`).
- To **add robots**: add a new SRDF xacro, register it in `cell.srdf.xacro`, add kinematics (and optionally joint_limits), and wire the launch file and URDF.
- To **add end effectors**: add a new SRDF xacro, register it in `cell.srdf.xacro`, add the controller in `moveit_controllers.yaml`, and ensure URDF and launch support the new `ee`.

For more on ROS 2 and MoveIt, see the [ROS 2 Documentation](https://docs.ros.org/) and [MoveIt 2 Documentation](https://moveit.picknik.ai/main/doc/index.html).
