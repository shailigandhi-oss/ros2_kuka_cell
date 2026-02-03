# cell_description

URDF (robot geometry) and configuration for the **cell** workcell: a KUKA LBR iiwa7 arm with a Robotiq 2F-85 gripper. This package defines the robot’s links, joints, and optional environment (e.g. table), and wires them into a single **robot description** that other packages (e.g. **cell_bringup**, **cell_moveit_config**) use for visualization, control, and motion planning.

---

## Table of Contents

- [What You Need to Know (ROS / URDF Basics)](#what-you-need-to-know-ros--urdf-basics)
- [Prerequisites](#prerequisites)
- [Building the Workspace](#building-the-workspace)
- [Usage](#usage)
- [Package Layout](#package-layout)
- [How to Add More Robots](#how-to-add-more-robots)
- [How to Add More End Effectors](#how-to-add-more-end-effectors)
- [Configuration Files Reference](#configuration-files-reference)
- [Documentation (Doxygen)](#documentation-doxygen)

---

## What You Need to Know (ROS / URDF Basics)

If you are new to ROS or robot descriptions, here are the essentials:

| Term | Meaning |
|------|--------|
| **ROS 2** | Robot Operating System (version 2). A framework of tools and libraries for building robot software. |
| **URDF** | Unified Robot Description Format. An XML format that describes a robot’s **links** (rigid bodies) and **joints** (how they move). |
| **xacro** | XML macro language. Used to build URDF from reusable pieces (e.g. different arms or grippers) and to avoid repetition. |
| **Robot description** | The final URDF string (or parameter) that ROS nodes use. Often produced by running **xacro** on a top-level file (e.g. `cell.xacro`). |
| **ros2_control** | A ROS 2 framework that connects the robot description to hardware or simulators via **hardware interfaces** (position, velocity, effort). |
| **robot_state_publisher** | A ROS node that reads the robot description and joint states, and publishes the **TF tree** (transforms between all links). |

This package (**cell_description**) only holds **description files** (xacro, config). It does not run any nodes by itself. The **cell_bringup** package launches `robot_state_publisher`, the controller manager, and (with MoveIt) the move group, using the description built from this package.

---

## Prerequisites

- **ROS 2** (tested with Humble or newer).
- A **workspace** that contains:
  - **lbr_description** (KUKA LBR iiwa7 URDF and ros2_control from the `lbr_fri_ros2_stack`).
  - **robotiq_description** (Robotiq 2F-85 gripper macro).
  - **cell_bringup** (launch files that build the description and start nodes).
- **xacro** (usually installed with `ros-humble-xacro` or your distro’s equivalent).

Source your workspace overlay before building or running:

```bash
source /path/to/your/install/setup.bash
```

---

## Building the Workspace

From your workspace root (e.g. `/home/ws`):

```bash
cd /home/ws
colcon build --packages-select cell_description
source install/setup.bash
```

To build the whole workspace (including `cell_bringup`, `lbr_description`, etc.):

```bash
colcon build
source install/setup.bash
```

---

## Usage

You do **not** launch `cell_description` by itself. Other packages use it to **build** the robot description and then run nodes.

### How the description is built

The top-level file is **`urdf/cells/cell.xacro`**. It is processed by **xacro** with arguments:

- **`robot`** – which arm to use (e.g. `iiwa7`).
- **`ee`** – which end effector to use (e.g. `robotiq_2f85`).
- **`robot_tool_link`** – link on the arm where the end effector is attached (e.g. `lbr_link_ee`).

Example (from a launch file or command line):

```bash
xacro $(ros2 pkg prefix cell_description)/share/cell_description/urdf/cells/cell.xacro robot:=iiwa7 ee:=robotiq_2f85 robot_tool_link:=lbr_link_ee
```

Launch files in **cell_bringup** do this for you when you run:

```bash
ros2 launch cell_bringup bringup_cell_control.launch.py
# or with MoveIt + RViz:
ros2 launch cell_bringup bringup_cell_moveit.launch.py
```

You can override robot and end effector:

```bash
ros2 launch cell_bringup bringup_cell_control.launch.py robot:=iiwa7 ee:=robotiq_2f85
```

### What this package provides

- **Geometry**: world link, arm (from lbr_description), gripper (from robotiq_description), optional table (environment macro).
- **ros2_control**: The **cell** adds a single `ros2_control` block in `cell_ros2_control.xacro` with the **gripper** joints only (mock hardware). The **arm** joints are provided by **lbr_description** (its own ros2_control system). So the full cell has two hardware systems: one for the arm, one for the gripper.

---

## Package Layout

```
cell_description/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── cell_layout.yaml       # Layout and planning-scene options (e.g. table pose)
└── urdf/
    ├── cells/
    │   └── cell.xacro         # Top-level: composes robot + EE + env + ros2_control
    ├── end_effectors/
    │   └── robotiq_2f85.xacro # Wrapper around robotiq_description macro
    ├── environment/
    │   └── table_visual.xacro # Optional table (visual only)
    ├── robots/
    │   └── iiwa7.xacro        # Wrapper: lbr iiwa7 + fixed joint to world
    └── ros2_control/
        └── cell_ros2_control.xacro  # Gripper joints for the cell (mock hardware)
```

Launch files that **use** this description live in **cell_bringup**, not here.

---

## How to Add More Robots

To support another arm (e.g. iiwa14 or a different vendor) in the same cell:

### 1. Add a new robot xacro

Create **`urdf/robots/<robot_name>.xacro`** (e.g. `urdf/robots/iiwa14.xacro`). In it:

- **Include** the vendor’s description file (e.g. from `lbr_description` or another package) that defines the arm’s links and joints.
- Define a **macro** (e.g. `robot_iiwa14`) with parameters such as `xyz` and `rpy`.
- Inside the macro:
  - Call the vendor’s top-level macro (e.g. `<xacro:iiwa14/>`).
  - Add a **fixed joint** from `world` to the robot’s base link, using the `xyz` and `rpy` parameters.

Use **`urdf/robots/iiwa7.xacro`** as a template; only the macro name, include path, and link/joint names change.

### 2. Register the robot in the cell

In **`urdf/cells/cell.xacro`**:

- Add:  
  `<xacro:include filename="$(find cell_description)/urdf/robots/<robot_name>.xacro"/>`
- In the **`cell`** macro, add a conditional that calls your new robot macro when `robot` equals your robot name, e.g.  
  `<xacro:if value="${robot == 'iiwa14'}">`  
  `  <xacro:robot_iiwa14 xyz="${robot_xyz}" rpy="${robot_rpy}"/>`  
  `</xacro:if>`

### 3. ros2_control for the new robot

- If the **vendor** package (e.g. `lbr_description`) already provides a `ros2_control` block for that robot (like for iiwa7), you do **not** need to add arm joints to `cell_ros2_control.xacro`. The cell’s `cell_ros2_control` is only for the **end effector** joints.
- If you are integrating a robot that has **no** ros2_control in its description, you must add its joints to a `ros2_control` block (either in a new xacro or inside `cell_ros2_control.xacro`) and use the same hardware plugin and interface names that your controllers expect.

### 4. Use the new robot from launch

In **cell_bringup**, ensure the launch file passes **`robot:=<robot_name>`** and that the rest of the stack (e.g. **cell_moveit_config**) has the matching SRDF, kinematics, and controllers for that robot. Then:

```bash
ros2 launch cell_bringup bringup_cell_control.launch.py robot:=<robot_name> ee:=<ee_name>
```

---

## How to Add More End Effectors

To support another gripper or tool in the same cell:

### 1. Add a new end effector xacro

Create **`urdf/end_effectors/<ee_name>.xacro`** (e.g. `urdf/end_effectors/robotiq_140.xacro`). In it:

- **Include** the vendor’s macro file (e.g. from `robotiq_description`) that defines the gripper’s links and joints.
- Define a **macro** (e.g. `ee_robotiq_140`) with at least:
  - **`parent_link`** – the link on the arm where the tool is attached (e.g. `lbr_link_ee`).
  - **`prefix`** – a short prefix for all joint/link names (e.g. `rq_`) to avoid clashes when multiple tools exist.
  - **`xyz`**, **`rpy`** – pose of the end effector relative to `parent_link`.
- Call the vendor’s macro with `parent="${parent_link}"`, `prefix="${prefix}"`, and **`include_ros2_control:=false`** so that we can add the joints in **cell_ros2_control** (one place for all cell end effectors).

Use **`urdf/end_effectors/robotiq_2f85.xacro`** as a template.

### 2. Register the end effector in the cell

In **`urdf/cells/cell.xacro`**:

- Add:  
  `<xacro:include filename="$(find cell_description)/urdf/end_effectors/<ee_name>.xacro"/>`
- In the **`cell`** macro, add a conditional that calls your new EE macro when `ee` equals your EE name, e.g.  
  `<xacro:if value="${ee == 'robotiq_140'}">`  
  `  <xacro:ee_robotiq_140 prefix="rq_" parent_link="${robot_tool_link}" xyz="${ee_xyz}" rpy="${ee_rpy}"/>`  
  `</xacro:if>`

### 3. Add the end effector joints to ros2_control

In **`urdf/ros2_control/cell_ros2_control.xacro`**:

- Add a **`<joint>`** block for **each** joint of the new end effector (use the **prefixed** names that appear in the URDF).
- For each joint, declare the same **command_interface** and **state_interface** that your controllers expect (e.g. `position`). The current cell uses **mock_components/GenericSystem**; if you switch to real hardware, you would change the plugin and possibly the interfaces.

Use the existing Robotiq 2F-85 joints in that file as a template; match the joint names to what your EE xacro produces (with the chosen `prefix`).

### 4. Use the new end effector from launch

Ensure **cell_bringup** and **cell_moveit_config** support the new `ee` (SRDF, MoveIt controllers). Then:

```bash
ros2 launch cell_bringup bringup_cell_control.launch.py robot:=iiwa7 ee:=<ee_name>
```

---

## Configuration Files Reference

| File | Purpose |
|------|--------|
| **urdf/cells/cell.xacro** | Top-level cell: includes robot, EE, environment, and ros2_control; defines the `cell` macro with `robot`, `ee`, poses, and `robot_tool_link`. |
| **urdf/robots/iiwa7.xacro** | Wraps `lbr_description`’s iiwa7: fixed joint from world to arm base, macro `robot_iiwa7` with xyz/rpy. |
| **urdf/end_effectors/robotiq_2f85.xacro** | Wraps `robotiq_description`’s 2F-85 macro: `ee_robotiq_2f85` with parent_link, prefix, xyz, rpy; `include_ros2_control:=false`. |
| **urdf/ros2_control/cell_ros2_control.xacro** | Single `ros2_control` system (mock) with **gripper** joints only. Arm is controlled by lbr_description’s own ros2_control. |
| **urdf/environment/table_visual.xacro** | Optional macro `env_table_visual` for a table (visual only). Can be instantiated from the cell or from config if needed. |
| **config/cell_layout.yaml** | Layout and planning-scene data: frame_id, robot/EE choice, poses, optional table dimensions/pose, collision objects. Used by other packages (e.g. scene or MoveIt), not by xacro directly. |

---

## Documentation (Doxygen)

This package contains **only description and config files** (xacro, YAML). There is no C++ or Python source code, so Doxygen is only used to turn this README into HTML if desired. To generate the doc:

```bash
cd /path/to/cell_description
doxygen Doxyfile
```

Then open **`doc/html/index.html`**. For day-to-day use, this README and the comments in the xacro files are sufficient.

---

## Summary

- **cell_description** holds the **URDF** (and ros2_control for the gripper) for the cell (iiwa7 + Robotiq 2F-85).
- The description is **built** by running **xacro** on **`urdf/cells/cell.xacro`** with `robot:=`, `ee:=`, and `robot_tool_link:=`. **cell_bringup** does this when you launch the cell.
- To **add robots**: add a robot xacro under `urdf/robots/`, register it in `cell.xacro`, and ensure ros2_control is provided (by the vendor or in the cell). Then use `robot:=<name>` in launch.
- To **add end effectors**: add an EE xacro under `urdf/end_effectors/`, register it in `cell.xacro`, and add its joints to `cell_ros2_control.xacro`. Then use `ee:=<name>` in launch and update **cell_moveit_config** (SRDF and controllers) for that EE.

For more on ROS 2 and URDF, see the [ROS 2 Documentation](https://docs.ros.org/) and [URDF Tutorials](https://docs.ros.org/en/humble/Tutorials/Intermediate/URDF/URDF-Main.html).
