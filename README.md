# cell-workcell

ROS 2 workspace for a **robot cell** workcell: **KUKA LBR iiwa7** arm with **Robotiq 2F-85** gripper. Includes robot description, ROS 2 control, MoveIt 2 motion planning, scene loading, and manipulation tasks (point-to-point and pick-and-place).

**C++ packages** (`cell_ops_cpp`, `cell_scene_cpp`) are built with **C++17**.

## Overview

| Component | Description |
|-----------|-------------|
| **Robot** | KUKA LBR iiwa7 (via lbr_fri_ros2_stack) |
| **End effector** | Robotiq 2F-85 gripper (via ros2_robotiq_gripper) |
| **Stack** | ROS 2 Humble, MoveIt 2, ros2_control |

### Custom packages (this repo)

| Package | Purpose |
|---------|---------|
| `cell_description` | URDF/xacro for the cell (arm + gripper + optional environment) |
| `cell_bringup` | Launch files: control-only or full stack (MoveIt + scene + RViz) |
| `cell_moveit_config` | MoveIt SRDF, kinematics, controllers for the cell |
| `cell_scene_cpp` | Load collision/scene objects from YAML into the planning scene (C++17) |
| `cell_ops_cpp` | Task nodes: PTP motion and pick-and-place (C++17) |

### Dependencies (external)

- **lbr_fri_ros2_stack** – KUKA LBR description, FRI, ros2_control, MoveIt configs  
- **ros2_robotiq_gripper** – Robotiq 2F-85 driver and description  
- **fri** / **lbr_fri_idl** – FRI client and message definitions  

## Prerequisites

- **ROS 2** (tested with Humble on Ubuntu 22.04)
- Workspace dependencies: LBR and Robotiq stacks in `src/` (clone or use a `repos.yaml` and `vcs import`).

## Build

```bash
cd /path/to/cell-workcell
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Quick start

**Control only:**

```bash
ros2 launch cell_bringup bringup_cell_control.launch.py
```

**Full stack (MoveIt + scene + RViz):**

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py
```

**Pick-and-place task:**

```bash
ros2 launch cell_bringup bringup_cell_moveit.launch.py robot:=iiwa7 ee:=robotiq_2f85 task:=pick_place
```

## Documentation (Doxygen)

API and package documentation can be generated with Doxygen from the `src` directory:

```bash
cd src
doxygen Doxyfile
```

Then open the generated index in a browser:

- **Workspace docs:** [src/doc/html/index.html](src/doc/html/index.html)

If you publish the HTML (e.g. via GitHub Pages from `src/doc/html/` or a `docs/` copy), replace the path above with the public URL (e.g. `https://<username>.github.io/cell-workcell/`).

Per-package docs (e.g. `cell_ops_cpp` only) can be built from each package directory or via the package CMake `doc` target; see the individual package READMEs under `src/`.

## Repository layout

```
cell-workcell/
├── README.md
├── src/
│   ├── cell_bringup/
│   ├── cell_description/
│   ├── cell_moveit_config/
│   ├── cell_ops_cpp/      # C++17
│   ├── cell_scene_cpp/    # C++17
│   ├── doc/               # mainpage.dox; doc/html/ after doxygen
│   ├── Doxyfile           # top-level Doxygen config
│   ├── lbr_fri_ros2_stack/
│   ├── ros2_robotiq_gripper/
│   ├── fri/
│   └── lbr_fri_idl/
├── build/
├── install/
└── log/
```

## License

See individual packages and their `package.xml`.
