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

These are cloned automatically using the provided `repos.yaml`:

| Repository | Description |
|------------|-------------|
| [lbr_fri_ros2_stack](https://github.com/lbr-stack/lbr_fri_ros2_stack) | KUKA LBR description, FRI, ros2_control, MoveIt configs |
| [ros2_robotiq_gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper) | Robotiq 2F-85 driver and description |

## Installation

### Prerequisites

- **Ubuntu 22.04**
- **ROS 2 Humble** ([installation guide](https://docs.ros.org/en/humble/Installation.html))
- **ROS 2 development tools**:

```bash
sudo apt install ros-dev-tools
```

### Clone and setup

1. **Create workspace and clone this repository:**

```bash
mkdir -p ~/cell_ws
cd ~/cell_ws
git clone https://github.com/YOUR_USERNAME/cell-workcell.git .
```

2. **Clone dependencies using vcs:**

```bash
vcs import < repos.yaml
```

3. **Install ROS dependencies:**

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src -i -r -y
```

4. **Build the workspace:**

```bash
colcon build --symlink-install
source install/setup.bash
```

> **Note:** Replace `YOUR_USERNAME` with the actual GitHub username where this repo is hosted.

## Quick start

**Control only (robot + controllers, no MoveIt/RViz):**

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

API and package documentation can be generated with Doxygen:

```bash
cd src
doxygen Doxyfile
```

Then open the generated index in a browser:

- **Workspace docs:** [src/doc/html/index.html](src/doc/html/index.html)

Per-package docs can be built from each package directory; see the individual package READMEs under `src/`.

## Repository layout

```
cell-workcell/
├── README.md
├── repos.yaml              # vcs import file for dependencies
├── src/
│   ├── cell_bringup/       # Launch and controller config
│   ├── cell_description/   # URDF/xacro for the cell
│   ├── cell_moveit_config/ # MoveIt config (SRDF, kinematics)
│   ├── cell_ops_cpp/       # Task nodes (C++17)
│   ├── cell_scene_cpp/     # Scene loader (C++17)
│   ├── doc/                # Doxygen mainpage
│   └── Doxyfile            # Top-level Doxygen config
├── build/                  # colcon build output (not committed)
├── install/                # colcon install output (not committed)
└── log/                    # colcon log output (not committed)
```

## License

See individual packages and their `package.xml`.
