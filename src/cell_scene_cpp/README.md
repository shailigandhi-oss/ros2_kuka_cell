# cell_scene_cpp

ROS 2 package for loading and applying scene/collision objects to the MoveIt planning scene from YAML configuration. Supports primitive shapes (box, sphere, cylinder, cone), mesh files (STL), and URDF-defined geometry. Built with **C++17**.

## Features

- **Primitive shapes**: Box, sphere, cylinder, cone (via YAML `type` and dimensions).
- **Mesh objects**: Load collision geometry from STL files (ASCII or binary).
- **URDF objects**: Use collision geometry from URDF files (primitives and meshes); supports optional link name to restrict to a single link.
- **YAML scene config**: Define `frame_id`, `collision_objects`, and `objects` (e.g. movable parts) in a single file.
- **PlanningScene integration**: Apply all objects to MoveIt's planning scene via `PlanningSceneInterface`.

## Requirements

- ROS 2 (tested with Humble).
- MoveIt 2, `moveit_msgs`, `geometry_msgs`, `shape_msgs`, `tf2`, `tf2_geometry_msgs`.
- `yaml-cpp`, `urdfdom` (for URDF parsing).

## Build

From your workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select cell_scene_cpp
source install/setup.bash
```

## Usage

### Scene loader node

Load a scene from a YAML file and apply it to the planning scene on startup:

```bash
ros2 run cell_scene_cpp scene_loader_node --ros-args \
  -p scene_yaml:=/path/to/scene.yaml \
  -p apply_on_start:=true
```

Parameters:

- **`scene_yaml`** (string, required): Path to the scene YAML file.
- **`apply_on_start`** (bool, default: `true`): If true, applies collision objects once at startup.

### YAML scene format

**Note:** The existing `config/scene.yaml` is unchanged and uses only `box` type. The following documents all supported types for new or extended configs.

- **`frame_id`** (optional): Reference frame for all objects (default: `world`).
- **`collision_objects`**: List of static collision objects.
- **`objects`**: List of objects (e.g. movable parts); same schema as collision objects.

Each object must have:

- **`id`** (string): Unique identifier.
- **`type`** (string): One of `box`, `sphere`, `cylinder`, `cone`, `mesh`, `urdf`.
- **`pose`**: `xyz: [x, y, z]` and `rpy: [roll, pitch, yaw]` in radians.

Type-specific fields:

| Type      | Required fields | Optional |
|-----------|-----------------|----------|
| `box`     | `size: [x, y, z]` | — |
| `sphere`  | `radius` or `size: [r]` | — |
| `cylinder`| `radius` and `height`, or `size: [r, h]` | — |
| `cone`    | `radius` and `height`, or `size: [r, h]` | — |
| `mesh`    | `mesh_file: <path>` (e.g. `.stl`) | — |
| `urdf`    | `urdf_file: <path>` | `link_name` to use a specific link |

Example (primitives only; `scene.yaml` is not modified):

```yaml
frame_id: world

collision_objects:
  - id: table_top
    type: box
    size: [0.4, 0.4, 0.05]
    pose:
      xyz: [-0.5, 0.0, 0.3]
      rpy: [0.0, 0.0, 1.47]

  - id: pillar
    type: cylinder
    radius: 0.05
    height: 0.5
    pose:
      xyz: [0.2, 0.0, 0.25]
      rpy: [0, 0, 0]

  - id: ball
    type: sphere
    radius: 0.03
    pose:
      xyz: [0.0, 0.0, 0.5]
      rpy: [0, 0, 0]

objects:
  - id: part_1
    type: box
    size: [0.05, 0.05, 0.10]
    pose:
      xyz: [-0.5, 0.0, 0.375]
      rpy: [0.0, 0.0, 0.0]
```

Example with mesh and URDF:

```yaml
frame_id: world

collision_objects:
  - id: custom_mesh
    type: mesh
    mesh_file: /path/to/mesh.stl
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]

  - id: from_urdf
    type: urdf
    urdf_file: /path/to/robot.urdf
    link_name: base_link
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
```

- **Mesh**: Paths can be absolute or relative; STL (ASCII and binary) is supported.
- **URDF**: Mesh paths inside the URDF are resolved relative to the URDF file directory. `package://` is not resolved by this package; use absolute or relative paths, or resolve before passing.

## Library API

- **`cell_scene_cpp::loadSceneYaml(path)`**  
  Loads a scene from a YAML file and returns a `SceneConfig` (frame_id and lists of `ObjectSpec`).

- **`cell_scene_cpp::makeCollisionObject(frame_id, spec)`**  
  Builds a `moveit_msgs::msg::CollisionObject` from an `ObjectSpec` (all supported types, including mesh and URDF).

- **`cell_scene_cpp::loadMeshFromFile(path)`**  
  Loads an STL file into `shape_msgs::msg::Mesh` (optional).

- **`cell_scene_cpp::makeCollisionObjectFromMesh(frame_id, id, mesh_path, pose)`**  
  Builds a collision object from a mesh file (optional).

- **`cell_scene_cpp::makeCollisionObjectsFromUrdf(frame_id, urdf_path, base_pose, object_id_prefix, link_name)`**  
  Builds one or more collision objects from a URDF file (optional; empty `link_name` uses first link with collision or all such links).

Link your node against the `cell_scene_core` library and depend on `cell_scene_cpp` (and its ROS 2 / MoveIt dependencies) in `package.xml` and `CMakeLists.txt`.

## Tests

Run the unit tests:

```bash
colcon test --packages-select cell_scene_cpp
```

Or run the test executable directly after building:

```bash
./build/cell_scene_cpp/test_cell_scene
```

Tests cover YAML loading (all types), collision object factory (primitives, mesh, URDF), mesh loader (ASCII/binary STL), and URDF collision extraction.

## Doxygen

To build the API documentation:

```bash
cd /path/to/cell_scene_cpp
doxygen Doxyfile
```

Open `doc/html/index.html` in a browser. The code uses Doxygen comments in the headers; see `include/cell_scene_cpp/*.hpp` and `Doxyfile`.

## C++17

This package is built with **C++17** (`CMAKE_CXX_STANDARD 17`). The code uses `std::optional`, and the API is written to be C++17-compatible.

## License

See `package.xml` for license and maintainer information.
