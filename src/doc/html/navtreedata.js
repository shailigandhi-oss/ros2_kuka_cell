/*
 @licstart  The following is the entire license notice for the JavaScript code in this file.

 The MIT License (MIT)

 Copyright (C) 1997-2020 by Dimitri van Heesch

 Permission is hereby granted, free of charge, to any person obtaining a copy of this software
 and associated documentation files (the "Software"), to deal in the Software without restriction,
 including without limitation the rights to use, copy, modify, merge, publish, distribute,
 sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
 furnished to do so, subject to the following conditions:

 The above copyright notice and this permission notice shall be included in all copies or
 substantial portions of the Software.

 THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING
 BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
 DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

 @licend  The above is the entire license notice for the JavaScript code in this file
*/
var NAVTREE =
[
  [ "Cell Workspace", "index.html", [
    [ "cell_ops_cpp", "index.html", [
      [ "Introduction", "index.html#intro", null ],
      [ "Architecture", "index.html#arch", null ],
      [ "Usage", "index.html#usage", null ],
      [ "Key Files", "index.html#files", null ],
      [ "Dependencies", "index.html#deps", null ]
    ] ],
    [ "cell_ops_cpp", "md_cell_ops_cpp_README.html", [
      [ "Table of Contents", "md_cell_ops_cpp_README.html#autotoc_md2", null ],
      [ "Overview", "md_cell_ops_cpp_README.html#autotoc_md4", null ],
      [ "Features", "md_cell_ops_cpp_README.html#autotoc_md6", null ],
      [ "Dependencies", "md_cell_ops_cpp_README.html#autotoc_md8", null ],
      [ "Build", "md_cell_ops_cpp_README.html#autotoc_md10", null ],
      [ "Configuration", "md_cell_ops_cpp_README.html#autotoc_md12", [
        [ "Top-level", "md_cell_ops_cpp_README.html#autotoc_md13", null ],
        [ "<tt>named_poses</tt>", "md_cell_ops_cpp_README.html#autotoc_md14", null ],
        [ "<tt>ptp</tt>", "md_cell_ops_cpp_README.html#autotoc_md15", null ],
        [ "<tt>pick_place</tt>", "md_cell_ops_cpp_README.html#autotoc_md16", null ],
        [ "<tt>gripper</tt>", "md_cell_ops_cpp_README.html#autotoc_md17", null ]
      ] ],
      [ "Running", "md_cell_ops_cpp_README.html#autotoc_md19", null ],
      [ "Architecture", "md_cell_ops_cpp_README.html#autotoc_md21", null ],
      [ "API Documentation", "md_cell_ops_cpp_README.html#autotoc_md23", null ],
      [ "Troubleshooting", "md_cell_ops_cpp_README.html#autotoc_md25", null ],
      [ "License", "md_cell_ops_cpp_README.html#autotoc_md27", null ]
    ] ],
    [ "cell_description", "md_cell_description_README.html", [
      [ "Table of Contents", "md_cell_description_README.html#autotoc_md30", null ],
      [ "What You Need to Know (ROS / URDF Basics)", "md_cell_description_README.html#autotoc_md32", null ],
      [ "Prerequisites", "md_cell_description_README.html#autotoc_md34", null ],
      [ "Building the Workspace", "md_cell_description_README.html#autotoc_md36", null ],
      [ "Usage", "md_cell_description_README.html#autotoc_md38", [
        [ "How the description is built", "md_cell_description_README.html#autotoc_md39", null ],
        [ "What this package provides", "md_cell_description_README.html#autotoc_md40", null ]
      ] ],
      [ "Package Layout", "md_cell_description_README.html#autotoc_md42", null ],
      [ "How to Add More Robots", "md_cell_description_README.html#autotoc_md44", [
        [ "1. Add a new robot xacro", "md_cell_description_README.html#autotoc_md45", null ],
        [ "2. Register the robot in the cell", "md_cell_description_README.html#autotoc_md46", null ],
        [ "3. ros2_control for the new robot", "md_cell_description_README.html#autotoc_md47", null ],
        [ "4. Use the new robot from launch", "md_cell_description_README.html#autotoc_md48", null ]
      ] ],
      [ "How to Add More End Effectors", "md_cell_description_README.html#autotoc_md50", [
        [ "1. Add a new end effector xacro", "md_cell_description_README.html#autotoc_md51", null ],
        [ "2. Register the end effector in the cell", "md_cell_description_README.html#autotoc_md52", null ],
        [ "3. Add the end effector joints to ros2_control", "md_cell_description_README.html#autotoc_md53", null ],
        [ "4. Use the new end effector from launch", "md_cell_description_README.html#autotoc_md54", null ]
      ] ],
      [ "Configuration Files Reference", "md_cell_description_README.html#autotoc_md56", null ],
      [ "Documentation (Doxygen)", "md_cell_description_README.html#autotoc_md58", null ],
      [ "Summary", "md_cell_description_README.html#autotoc_md60", null ]
    ] ],
    [ "cell_moveit_config", "md_cell_moveit_config_README.html", [
      [ "Table of Contents", "md_cell_moveit_config_README.html#autotoc_md63", null ],
      [ "What You Need to Know (ROS / MoveIt Basics)", "md_cell_moveit_config_README.html#autotoc_md65", null ],
      [ "Prerequisites", "md_cell_moveit_config_README.html#autotoc_md67", null ],
      [ "Building the Workspace", "md_cell_moveit_config_README.html#autotoc_md69", null ],
      [ "Usage", "md_cell_moveit_config_README.html#autotoc_md71", [
        [ "Start the cell with MoveIt and RViz", "md_cell_moveit_config_README.html#autotoc_md72", null ],
        [ "Use a different robot or end effector", "md_cell_moveit_config_README.html#autotoc_md73", null ],
        [ "What you should see", "md_cell_moveit_config_README.html#autotoc_md74", null ]
      ] ],
      [ "Package Layout", "md_cell_moveit_config_README.html#autotoc_md76", null ],
      [ "How to Add More Robots", "md_cell_moveit_config_README.html#autotoc_md78", [
        [ "1. Add a new SRDF xacro for the arm", "md_cell_moveit_config_README.html#autotoc_md79", null ],
        [ "2. Register the robot in the cell SRDF", "md_cell_moveit_config_README.html#autotoc_md80", null ],
        [ "3. Add kinematics and (optional) joint limits", "md_cell_moveit_config_README.html#autotoc_md81", null ],
        [ "4. Wire the new robot in the launch file", "md_cell_moveit_config_README.html#autotoc_md82", null ]
      ] ],
      [ "How to Add More End Effectors", "md_cell_moveit_config_README.html#autotoc_md84", [
        [ "1. Add a new SRDF xacro for the end effector", "md_cell_moveit_config_README.html#autotoc_md85", null ],
        [ "2. Register the end effector in the cell SRDF", "md_cell_moveit_config_README.html#autotoc_md86", null ],
        [ "3. Add controller config for the new end effector", "md_cell_moveit_config_README.html#autotoc_md87", null ],
        [ "4. Ensure URDF and launch support the new EE", "md_cell_moveit_config_README.html#autotoc_md88", null ]
      ] ],
      [ "Configuration Files Reference", "md_cell_moveit_config_README.html#autotoc_md90", null ],
      [ "Documentation (Doxygen)", "md_cell_moveit_config_README.html#autotoc_md92", null ],
      [ "Summary", "md_cell_moveit_config_README.html#autotoc_md94", null ]
    ] ],
    [ "cell_scene_cpp", "md_cell_scene_cpp_README.html", [
      [ "Features", "md_cell_scene_cpp_README.html#autotoc_md96", null ],
      [ "Requirements", "md_cell_scene_cpp_README.html#autotoc_md97", null ],
      [ "Build", "md_cell_scene_cpp_README.html#autotoc_md98", null ],
      [ "Usage", "md_cell_scene_cpp_README.html#autotoc_md99", [
        [ "Scene loader node", "md_cell_scene_cpp_README.html#autotoc_md100", null ],
        [ "YAML scene format", "md_cell_scene_cpp_README.html#autotoc_md101", null ]
      ] ],
      [ "Library API", "md_cell_scene_cpp_README.html#autotoc_md102", null ],
      [ "Tests", "md_cell_scene_cpp_README.html#autotoc_md103", null ],
      [ "Doxygen", "md_cell_scene_cpp_README.html#autotoc_md104", null ],
      [ "C++17", "md_cell_scene_cpp_README.html#autotoc_md105", null ],
      [ "License", "md_cell_scene_cpp_README.html#autotoc_md106", null ]
    ] ],
    [ "cell_bringup", "md_cell_bringup_README.html", [
      [ "Table of Contents", "md_cell_bringup_README.html#autotoc_md109", null ],
      [ "New to ROS? Start Here", "md_cell_bringup_README.html#autotoc_md111", [
        [ "What is ROS 2?", "md_cell_bringup_README.html#autotoc_md112", null ],
        [ "Key terms", "md_cell_bringup_README.html#autotoc_md113", null ],
        [ "What you will do", "md_cell_bringup_README.html#autotoc_md114", null ]
      ] ],
      [ "What This Package Does", "md_cell_bringup_README.html#autotoc_md116", null ],
      [ "Prerequisites", "md_cell_bringup_README.html#autotoc_md118", null ],
      [ "Quick Start", "md_cell_bringup_README.html#autotoc_md120", [
        [ "1. Build the workspace", "md_cell_bringup_README.html#autotoc_md121", null ],
        [ "2. Source the workspace", "md_cell_bringup_README.html#autotoc_md122", null ],
        [ "3. Launch the cell", "md_cell_bringup_README.html#autotoc_md123", null ]
      ] ],
      [ "Launch Files", "md_cell_bringup_README.html#autotoc_md125", [
        [ "Launch arguments", "md_cell_bringup_README.html#autotoc_md126", null ]
      ] ],
      [ "Usage Examples", "md_cell_bringup_README.html#autotoc_md128", [
        [ "Use default robot and end effector", "md_cell_bringup_README.html#autotoc_md129", null ],
        [ "Use a different robot or end effector (if already supported)", "md_cell_bringup_README.html#autotoc_md130", null ],
        [ "Control-only bringup (no MoveIt/RViz)", "md_cell_bringup_README.html#autotoc_md131", null ],
        [ "Full bringup with custom scene and task config", "md_cell_bringup_README.html#autotoc_md132", null ],
        [ "Example Pick Place task for Kuka with robotiq gripper", "md_cell_bringup_README.html#autotoc_md133", null ]
      ] ],
      [ "Package Layout", "md_cell_bringup_README.html#autotoc_md135", null ],
      [ "How to Add More Robots", "md_cell_bringup_README.html#autotoc_md137", [
        [ "1. Add the robot in <tt>cell_description</tt>", "md_cell_bringup_README.html#autotoc_md138", null ],
        [ "2. Add MoveIt config in <tt>cell_moveit_config</tt>", "md_cell_bringup_README.html#autotoc_md139", null ],
        [ "3. Add controller config in <strong>cell_bringup</strong> (if joint names differ)", "md_cell_bringup_README.html#autotoc_md140", null ],
        [ "4. Wire kinematics in <strong>cell_bringup</strong> launch file", "md_cell_bringup_README.html#autotoc_md141", null ]
      ] ],
      [ "How to Add More End Effectors", "md_cell_bringup_README.html#autotoc_md143", [
        [ "1. Add the end effector in <tt>cell_description</tt>", "md_cell_bringup_README.html#autotoc_md144", null ],
        [ "2. Add MoveIt config in <tt>cell_moveit_config</tt>", "md_cell_bringup_README.html#autotoc_md145", null ],
        [ "3. Add ROS 2 control in <strong>cell_description</strong>", "md_cell_bringup_README.html#autotoc_md146", null ],
        [ "4. Add controller config in <strong>cell_bringup</strong>", "md_cell_bringup_README.html#autotoc_md147", null ]
      ] ],
      [ "Configuration Reference", "md_cell_bringup_README.html#autotoc_md149", null ],
      [ "Documentation", "md_cell_bringup_README.html#autotoc_md151", null ],
      [ "Troubleshooting", "md_cell_bringup_README.html#autotoc_md153", [
        [ "“Package 'cell_bringup' not found”", "md_cell_bringup_README.html#autotoc_md154", null ],
        [ "“Package 'cell_description' not found” (or cell_moveit_config, etc.)", "md_cell_bringup_README.html#autotoc_md155", null ],
        [ "RViz shows no robot / wrong model", "md_cell_bringup_README.html#autotoc_md156", null ],
        [ "Controllers don’t load / spawner errors", "md_cell_bringup_README.html#autotoc_md157", null ],
        [ "MoveIt doesn’t plan or can’t find kinematics", "md_cell_bringup_README.html#autotoc_md158", null ]
      ] ],
      [ "Summary", "md_cell_bringup_README.html#autotoc_md160", null ]
    ] ],
    [ "Namespaces", "namespaces.html", [
      [ "Namespace List", "namespaces.html", "namespaces_dup" ],
      [ "Namespace Members", "namespacemembers.html", [
        [ "All", "namespacemembers.html", null ],
        [ "Functions", "namespacemembers_func.html", null ],
        [ "Enumerations", "namespacemembers_enum.html", null ]
      ] ]
    ] ],
    [ "Classes", "annotated.html", [
      [ "Class List", "annotated.html", "annotated_dup" ],
      [ "Class Index", "classes.html", null ],
      [ "Class Hierarchy", "hierarchy.html", "hierarchy" ],
      [ "Class Members", "functions.html", [
        [ "All", "functions.html", null ],
        [ "Functions", "functions_func.html", null ],
        [ "Variables", "functions_vars.html", null ],
        [ "Typedefs", "functions_type.html", null ]
      ] ]
    ] ],
    [ "Files", "files.html", [
      [ "File List", "files.html", "files_dup" ],
      [ "File Members", "globals.html", [
        [ "All", "globals.html", null ],
        [ "Functions", "globals_func.html", null ],
        [ "Variables", "globals_vars.html", null ]
      ] ]
    ] ]
  ] ]
];

var NAVTREEINDEX =
[
"annotated.html",
"namespacecell__scene__cpp.html#a81bde3255d8060edd3d69adca0a951bdaddec32fe897072b48368b1abe03de2aa"
];

var SYNCONMSG = 'click to disable panel synchronisation';
var SYNCOFFMSG = 'click to enable panel synchronisation';