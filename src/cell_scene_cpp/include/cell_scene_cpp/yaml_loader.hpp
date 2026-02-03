/** \file yaml_loader.hpp
 *  \brief Load scene configuration from YAML (frame_id, collision_objects, objects).
 */

#pragma once

#include <string>
#include "cell_scene_cpp/types.hpp"

namespace cell_scene_cpp {

/** \brief Load scene configuration from a YAML file.
 *
 *  Expects top-level keys: \c frame_id (optional), \c collision_objects (list),
 *  \c objects (list). Each list element is an object with \c id, \c type, \c pose,
 *  and type-specific fields (e.g. \c size for box, \c radius for sphere,
 *  \c mesh_file for mesh, \c urdf_file for urdf).
 *
 *  \param path Path to the YAML file.
 *  \return SceneConfig with frame_id and populated collision_objects and objects.
 *  \throws std::runtime_error on parse error or missing required fields.
 */
SceneConfig loadSceneYaml(const std::string& path);
}
