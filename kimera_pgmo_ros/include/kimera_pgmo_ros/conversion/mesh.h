/**
 * @file   mesh_conversion.h
 * @brief  Conversions to and from Mesh message type
 * @author Yun Chang
 */
#pragma once

#include <kimera_pgmo/mesh_traits.h>
#include <kimera_pgmo/mesh_types.h>

#include <memory>
#include <optional>
#include <string>

#include <kimera_pgmo_msgs/msg/mesh.hpp>

#include "kimera_pgmo_ros/conversion/vertices.h"

namespace kimera_pgmo::conversions {

using kimera_pgmo_msgs::msg::Mesh;
using OptHeader = std::optional<std_msgs::msg::Header>;

/**
 * @brief Convert a mesh to a pgmo mesh msg
 * @param robot_id robot id
 * @param vertices vertices (as point cloud) of the mesh
 * @param faces surfaces of mesh (as pcl::Vertices polygons)
 * @param msg output message
 * @param header optional header to use
 */
template <typename VerticesT, typename FacesT>
void fillMsg(size_t robot_id,
             const VerticesT& vertices,
             const FacesT& faces,
             Mesh& msg,
             const OptHeader& header = std::nullopt) {
  msg = kimera_pgmo_msgs::msg::Mesh();
  msg.ns = std::to_string(robot_id);
  if (header) {
    msg.header = *header;
  }

  fillMsg(vertices, msg.vertices);

  const auto num_faces = traits::num_faces(faces);
  msg.triangles.resize(num_faces);
  for (size_t i = 0; i < num_faces; i++) {
    const auto face = traits::get_face(faces, i);
    to_ros(face, msg.triangles[i]);
  }
}

template <typename VerticesT, typename FacesT>
void fillFromMsg(const Mesh& msg, VerticesT& vertices, FacesT& faces) {
  const auto num_vertices = msg.vertices.data.size();
  if (num_vertices == 0) {
    return;
  }

  fillFromMsg(msg.vertices, vertices);

  const auto num_faces = msg.triangles.size();
  traits::resize_faces(faces, num_faces);
  for (size_t i = 0; i < num_faces; ++i) {
    traits::set_face(faces, i, from_ros(msg.triangles[i]));
  }
}

template <typename MeshT>
void fillMsg(size_t robot_id,
             const MeshT& mesh,
             Mesh& msg,
             const OptHeader& header = std::nullopt) {
  fillMsg(robot_id, mesh, mesh, msg, header);
}

template <typename Vertices, typename Faces>
Mesh::UniquePtr toMsg(size_t robot_id,
                      const Vertices& vertices,
                      const Faces& faces,
                      const OptHeader& header = std::nullopt) {
  auto msg = std::make_unique<Mesh>();
  fillMsg(robot_id, vertices, faces, *msg, header);
  return msg;
}

template <typename MeshT>
Mesh::UniquePtr toMsg(size_t robot_id,
                      const MeshT& mesh,
                      const OptHeader& header = std::nullopt) {
  return toMsg(robot_id, mesh, mesh, header);
}

template <typename MeshT>
void fillFromMsg(const Mesh& msg, MeshT& mesh) {
  fillFromMsg(msg, mesh, mesh);
}

}  // namespace kimera_pgmo::conversions
