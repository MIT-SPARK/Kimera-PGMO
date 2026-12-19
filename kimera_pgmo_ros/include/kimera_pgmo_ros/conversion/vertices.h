/**
 * @file   vertices.h
 * @brief  Conversions to and from vertices message type
 * @author Nathan Hughes
 */
#pragma once

#include <kimera_pgmo/mesh_traits.h>

#include <kimera_pgmo_msgs/msg/vertices.hpp>

#include "kimera_pgmo_ros/conversion/mesh_types.h"

namespace kimera_pgmo::conversions {

traits::VertexProperties get_properties(const kimera_pgmo_msgs::msg::Vertices& msg);

void set_properties(const traits::VertexProperties& properties,
                    kimera_pgmo_msgs::msg::Vertices& msg);

template <typename VerticesT>
void fillMsg(const VerticesT& vertices, kimera_pgmo_msgs::msg::Vertices& msg) {
  const auto num_vertices = traits::num_vertices(vertices);
  if (num_vertices == 0) {
    return;
  }

  const auto properties = traits::get_vertex_properties(vertices);
  set_properties(properties, msg);

  msg.data.reserve(num_vertices);
  for (size_t i = 0; i < num_vertices; ++i) {
    traits::Vertex v;
    v.pos = traits::get_vertex(vertices, i, &v.traits);
    to_ros(v, properties, msg.data.emplace_back());
  }
}

template <typename VerticesT>
void fillFromMsg(const kimera_pgmo_msgs::msg::Vertices& msg, VerticesT& vertices) {
  const auto num_vertices = msg.data.size();
  if (num_vertices == 0) {
    return;
  }

  const auto properties = get_properties(msg);
  const auto fields = properties & traits::get_vertex_properties(vertices);
  traits::resize_vertices(vertices, num_vertices);
  for (size_t i = 0; i < num_vertices; i++) {
    const auto v = from_ros(msg.data[i]);
    traits::set_vertex(vertices, i, v.pos, &v.traits, fields);
  }
}

}  // namespace kimera_pgmo::conversions
