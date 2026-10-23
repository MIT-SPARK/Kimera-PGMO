#pragma once

#include <kimera_pgmo/mesh_types.h>

#include <kimera_pgmo_msgs/msg/triangle_indices.hpp>
#include <kimera_pgmo_msgs/msg/vertex.hpp>

namespace kimera_pgmo::conversions {

void to_ros(const traits::Vertex& vertex,
            const traits::VertexProperties& properties,
            kimera_pgmo_msgs::msg::Vertex& msg);

//! Validate uniform flags before modifying a destination; empty messages have none.
traits::VertexProperties vertexProperties(
    const std::vector<kimera_pgmo_msgs::msg::Vertex>& vertices);
traits::Vertex from_ros(const kimera_pgmo_msgs::msg::Vertex& msg);

void to_ros(const traits::Face& face, kimera_pgmo_msgs::msg::TriangleIndices& msg);
traits::Face from_ros(const kimera_pgmo_msgs::msg::TriangleIndices& msg);

}  // namespace kimera_pgmo::conversions
