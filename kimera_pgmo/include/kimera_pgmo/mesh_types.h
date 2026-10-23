/**
 * @file   mesh_types.h
 * @brief  Convenient typedefs for mesh traits
 * @author Yun Chang
 * @author Nathan Hughes
 */
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

namespace kimera_pgmo {
namespace traits {

using Color = std::array<uint8_t, 4>;  // RGBA
using Face = std::array<size_t, 3>;
using Pos = Eigen::Vector3f;
using Timestamp = uint64_t;
using Label = uint32_t;

/**
 * @brief Fields available for every vertex in a collection, including empty ones
 */
struct VertexProperties {
  bool has_color = false;
  bool has_stamp = false;
  bool has_label = false;
  bool has_first_seen_stamp = false;

  VertexProperties& operator&=(const VertexProperties& other);
};

bool operator==(const VertexProperties& lhs, const VertexProperties& rhs);
bool operator!=(const VertexProperties& lhs, const VertexProperties& rhs);

//! Optional vertex values; availability is defined by the containing mesh.
struct VertexData {
  Color color = {0, 0, 0, 0};
  Timestamp stamp = 0;
  Label label = 0;
  Timestamp first_seen_stamp = std::numeric_limits<Timestamp>::max();
};

bool operator==(const VertexData& lhs, const VertexData& rhs);

//! Fully attributed storage; a VertexView can restrict the available fields.
struct Vertex {
  traits::Pos pos = traits::Pos::Zero();
  traits::VertexData traits;
};

//! A view of vertices with instance-dependent attribute availability.
struct VertexView {
  std::vector<Vertex>& vertices;
  VertexProperties properties;
};

struct ConstVertexView {
  const std::vector<Vertex>& vertices;
  VertexProperties properties;
};

VertexProperties operator&(VertexProperties lhs, const VertexProperties& rhs);

}  // namespace traits

using IndexMapping = std::unordered_map<size_t, size_t>;

}  // namespace kimera_pgmo
