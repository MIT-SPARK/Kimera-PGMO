#include <gtest/gtest.h>

#include "kimera_pgmo/mesh_delta.h"
#include "kimera_pgmo/mesh_traits.h"
#include "kimera_pgmo/utils/common_functions.h"

namespace kimera_pgmo {

TEST(MeshTraits, TraitsCorrect) {
  std::vector<traits::Vertex> points;
  EXPECT_EQ(traits::num_vertices(points), 0);
  traits::resize_vertices(points, 5);
  for (uint32_t i = 0; i < 5; ++i) {
    traits::Vertex p{traits::Pos(i, i + 1, i + 2),
                     {traits::Color{static_cast<uint8_t>(i + 3),
                                    static_cast<uint8_t>(i + 4),
                                    static_cast<uint8_t>(i + 5),
                                    static_cast<uint8_t>(i + 6)},
                      i + 7,
                      i + 8,
                      i + 9}};
    traits::set_vertex(points, i, p.pos, &p.traits, {true, true, true, true});

    traits::VertexData vertex_traits;
    const auto p_result = traits::get_vertex(points, i, &vertex_traits);
    EXPECT_EQ(vertex_traits, p.traits);
    EXPECT_EQ(p_result, p.pos);
  }

  std::vector<traits::Face> faces;
  EXPECT_EQ(traits::num_faces(faces), 0);
  traits::resize_faces(faces, 5);
  traits::Face f{1, 2, 3};
  for (size_t i = 0; i < 5; ++i) {
    traits::set_face(faces, i, offsetFace(f, i));
  }

  EXPECT_EQ(traits::num_faces(faces), 5);
  for (size_t i = 0; i < 5; ++i) {
    const traits::Face expected{i + 1, i + 2, i + 3};
    EXPECT_EQ(traits::get_face(faces, i), expected);
  }
}

}  // namespace kimera_pgmo

// These adapters deliberately follow the generic header, as downstream code does.
namespace downstream {

struct CustomVertex {
  Eigen::Vector3f pos;
  uint64_t timestamp_ns;
};

size_t pgmoNumVertices(const std::vector<CustomVertex>& vertices) {
  return vertices.size();
}

kimera_pgmo::traits::VertexProperties pgmoGetVertexProperties(
    const std::vector<CustomVertex>& /* vertices */) {
  return {false, true, false, false};
}

Eigen::Vector3f pgmoGetVertex(const std::vector<CustomVertex>& vertices,
                              size_t i,
                              kimera_pgmo::traits::VertexData* data) {
  const auto& vertex = vertices.at(i);
  if (data) {
    data->stamp = vertex.timestamp_ns;
  }

  return vertex.pos;
}

uint64_t pgmoGetVertexStamp(const std::vector<CustomVertex>& vertices, size_t i) {
  return vertices.at(i).timestamp_ns;
}

void pgmoSetVertex(std::vector<CustomVertex>& vertices,
                   size_t i,
                   const Eigen::Vector3f& pos,
                   const kimera_pgmo::traits::VertexData* data,
                   const kimera_pgmo::traits::VertexProperties& fields) {
  auto& vertex = vertices.at(i);
  vertex.pos = pos;
  if (data && fields.has_stamp) {
    vertex.timestamp_ns = data->stamp;
  }
}

struct Positions {
  Eigen::Vector3f pos = Eigen::Vector3f::Ones();
};

size_t pgmoNumVertices(const Positions&) { return 1; }
Eigen::Vector3f pgmoGetVertex(const Positions& vertices,
                              size_t,
                              kimera_pgmo::traits::VertexData*) {
  return vertices.pos;
}

}  // namespace downstream

namespace kimera_pgmo {

TEST(MeshTraits, DownstreamVectorAndPartialWrites) {
  std::vector<downstream::CustomVertex> vertices;
  const traits::VertexProperties properties{false, true, false, false};
  EXPECT_EQ(traits::get_vertex_properties(vertices), properties);
  const auto empty = MeshDelta::fromMesh(vertices, std::vector<traits::Face>{});
  EXPECT_EQ(empty->vertex_properties(), properties);
  EXPECT_EQ(empty->getNumVertices(), 0u);

  vertices.push_back({{1, 2, 3}, 42});
  ASSERT_EQ(traits::num_vertices(vertices), 1u);

  traits::VertexData data;
  EXPECT_EQ(traits::get_vertex(vertices, 0, &data), Eigen::Vector3f(1, 2, 3));
  EXPECT_EQ(data.stamp, 42u);
  const auto delta = MeshDelta::fromMesh(vertices, std::vector<traits::Face>{});
  ASSERT_EQ(delta->getNumVertices(), 1u);
  EXPECT_EQ(delta->getVertex(0).pos, Eigen::Vector3f(1, 2, 3));
  EXPECT_EQ(delta->getVertex(0).traits.stamp, 42u);
  EXPECT_EQ(delta->vertex_properties(), properties);
  EXPECT_EQ(traits::get_timestamp(vertices, 0), 42u);

  traits::set_vertex(vertices, 0, Eigen::Vector3f(4, 5, 6));
  EXPECT_EQ(vertices.front().pos, Eigen::Vector3f(4, 5, 6));
  EXPECT_EQ(vertices.front().timestamp_ns, 42u);

  data.stamp = 123;
  traits::set_vertex(vertices, 0, Eigen::Vector3f::Zero(), &data, {});
  EXPECT_EQ(vertices.front().timestamp_ns, 42u);
  traits::set_vertex(vertices, 0, Eigen::Vector3f::Zero(), &data, properties);
  EXPECT_EQ(vertices.front().timestamp_ns, 123u);
  EXPECT_EQ(traits::get_vertex(downstream::Positions{}, 0), Eigen::Vector3f::Ones());
}

TEST(MeshTraits, ViewsPreserveEmptyPropertiesAndUnselectedFields) {
  std::vector<traits::Vertex> vertices;
  traits::VertexView view{vertices, {true, false, false, false}};
  EXPECT_EQ(traits::get_vertex_properties(view), view.properties);
  traits::resize_vertices(view, 1);
  vertices.front().traits.stamp = 73;
  traits::VertexData data;
  data.color = {1, 2, 3, 4};
  data.stamp = 100;
  traits::set_vertex(view, 0, Eigen::Vector3f::Ones(), &data, {true, true, true, true});
  EXPECT_EQ(vertices.front().traits.color, data.color);
  EXPECT_EQ(vertices.front().traits.stamp, 73u);
}

}  // namespace kimera_pgmo
