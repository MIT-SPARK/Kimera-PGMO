#include <gtest/gtest.h>
#include <kimera_pgmo/mesh_delta.h>
#include <kimera_pgmo_ros/conversion/mesh_delta.h>

#include <stdexcept>

namespace kimera_pgmo {
namespace {

TEST(MeshDeltaConversion, RejectMalformedArrays) {
  kimera_pgmo_msgs::msg::MeshDelta msg;
  msg.previous_indices.push_back(0);
  EXPECT_THROW(conversions::from_ros(msg), std::invalid_argument);

  msg.previous_indices.clear();
  msg.num_archived_vertices = 1;
  EXPECT_THROW(conversions::from_ros(msg), std::invalid_argument);
}

}  // namespace

TEST(MeshDeltaConversion, UniformPropertiesRoundTripAndRejectMixedFlags) {
  const traits::VertexProperties properties{true, true, false, false};
  MeshDelta delta({}, properties);
  traits::VertexData data;
  data.color = {255, 0, 127, 255};
  data.stamp = 456;
  delta.addVertex(traits::Pos(1, 2, 3), data);
  delta.addVertex(traits::Pos(4, 5, 6), data);
  kimera_pgmo_msgs::msg::MeshDelta msg;
  conversions::to_ros(delta, msg);
  ASSERT_EQ(msg.vertex_updates.size(), 2u);
  const auto restored = conversions::from_ros(msg);
  EXPECT_EQ(restored->vertex_properties(), properties);
  ASSERT_EQ(restored->getNumVertices(), 2u);
  EXPECT_EQ(restored->getVertex(1).pos, traits::Pos(4, 5, 6));
  EXPECT_EQ(restored->getVertex(1).traits.stamp, 456u);
  EXPECT_EQ(restored->getVertex(1).traits.color, data.color);
  msg.vertex_updates.back().has_label = true;
  EXPECT_THROW(conversions::from_ros(msg), std::invalid_argument);
}

}  // namespace kimera_pgmo
