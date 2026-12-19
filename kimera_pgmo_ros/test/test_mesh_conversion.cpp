#include <gtest/gtest.h>

#include "kimera_pgmo_ros/conversion/mesh.h"

namespace kimera_pgmo {

TEST(MeshConversion, SharedPropertiesAndPartialWrites) {
  std::vector<traits::Vertex> source(2);
  source[0].pos = traits::Pos(1, 2, 3);
  source[1].pos = traits::Pos(4, 5, 6);
  source[0].traits.stamp = 12;
  source[1].traits.stamp = 34;
  const traits::ConstVertexView view{source, {false, true, false, false}};
  std::vector<traits::Face> faces;
  const auto msg = conversions::toMsg(0, view, faces);
  ASSERT_EQ(msg->vertices.data.size(), 2u);
  EXPECT_TRUE(msg->vertices.has_stamp);
  EXPECT_FALSE(msg->vertices.has_color);

  std::vector<traits::Vertex> target(2);
  target[0].traits.color = {1, 2, 3, 4};
  conversions::fillFromMsg(*msg, target, faces);
  EXPECT_EQ(target[0].pos, source[0].pos);
  EXPECT_EQ(target[1].traits.stamp, 34u);
  EXPECT_EQ(target[0].traits.color, (traits::Color{1, 2, 3, 4}));

  msg->vertices.data[0].pos.x = 999;
  msg->vertices.has_color = true;
  EXPECT_THROW(conversions::fillFromMsg(*msg, target, faces), std::invalid_argument);
  EXPECT_EQ(target[0].pos, source[0].pos);
}

}  // namespace kimera_pgmo
