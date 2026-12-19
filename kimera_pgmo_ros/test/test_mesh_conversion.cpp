#include <gtest/gtest.h>

#include "kimera_pgmo/pgmo_mesh.h"
#include "kimera_pgmo_ros/conversion/mesh.h"

namespace kimera_pgmo {

TEST(MeshConversion, RoundTripCorrect) {
  PgmoMesh source;
  source.properties = {false, true, false, false};
  source.vertices.resize(2);
  source.vertices[0].pos = traits::Pos(1, 2, 3);
  source.vertices[1].pos = traits::Pos(4, 5, 6);
  source.vertices[0].traits.stamp = 12;
  source.vertices[1].traits.stamp = 34;

  const auto msg = conversions::toMsg(0, source, source.faces);
  ASSERT_EQ(msg->vertices.data.size(), 2u);
  EXPECT_TRUE(msg->vertices.has_stamp);
  EXPECT_FALSE(msg->vertices.has_color);

  PgmoMesh target;
  target.properties.has_stamp = true;
  target.vertices.resize(2);
  target.vertices[0].traits.color = {1, 2, 3, 4};
  conversions::fillFromMsg(*msg, target, target.faces);
  EXPECT_EQ(target.vertices[0].pos, source.vertices[0].pos);
  EXPECT_EQ(target.vertices[1].traits.stamp, 34u);
  EXPECT_EQ(target.vertices[0].traits.color, (traits::Color{1, 2, 3, 4}));
}

}  // namespace kimera_pgmo
