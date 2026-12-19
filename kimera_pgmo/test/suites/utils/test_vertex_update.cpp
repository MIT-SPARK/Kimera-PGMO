/**
 * @file   test_delta_compression.cpp
 * @brief  Unit-tests for DeltaCompression
 * @author Yun Chang
 * @author Nathan Hughes
 */

#include <gtest/gtest.h>

#include "kimera_pgmo/utils/vertex_update.h"

namespace kimera_pgmo {

TEST(VertexUpdate, DefaultUpdateCorrect) {
  const auto make_traits = [](traits::Timestamp first, traits::Timestamp last) {
    return traits::VertexData{{1, 2, 3, 4}, last, 0, first};
  };

  const traits::VertexProperties properties{true, true, false, true};
  const auto output = DefaultVertexUpdate::outputProperties(properties);
  EXPECT_EQ(output, properties);

  traits::Pos pos;
  traits::VertexData traits;
  DefaultVertexUpdate{}(
      0, traits::Pos(1, 2, 3), make_traits(1, 2), properties, pos, traits);
  EXPECT_EQ(traits.first_seen_stamp, 1u);
  EXPECT_EQ(traits.stamp, 2u);

  DefaultVertexUpdate{}(
      0, traits::Pos(1, 2, 3), make_traits(3, 4), properties, pos, traits);
  EXPECT_EQ(traits.first_seen_stamp, 1u);
  EXPECT_EQ(traits.stamp, 4u);

  DefaultVertexUpdate{}(
      0, traits::Pos(1, 2, 3), make_traits(0, 3), properties, pos, traits);
  EXPECT_EQ(traits.first_seen_stamp, 0u);
  EXPECT_EQ(traits.stamp, 4u);
}

}  // namespace kimera_pgmo
