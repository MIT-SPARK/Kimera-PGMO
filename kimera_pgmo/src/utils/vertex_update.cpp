/**
 * @file   vertex_update.cpp
 * @brief  Implementations of vertex info merging
 * @author Nathan Hughes
 */
#include "kimera_pgmo/utils/vertex_update.h"

namespace kimera_pgmo {

traits::VertexProperties DefaultVertexUpdate::outputProperties(
    traits::VertexProperties input) {
  input.has_stamp = true;
  input.has_first_seen_stamp = true;
  return input;
}

void DefaultVertexUpdate::operator()(uint64_t timestamp_ns,
                                     const traits::Pos& pos,
                                     const traits::VertexData& traits,
                                     const traits::VertexProperties& properties,
                                     traits::Pos& target_pos,
                                     traits::VertexData& target_traits) const {
  target_pos = pos;
  target_traits.stamp =
      std::max(target_traits.stamp, properties.has_stamp ? traits.stamp : timestamp_ns);
  target_traits.first_seen_stamp = std::min(
      target_traits.first_seen_stamp,
      properties.has_first_seen_stamp ? traits.first_seen_stamp : timestamp_ns);

  if (properties.has_color) {
    target_traits.color = traits.color;
  }

  if (properties.has_label) {
    target_traits.label = traits.label;
  }
}

}  // namespace kimera_pgmo
