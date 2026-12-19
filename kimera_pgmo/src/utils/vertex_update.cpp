/**
 * @file   vertex_update.cpp
 * @brief  Implementations of vertex info merging
 * @author Nathan Hughes
 */
#include "kimera_pgmo/utils/vertex_update.h"

namespace kimera_pgmo {

using traits::VertexProperties;

VertexProperties DefaultVertexUpdate::outputProperties(VertexProperties input) {
  input.has_stamp = true;
  input.has_first_seen_stamp = true;
  return input;
}

void DefaultVertexUpdate::operator()(uint64_t stamp,
                                     const traits::Pos& pos,
                                     const traits::VertexData& traits,
                                     const traits::VertexProperties& props,
                                     traits::Pos& target_pos,
                                     traits::VertexData& target) const {
  target_pos = pos;
  const auto latest_stamp = props.has_stamp ? traits.stamp : stamp;
  target.stamp = std::max(target.stamp, latest_stamp);
  const auto first_stamp = props.has_first_seen_stamp ? traits.first_seen_stamp : stamp;
  target.first_seen_stamp = std::min(target.first_seen_stamp, first_stamp);

  if (props.has_color) {
    target.color = traits.color;
  }

  if (props.has_label) {
    target.label = traits.label;
  }
}

}  // namespace kimera_pgmo
