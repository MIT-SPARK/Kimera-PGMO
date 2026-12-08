/**
 * @file   vertex_update.h
 * @brief  Implementations of vertex info merging
 * @author Nathan Hughes
 */
#pragma once

#include <cstdint>

#include "kimera_pgmo/mesh_types.h"

namespace kimera_pgmo {

struct DefaultVertexUpdate {
  static traits::VertexProperties outputProperties(traits::VertexProperties input);

  void operator()(uint64_t timestamp_ns,
                  const traits::Pos& pos,
                  const traits::VertexData& traits,
                  const traits::VertexProperties& properties,
                  traits::Pos& target_pos,
                  traits::VertexData& target_traits) const;
};

}  // namespace kimera_pgmo
