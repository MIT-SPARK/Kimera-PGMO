/**
 * @file   mesh_traits.cpp
 * @brief  adl-based mesh getters/setters and traits
 * @author Nathan Hughes
 */

#include "kimera_pgmo/mesh_traits.h"

namespace kimera_pgmo {

using traits::Face;
using traits::Pos;
using traits::Vertex;
using traits::VertexData;
using traits::VertexProperties;

size_t pgmoNumVertices(const std::vector<Vertex>& vertices) { return vertices.size(); }

Pos pgmoGetVertex(const std::vector<Vertex>& vertices, size_t i, VertexData* traits) {
  const auto& v = vertices.at(i);
  if (traits) {
    *traits = v.traits;
  }

  return v.pos;
}

VertexProperties pgmoGetVertexProperties(const std::vector<Vertex>&) {
  return {true, true, true, true};
}

void pgmoResizeVertices(std::vector<Vertex>& vertices, size_t size) {
  vertices.resize(size);
}

void pgmoSetVertex(std::vector<Vertex>& vertices,
                   size_t i,
                   const Pos& pos,
                   const VertexData* traits,
                   const VertexProperties& fields) {
  auto& v = vertices.at(i);
  v.pos = pos;
  if (!traits) {
    return;
  }

  if (fields.has_color) {
    v.traits.color = traits->color;
  }

  if (fields.has_stamp) {
    v.traits.stamp = traits->stamp;
  }

  if (fields.has_label) {
    v.traits.label = traits->label;
  }

  if (fields.has_first_seen_stamp) {
    v.traits.first_seen_stamp = traits->first_seen_stamp;
  }
}

size_t pgmoNumFaces(const std::vector<Face>& faces) { return faces.size(); }

Face pgmoGetFace(const std::vector<Face>& faces, size_t i) { return faces.at(i); }

void pgmoResizeFaces(std::vector<Face>& faces, size_t size) { faces.resize(size); }

void pgmoSetFace(std::vector<Face>& faces, size_t i, const Face& face) {
  faces.at(i) = face;
}

}  // namespace kimera_pgmo

namespace kimera_pgmo::traits {

size_t pgmoNumVertices(const VertexView& v) { return v.vertices.size(); }
size_t pgmoNumVertices(const ConstVertexView& v) { return v.vertices.size(); }
VertexProperties pgmoGetVertexProperties(const VertexView& v) { return v.properties; }
VertexProperties pgmoGetVertexProperties(const ConstVertexView& v) {
  return v.properties;
}
Pos pgmoGetVertex(const VertexView& v, size_t i, VertexData* data) {
  return kimera_pgmo::pgmoGetVertex(v.vertices, i, data);
}
Pos pgmoGetVertex(const ConstVertexView& v, size_t i, VertexData* data) {
  return kimera_pgmo::pgmoGetVertex(v.vertices, i, data);
}
void pgmoResizeVertices(VertexView& v, size_t size) { v.vertices.resize(size); }
void pgmoSetVertex(VertexView& v,
                   size_t i,
                   const Pos& pos,
                   const VertexData* data,
                   const VertexProperties& fields) {
  kimera_pgmo::pgmoSetVertex(v.vertices, i, pos, data, fields & v.properties);
}

}  // namespace kimera_pgmo::traits
