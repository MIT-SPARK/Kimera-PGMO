/**
 * @file   test_mesh_io.cpp
 * @brief  Test reading and writing from PLY files
 * @author Yun Chang
 */

#include "kimera_pgmo/pgmo_mesh.h"

#include "kimera_pgmo/mesh_traits.h"

namespace kimera_pgmo {

size_t pgmoNumVertices(const PgmoMesh& mesh) { return mesh.vertices.size(); }

traits::Pos pgmoGetVertex(const PgmoMesh& mesh, size_t i, traits::VertexData* traits) {
  const auto& v = mesh.vertices.at(i);
  if (traits) {
    if (mesh.properties.has_color) {
      traits->color = v.traits.color;
    }

    if (mesh.properties.has_stamp) {
      traits->stamp = v.traits.stamp;
    }

    if (mesh.properties.has_label) {
      traits->label = v.traits.label;
    }

    if (mesh.properties.has_first_seen_stamp) {
      traits->first_seen_stamp = v.traits.first_seen_stamp;
    }
  }

  return v.pos;
}

traits::VertexProperties pgmoGetVertexProperties(const PgmoMesh& mesh) {
  return mesh.properties;
}

void pgmoResizeVertices(PgmoMesh& mesh, size_t size) { mesh.vertices.resize(size); }

void pgmoSetVertex(PgmoMesh& mesh,
                   size_t i,
                   const traits::Pos& pos,
                   const traits::VertexData* traits,
                   const traits::VertexProperties& fields) {
  ::kimera_pgmo::pgmoSetVertex(mesh.vertices, i, pos, traits, fields);
}

size_t pgmoNumFaces(const PgmoMesh& mesh) { return mesh.faces.size(); }

traits::Face pgmoGetFace(const PgmoMesh& mesh, size_t i) { return mesh.faces.at(i); }

void pgmoResizeFaces(PgmoMesh& mesh, size_t size) { mesh.faces.resize(size); }

void pgmoSetFace(PgmoMesh& mesh, size_t i, const traits::Face& face) {
  mesh.faces.at(i) = face;
}

}  // namespace kimera_pgmo
