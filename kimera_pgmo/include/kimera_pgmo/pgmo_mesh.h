/**
 * @file   test_mesh_io.cpp
 * @brief  Test reading and writing from PLY files
 * @author Yun Chang
 */

#include "kimera_pgmo/mesh_types.h"

namespace kimera_pgmo {

struct PgmoMesh {
  traits::VertexProperties properties;
  std::vector<traits::Vertex> vertices;
  std::vector<traits::Face> faces;
};

size_t pgmoNumVertices(const PgmoMesh& mesh);
traits::Pos pgmoGetVertex(const PgmoMesh& mesh,
                          size_t i,
                          traits::VertexData* traits = nullptr);
traits::VertexProperties pgmoGetVertexProperties(const PgmoMesh& mesh);
void pgmoResizeVertices(PgmoMesh& mesh, size_t size);
void pgmoSetVertex(PgmoMesh& mesh,
                   size_t i,
                   const traits::Pos& pos,
                   const traits::VertexData* traits,
                   const traits::VertexProperties& fields);

size_t pgmoNumFaces(const PgmoMesh& faces);
traits::Face pgmoGetFace(const PgmoMesh& faces, size_t i);
void pgmoResizeFaces(PgmoMesh& faces, size_t size);
void pgmoSetFace(PgmoMesh& faces, size_t i, const traits::Face& face);

}  // namespace kimera_pgmo
