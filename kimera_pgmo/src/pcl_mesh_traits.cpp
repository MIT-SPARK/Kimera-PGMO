#include "kimera_pgmo/pcl_mesh_traits.h"

namespace pcl {

size_t pgmoNumFaces(const std::vector<pcl::Vertices>& faces) { return faces.size(); }

PgmoFace pgmoGetFace(const std::vector<pcl::Vertices>& faces, size_t i) {
  const auto& tri = faces.at(i);
  return {static_cast<size_t>(tri.vertices.at(0)),
          static_cast<size_t>(tri.vertices.at(1)),
          static_cast<size_t>(tri.vertices.at(2))};
}

void pgmoResizeFaces(std::vector<pcl::Vertices>& faces, size_t size) {
  faces.resize(size);
}

void pgmoSetFace(std::vector<pcl::Vertices>& faces, size_t i, const PgmoFace& face) {
  auto& tri = faces.at(i);
  tri.vertices.clear();
  tri.vertices.push_back(face[0]);
  tri.vertices.push_back(face[1]);
  tri.vertices.push_back(face[2]);
}

}  // namespace pcl
