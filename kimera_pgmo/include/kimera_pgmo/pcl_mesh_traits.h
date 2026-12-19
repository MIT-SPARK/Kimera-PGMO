/**
 * @file   pcl_mesh_traits.
 * @brief  trait defintions for pcl::PolygonMesh
 * @author Yun Chang
 * @author Nathan Hughes
 */
#pragma once
#include <pcl/Vertices.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <type_traits>

#include "kimera_pgmo/mesh_traits.h"  // IWYU pragma: keep
#include "kimera_pgmo/mesh_types.h"

namespace pcl {

using PgmoPos = kimera_pgmo::traits::Pos;
using PgmoData = kimera_pgmo::traits::VertexData;
using PgmoProps = kimera_pgmo::traits::VertexProperties;
using PgmoFace = kimera_pgmo::traits::Face;

size_t pgmoNumFaces(const std::vector<Vertices>& faces);
PgmoFace pgmoGetFace(const std::vector<Vertices>& faces, size_t i);
void pgmoResizeFaces(std::vector<Vertices>& faces, size_t size);
void pgmoSetFace(std::vector<Vertices>& faces, size_t i, const PgmoFace& face);

template <typename T>
size_t pgmoNumVertices(const PointCloud<T>& cloud) {
  return cloud.size();
}

template <typename T>
void pgmoResizeVertices(PointCloud<T>& cloud, size_t size) {
  cloud.resize(size);
}

template <typename T>
PgmoProps pgmoGetVertexProperties(const PointCloud<T>& /* cloud */) {
  return {traits::has_color_v<T>, false, traits::has_label_v<T>, false};
}

template <typename T>
PgmoPos pgmoGetVertex(const PointCloud<T>& cloud, size_t i, PgmoData* data) {
  const auto& p = cloud.at(i);
  if (data) {
    if constexpr (traits::has_color_v<T>) {
      data->color = {p.r, p.g, p.b, p.a};
    }

    if constexpr (traits::has_label_v<T>) {
      data->label = p.label;
    }
  }

  return {p.x, p.y, p.z};
}

template <typename T>
void pgmoSetVertex(PointCloud<T>& cloud,
                   size_t i,
                   const PgmoPos& pos,
                   const PgmoData* data,
                   const PgmoProps& fields) {
  auto& p = cloud.at(i);
  p.x = pos.x();
  p.y = pos.y();
  p.z = pos.z();
  if (!data) {
    return;
  }

  if constexpr (traits::has_color_v<T>) {
    if (fields.has_color) {
      p.r = data->color[0];
      p.g = data->color[1];
      p.b = data->color[2];
      p.a = data->color[3];
    }
  }

  if constexpr (traits::has_label_v<T>) {
    if (fields.has_label) {
      p.label = data->label;
    }
  }
}

}  // namespace pcl

namespace kimera_pgmo {

template <typename T>
struct StampedCloud {
  StampedCloud(pcl::PointCloud<T>& points, std::vector<uint64_t>& stamps)
      : points(points), stamps(stamps) {}

  pcl::PointCloud<T>& points;
  std::vector<uint64_t>& stamps;
};

template <typename T>
struct ConstStampedCloud {
  ConstStampedCloud(const pcl::PointCloud<T>& points,
                    const std::vector<uint64_t>& stamps)
      : points(points), stamps(stamps) {}

  const pcl::PointCloud<T>& points;
  const std::vector<uint64_t>& stamps;
};

template <typename T>
size_t pgmoNumVertices(const StampedCloud<T>& cloud) {
  return cloud.points.size();
}

template <typename T>
size_t pgmoNumVertices(const ConstStampedCloud<T>& cloud) {
  return cloud.points.size();
}

template <typename T>
void pgmoResizeVertices(StampedCloud<T>& cloud, size_t size) {
  cloud.points.resize(size);
  cloud.stamps.resize(size);
}

template <typename T>
traits::VertexProperties pgmoGetVertexProperties(const StampedCloud<T>& cloud) {
  auto traits = pgmoGetVertexProperties(cloud.points);
  traits.has_stamp = true;
  return traits;
}

template <typename T>
traits::VertexProperties pgmoGetVertexProperties(const ConstStampedCloud<T>& cloud) {
  auto traits = pgmoGetVertexProperties(cloud.points);
  traits.has_stamp = true;
  return traits;
}

template <typename T>
traits::Pos pgmoGetVertex(const ConstStampedCloud<T>& cloud,
                          size_t i,
                          traits::VertexData* traits) {
  if (traits) {
    traits->stamp = cloud.stamps.at(i);
  }

  return pgmoGetVertex(cloud.points, i, traits);
}

template <typename T>
void pgmoSetVertex(StampedCloud<T>& cloud,
                   size_t i,
                   const traits::Pos& pos,
                   const traits::VertexData* traits,
                   const traits::VertexProperties& fields) {
  pgmoSetVertex(cloud.points, i, pos, traits, fields);
  if (traits and fields.has_stamp) {
    cloud.stamps.at(i) = traits->stamp;
  }
}

template <typename T>
uint64_t pgmoGetVertexStamp(const ConstStampedCloud<T>& cloud, size_t i) {
  return cloud.stamps.at(i);
}

template <typename T>
traits::Pos pgmoGetVertex(const StampedCloud<T>& cloud,
                          size_t i,
                          traits::VertexData* data) {
  return pgmoGetVertex(ConstStampedCloud<T>(cloud.points, cloud.stamps), i, data);
}

template <typename T>
uint64_t pgmoGetVertexStamp(const StampedCloud<T>& cloud, size_t i) {
  return cloud.stamps.at(i);
}

}  // namespace kimera_pgmo
