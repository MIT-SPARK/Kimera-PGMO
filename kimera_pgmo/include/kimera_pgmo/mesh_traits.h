/**
 * @file   mesh_traits.h
 * @brief  adl-based mesh getters/setters and traits
 *
 * Adapters belong in the associated namespace of their container or element type.
 * pgmoGetVertexProperties describes fields available on every vertex, even when
 * the collection is empty. VertexData carries values without availability flags.
 * pgmoSetVertex writes position and the selected fields; a null VertexData pointer
 * updates position only. Other fields must remain unchanged.
 * @author Yun Chang
 * @author Nathan Hughes
 */
#pragma once

#include <type_traits>
#include <vector>

#include <Eigen/Core>

#include "kimera_pgmo/mesh_types.h"

namespace kimera_pgmo {

// Built-in adapters participate in ordinary lookup. Downstream adapters belong in
// the associated namespace of their type (also for std::vector<DownstreamType>).
size_t pgmoNumVertices(const std::vector<traits::Vertex>& vertices);

traits::Pos pgmoGetVertex(const std::vector<traits::Vertex>& vertices,
                          size_t i,
                          traits::VertexData* traits = nullptr);

traits::VertexProperties pgmoGetVertexProperties(const std::vector<traits::Vertex>& v);

void pgmoResizeVertices(std::vector<traits::Vertex>& vertices, size_t size);

void pgmoSetVertex(std::vector<traits::Vertex>& vertices,
                   size_t i,
                   const traits::Pos& pos,
                   const traits::VertexData* traits,
                   const traits::VertexProperties& fields);

size_t pgmoNumFaces(const std::vector<traits::Face>& faces);

traits::Face pgmoGetFace(const std::vector<traits::Face>& faces, size_t i);

void pgmoResizeFaces(std::vector<traits::Face>& faces, size_t size);

void pgmoSetFace(std::vector<traits::Face>& faces, size_t i, const traits::Face& face);

namespace traits {

size_t pgmoNumVertices(const VertexView& vertices);
size_t pgmoNumVertices(const ConstVertexView& vertices);
VertexProperties pgmoGetVertexProperties(const VertexView& vertices);
VertexProperties pgmoGetVertexProperties(const ConstVertexView& vertices);
Pos pgmoGetVertex(const VertexView& vertices, size_t i, VertexData* data);
Pos pgmoGetVertex(const ConstVertexView& vertices, size_t i, VertexData* data);
void pgmoResizeVertices(VertexView& vertices, size_t size);
void pgmoSetVertex(VertexView& vertices,
                   size_t i,
                   const Pos& pos,
                   const VertexData* data,
                   const VertexProperties& fields);

namespace detail {

using ::kimera_pgmo::pgmoGetVertex;
using ::kimera_pgmo::pgmoGetVertexProperties;
using ::kimera_pgmo::pgmoNumVertices;
using ::kimera_pgmo::pgmoResizeVertices;
using ::kimera_pgmo::pgmoSetVertex;

// see https://www.open-std.org/jtc1/sc22/wg21/docs/papers/2015/n4381.html

struct vertex_size_fn {
  template <typename T>
  constexpr auto operator()(const T& v) const -> decltype(pgmoNumVertices(v)) {
    return pgmoNumVertices(v);
  }
};

struct vertex_resize_fn {
  template <typename T>
  constexpr auto operator()(T& vertices, size_t size) const
      -> decltype(pgmoResizeVertices(vertices, size)) {
    return pgmoResizeVertices(vertices, size);
  }
};

struct vertex_prop_fn {
  template <typename T>
  constexpr auto operator()(const T& v) const -> decltype(pgmoGetVertexProperties(v)) {
    return pgmoGetVertexProperties(v);
  }
};

struct vertex_get_fn {
  template <typename T>
  constexpr auto operator()(const T& v, size_t i, VertexData* t) const
      -> decltype(pgmoGetVertex(v, i, t)) {
    return pgmoGetVertex(v, i, t);
  }
};

struct vertex_set_fn {
  template <typename T>
  constexpr auto operator()(T& v,
                            size_t i,
                            const Pos& p,
                            const VertexData* t,
                            const VertexProperties& fields) const
      -> decltype(pgmoSetVertex(v, i, p, t, fields)) {
    return pgmoSetVertex(v, i, p, t, fields);
  }
};

struct face_size_fn {
  template <typename T>
  constexpr auto operator()(const T& f) const -> decltype(pgmoNumFaces(f)) {
    return pgmoNumFaces(f);
  }
};

struct face_resize_fn {
  template <typename T>
  constexpr auto operator()(T& f, size_t s) const -> decltype(pgmoResizeFaces(f, s)) {
    return pgmoResizeFaces(f, s);
  }
};
struct face_get_fn {
  template <typename T>
  constexpr auto operator()(const T& f, size_t i) const -> decltype(pgmoGetFace(f, i)) {
    return pgmoGetFace(f, i);
  }
};

struct face_set_fn {
  template <typename T>
  constexpr auto operator()(T& f, size_t i, const Face& t) const
      -> decltype(pgmoSetFace(f, i, t)) {
    return pgmoSetFace(f, i, t);
  }
};

struct vertex_stamp_fn {
  template <typename T>
  constexpr auto operator()(const T& v, size_t i) const
      -> decltype(pgmoGetVertexStamp(v, i)) {
    return pgmoGetVertexStamp(v, i);
  }
};

inline constexpr vertex_size_fn num_vertices{};
inline constexpr vertex_resize_fn resize_vertices{};
inline constexpr vertex_prop_fn properties{};
inline constexpr vertex_get_fn get_vertex{};
inline constexpr vertex_set_fn set_vertex{};
inline constexpr face_size_fn num_faces{};
inline constexpr face_resize_fn resize_faces{};
inline constexpr face_get_fn get_face{};
inline constexpr face_set_fn set_face{};
inline constexpr vertex_stamp_fn get_stamp{};

}  // namespace detail

template <typename T>
using has_get_stamp = std::is_invocable<detail::vertex_stamp_fn, const T&, size_t>;

// vertices

template <typename T>
size_t num_vertices(const T& vertices) {
  return detail::num_vertices(vertices);
}

template <typename T>
void resize_vertices(T& vertices, size_t size) {
  detail::resize_vertices(vertices, size);
}

template <typename T>
VertexProperties get_vertex_properties(const T& vertices) {
  return detail::properties(vertices);
}

template <typename T>
Pos get_vertex(const T& vertices, size_t i, VertexData* traits = nullptr) {
  return detail::get_vertex(vertices, i, traits);
}

//! Update position without changing attributes.
template <typename T>
void set_vertex(T& vertices, size_t i, const Pos& pos) {
  detail::set_vertex(vertices, i, pos, nullptr, {});
}

//! Write the selected fields; callers may compute a shared mask before their loop.
template <typename T>
void set_vertex(T& vertices,
                size_t i,
                const Pos& pos,
                const VertexData* data,
                const VertexProperties& fields) {
  detail::set_vertex(vertices, i, pos, data, fields);
}

// faces

template <typename T>
size_t num_faces(const T& faces) {
  return detail::num_faces(faces);
}

template <typename T>
void resize_faces(T& faces, size_t size) {
  detail::resize_faces(faces, size);
}

template <typename T>
Face get_face(const T& faces, size_t i) {
  return detail::get_face(faces, i);
}

template <typename T>
void set_face(T& faces, size_t i, const Face& face) {
  detail::set_face(faces, i, face);
}

template <typename T>
Timestamp get_timestamp(const T& vertices, size_t i) {
  return detail::get_stamp(vertices, i);
}

}  // namespace traits
}  // namespace kimera_pgmo
