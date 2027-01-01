#include "thing.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <set>

#include "../cut/skin_rewrite.hpp"
#include "../groups.hpp"

namespace kcds::runtime::appearance::things {
namespace {

// A thing with a longer side bends with the cloth, metres.
constexpr float kLongestStiff = 0.4f;
constexpr float kRadians = 3.14159265f / 180.0f;
constexpr std::uint32_t kNone = std::numeric_limits<std::uint32_t>::max();

struct Box {
  Vector3 low{INFINITY, INFINITY, INFINITY};
  Vector3 high{-INFINITY, -INFINITY, -INFINITY};

  void take(const Vector3& place) {
    for (std::size_t axis = 0; axis < 3; ++axis) {
      low[axis] = std::min(low[axis], place[axis]);
      high[axis] = std::max(high[axis], place[axis]);
    }
  }

  Vector3 middle() const {
    return {(low[0] + high[0]) / 2.0f, (low[1] + high[1]) / 2.0f, (low[2] + high[2]) / 2.0f};
  }

  float longest() const {
    return std::max({high[0] - low[0], high[1] - low[1], high[2] - low[2]});
  }
};

Box box_of(const std::vector<float>& positions) {
  Box box;
  for (std::size_t vertex = 0; vertex < positions.size() / 3; ++vertex) {
    box.take(place_at(positions, vertex));
  }
  return box;
}

// The rows of a rotation about x, then y, then z.
std::array<Vector3, 3> rotation_of(const Vector3& degrees) {
  const float cx = std::cos(degrees[0] * kRadians);
  const float sx = std::sin(degrees[0] * kRadians);
  const float cy = std::cos(degrees[1] * kRadians);
  const float sy = std::sin(degrees[1] * kRadians);
  const float cz = std::cos(degrees[2] * kRadians);
  const float sz = std::sin(degrees[2] * kRadians);
  return {Vector3{cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx},
          Vector3{sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx},
          Vector3{-sy, cy * sx, cy * cx}};
}

// The mesh of the pieces the thing's vertices are in, with no other vertex; empty when one of them
// is not in the skin.
cut::CutMesh pieces_of(const Thing& thing, const cut::SkinSurface& surface) {
  const std::size_t count = surface.positions.size() / 3;
  Groups groups(count);
  // At a seam of the texture several vertices lie in one place.
  std::map<Vector3, std::uint32_t> known;
  for (std::uint32_t vertex = 0; vertex < count; ++vertex) {
    groups.join(known.try_emplace(place_at(surface.positions, vertex), vertex).first->second,
                vertex);
  }
  for (std::size_t first = 0; first + 2 < surface.indices.size(); first += 3) {
    groups.join(surface.indices[first], surface.indices[first + 1]);
    groups.join(surface.indices[first], surface.indices[first + 2]);
  }
  std::set<std::uint32_t> wanted;
  for (const std::uint32_t vertex : thing.vertices) {
    if (vertex >= count) {
      return {};
    }
    wanted.insert(groups.find(vertex));
  }
  cut::CutMesh mesh;
  std::vector<std::uint32_t> numbers(count, kNone);
  for (std::uint32_t vertex = 0; vertex < count; ++vertex) {
    if (wanted.count(groups.find(vertex)) == 0) {
      continue;
    }
    numbers[vertex] = std::uint32_t(mesh.sources.size());
    mesh.sources.push_back({{vertex, 0, 0}, {1.0f, 0.0f, 0.0f}});
    const Vector3 place = place_at(surface.positions, vertex);
    mesh.positions.insert(mesh.positions.end(), place.begin(), place.end());
  }
  for (std::uint32_t triangle = 0; triangle < surface.indices.size() / 3; ++triangle) {
    const std::uint32_t* corners = &surface.indices[std::size_t(triangle) * 3];
    if (numbers[corners[0]] == kNone) {
      continue;
    }
    for (std::size_t corner = 0; corner < 3; ++corner) {
      mesh.indices.push_back(numbers[corners[corner]]);
    }
    mesh.triangle_sources.push_back(triangle);
  }
  return mesh;
}

std::size_t nearest_to(const Vector3& place, const std::vector<float>& positions) {
  std::size_t nearest = 0;
  float least = INFINITY;
  for (std::size_t vertex = 0; vertex < positions.size() / 3; ++vertex) {
    const Vector3 way = minus(place_at(positions, vertex), place);
    const float distance = dot(way, way);
    if (distance < least) {
      least = distance;
      nearest = vertex;
    }
  }
  return nearest;
}

// The vertex of the cloth each vertex of the thing goes with.
std::vector<std::size_t> holders_of(const Thing& thing, const std::vector<float>& positions,
                                    const refit::SkinFile& cloth) {
  const std::size_t count = positions.size() / 3;
  const Box box = box_of(positions);
  if (thing.swings || (!thing.bends && (thing.held || box.longest() <= kLongestStiff))) {
    const Vector3 middle = box.middle();
    const Vector3 upper =
        thing.swings ? thing.swings->from : Vector3{middle[0], middle[1], box.high[2]};
    return std::vector<std::size_t>(count, nearest_to(thing.held.value_or(upper), cloth.positions));
  }
  std::vector<std::size_t> holders;
  holders.reserve(count);
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    holders.push_back(nearest_to(place_at(positions, vertex), cloth.positions));
  }
  return holders;
}

}  // namespace

std::vector<std::uint8_t> thing_skin(const Thing& thing, const std::vector<std::uint8_t>& from,
                                     const std::vector<std::uint8_t>& on,
                                     const std::vector<std::uint8_t>& made) {
  cut::SkinSurface surface;
  refit::SkinFile cloth;
  if (!cut::read_surface(from, surface) || !refit::read_skin(on, cloth) ||
      cloth.influences.empty()) {
    return {};
  }
  refit::SkinFile unfitted;
  if (!refit::read_skin(made, unfitted)) {
    unfitted = {};
  }
  const refit::SkinFile& placed_on = as_made(cloth, unfitted);
  cut::CutMesh mesh = pieces_of(thing, surface);
  if (mesh.indices.empty()) {
    return {};
  }
  const Vector3 middle = box_of(mesh.positions).middle();
  const Vector3 to = thing.at.value_or(middle);
  const std::array<Vector3, 3> rotation = rotation_of(thing.turn);
  for (std::size_t vertex = 0; vertex < mesh.sources.size(); ++vertex) {
    const Vector3 way = minus(place_at(mesh.positions, vertex), middle);
    for (std::size_t axis = 0; axis < 3; ++axis) {
      mesh.positions[vertex * 3 + axis] = to[axis] + thing.scale * dot(rotation[axis], way);
    }
  }
  const std::vector<std::size_t> holders = holders_of(thing, mesh.positions, placed_on);
  std::array<cut::Shape, kSwingShapes> shapes;
  std::vector<cut::NamedShape> named;
  if (thing.swings) {
    shapes = swing_shapes(*thing.swings, placed_on, mesh.positions);
    for (std::size_t number = 0; number < kSwingShapes; ++number) {
      if (!shapes[number].vertices.empty()) {
        named.push_back({kSwingNames[number], &shapes[number]});
      }
    }
  }
  std::vector<refit::Influence> held;
  held.reserve(holders.size());
  for (std::size_t vertex = 0; vertex < holders.size(); ++vertex) {
    const std::size_t holder = holders[vertex] * 3;
    held.push_back(cloth.influences[holders[vertex]]);
    for (std::size_t axis = 0; axis < 3; ++axis) {
      mesh.positions[vertex * 3 + axis] +=
          cloth.positions[holder + axis] - placed_on.positions[holder + axis];
    }
  }
  return cut::skin_held_by(cut::rewrite_skin(from, mesh, named), rotation, on, held);
}

}  // namespace kcds::runtime::appearance::things
