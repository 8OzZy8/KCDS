#include "over_body.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <utility>

#include "../cut/cloth_surface.hpp"

namespace kcds::runtime::appearance::shape {
namespace {

using cut::ClothSurface;

// Cloth from this far inside the body to this far over it covers a place, metres.
constexpr float kInside = 0.01f;
constexpr float kCovers = 0.04f;
// Looser cloth may come this near.
constexpr float kNearest = 0.004f;
// Moves shorter than this are not seen.
constexpr float kSmallest = 0.0003f;
// Cloth over a place faces the way the body does there, at least by this much: the sleeve beside
// the trunk and the other leg of the trousers do not.
constexpr float kFaces = 0.3f;
// A skin that ends in a seam to another one stays within this of it, metres.
constexpr float kMostAtRim = 0.002f;
// Farther than this no cloth is moved out: it is not the triangles that lag there.
constexpr float kMostOut = 0.025f;
// What lies on cloth goes with that of it as near as this, metres: the cloth is moved out by its
// corners, one far and the next not at all.
constexpr float kBeside = 0.04f;
// Corners are moved out along the ways of several places, which can leave a little to do.
constexpr int kRounds = 8;

// The first of the vertices that lie in one place: at a seam of the texture there are several, and
// they have to stay together.
std::vector<std::uint32_t> firsts_of(const std::vector<float>& positions) {
  std::vector<std::uint32_t> firsts(positions.size() / 3);
  std::map<Vector3, std::uint32_t> known;
  for (std::uint32_t vertex = 0; vertex < firsts.size(); ++vertex) {
    firsts[vertex] = known.try_emplace(place_at(positions, vertex), vertex).first->second;
  }
  return firsts;
}

// The vertices, by the first in their place, on an edge that only one triangle has.
std::vector<std::uint8_t> on_rim(const std::vector<std::uint32_t>& indices,
                                 const std::vector<std::uint32_t>& firsts) {
  std::map<std::pair<std::uint32_t, std::uint32_t>, int> edges;
  for (std::size_t index = 0; index < indices.size(); ++index) {
    const std::size_t next = index % 3 == 2 ? index - 2 : index + 1;
    const auto [low, high] = std::minmax({firsts[indices[index]], firsts[indices[next]]});
    ++edges[{low, high}];
  }
  std::vector<std::uint8_t> rim(firsts.size(), 0);
  for (const auto& [edge, triangles] : edges) {
    if (triangles == 1) {
      rim[edge.first] = rim[edge.second] = 1;
    }
  }
  return rim;
}

// The clothes, and what is worked out of them once for all parts.
struct Cloth {
  const cut::SkinSurface& skin;
  ClothSurface surface;
  std::vector<std::uint32_t> firsts;
  std::vector<std::uint8_t> rim;
};

// The body with a whole part.
struct Grown {
  std::vector<float> positions;
  // Of the length its triangles give them.
  std::vector<Vector3> normals;
};

Grown grown_by(const cut::SkinSurface& body, const std::vector<std::uint32_t>& firsts,
               const std::vector<Vector3>& moves) {
  Grown grown{body.positions, std::vector<Vector3>(moves.size(), Vector3{})};
  for (std::size_t vertex = 0; vertex < moves.size(); ++vertex) {
    for (std::size_t axis = 0; axis < 3; ++axis) {
      grown.positions[vertex * 3 + axis] += moves[vertex][axis];
    }
  }
  for (std::size_t first = 0; first + 2 < body.indices.size(); first += 3) {
    const std::uint32_t* corners = &body.indices[first];
    const Vector3 facing =
        across(place_at(grown.positions, corners[0]), place_at(grown.positions, corners[1]),
               place_at(grown.positions, corners[2]));
    for (int corner = 0; corner < 3; ++corner) {
      Vector3& normal = grown.normals[firsts[corners[corner]]];
      normal = moved(normal, facing, 1.0f);
    }
  }
  return grown;
}

// A place of the body under the cloth: where it lies once the whole part shows, which way it faces
// then, what lies over it, and how far over it that has to stay.
struct Covered {
  Vector3 place{};
  Vector3 normal{};
  std::array<std::uint32_t, 3> corners{};
  std::array<float, 3> shares{};
  float keep = 0.0f;
};

// Of the triangle's three corners in the place.
std::array<float, 3> shares_of(const ClothSurface::Crossing& at) {
  return {1.0f - at.second_share - at.third_share, at.second_share, at.third_share};
}

std::vector<Covered> covered_places(const cut::SkinSurface& body,
                                    const std::vector<std::uint32_t>& body_firsts,
                                    const std::vector<Vector3>& moves, const Cloth& cloth) {
  const Grown grown = grown_by(body, body_firsts, moves);
  std::vector<Covered> covered;
  for (std::uint32_t vertex = 0; vertex < moves.size(); ++vertex) {
    if (length_of(moves[vertex]) < kSmallest) {
      continue;
    }
    const Vector3 rests = place_at(body.normals, vertex);
    const auto faces = [&](const ClothSurface::Crossing& crossing) {
      const auto corners = cloth.surface.corners(crossing);
      const auto shares = shares_of(crossing);
      Vector3 way{};
      for (std::size_t corner = 0; corner < 3; ++corner) {
        way = moved(way, place_at(cloth.skin.normals, corners[corner]), shares[corner]);
      }
      return dot(way, rests) >= kFaces;
    };
    const auto over =
        cloth.surface.nearest(place_at(body.positions, vertex), rests, -kInside, kCovers, faces);
    const Vector3& turned = grown.normals[body_firsts[vertex]];
    const float length = length_of(turned);
    if (!over || length <= 0.0f) {
      continue;
    }
    Covered one;
    one.corners = cloth.surface.corners(*over);
    one.shares = shares_of(*over);
    // Whichever way round the file's triangles are.
    one.normal = moved({}, turned, (dot(turned, rests) < 0.0f ? -1.0f : 1.0f) / length);
    one.place = place_at(grown.positions, vertex);
    one.keep = std::min(over->distance, kNearest);
    covered.push_back(one);
  }
  return covered;
}

// Moves the cloth out once wherever the whole part brings the body too near. False when it does so
// nowhere.
bool move_out(const std::vector<Covered>& covered, const Cloth& cloth, std::vector<Vector3>& moves,
              std::vector<Vector3>& further) {
  std::vector<Vector3> now(moves.size(), Vector3{});
  bool any = false;
  for (const Covered& one : covered) {
    Vector3 over{};
    for (std::size_t corner = 0; corner < 3; ++corner) {
      const std::uint32_t vertex = one.corners[corner];
      const Vector3 place =
          moved(moved(place_at(cloth.skin.positions, vertex), moves[vertex], 1.0f),
                further[cloth.firsts[vertex]], 1.0f);
      over = moved(over, place, one.shares[corner]);
    }
    const float by = one.keep - dot(minus(over, one.place), one.normal);
    if (by < kSmallest) {
      continue;
    }
    any = true;
    for (const std::uint32_t corner : one.corners) {
      Vector3& way = now[cloth.firsts[corner]];
      if (length_of(way) < by) {
        way = moved({}, one.normal, by);
      }
    }
  }
  for (std::size_t vertex = 0; vertex < now.size() && any; ++vertex) {
    further[vertex] = moved(further[vertex], now[vertex], 1.0f);
    const float length = length_of(further[vertex]);
    const float most = cloth.rim[vertex] ? kMostAtRim : kMostOut;
    if (length > most) {
      further[vertex] = moved({}, further[vertex], most / length);
    }
  }
  return any;
}

}  // namespace

void keep_over_body(const cut::SkinSurface& body, const std::vector<PartMoves>& body_parts,
                    const cut::SkinSurface& cloth, std::vector<PartMoves>& cloth_parts) {
  if (body.normals.size() != body.positions.size() ||
      cloth.normals.size() != cloth.positions.size()) {
    return;
  }
  const std::vector<std::uint32_t> body_firsts = firsts_of(body.positions);
  std::vector<std::uint32_t> firsts = firsts_of(cloth.positions);
  std::vector<std::uint8_t> rim = on_rim(cloth.indices, firsts);
  const Cloth over{cloth, ClothSurface(cloth.positions, cloth.indices), std::move(firsts),
                   std::move(rim)};
  for (PartMoves& part : cloth_parts) {
    const auto same = std::find_if(body_parts.begin(), body_parts.end(),
                                   [&](const auto& other) { return other.shape == part.shape; });
    if (same == body_parts.end() || same->moves.size() != body_firsts.size() ||
        part.moves.size() != over.firsts.size() || part.gives.size() != part.moves.size()) {
      continue;
    }
    const std::vector<Covered> covered = covered_places(body, body_firsts, same->moves, over);
    std::vector<Vector3> further(part.moves.size(), Vector3{});
    for (int round = 0; round < kRounds; ++round) {
      if (!move_out(covered, over, part.moves, further)) {
        break;
      }
    }
    // At a seam the vertex that gives least counts, or it would open.
    std::vector<float> gives(part.moves.size(), 1.0f);
    for (std::size_t vertex = 0; vertex < gives.size(); ++vertex) {
      float& least = gives[over.firsts[vertex]];
      least = std::min(least, part.gives[vertex]);
    }
    for (std::size_t vertex = 0; vertex < part.moves.size(); ++vertex) {
      const std::uint32_t first = over.firsts[vertex];
      part.moves[vertex] = moved(part.moves[vertex], further[first], gives[first]);
    }
  }
}

namespace {

// A vertex of the cloth and its share in something.
using Share = std::pair<std::size_t, float>;

constexpr float kMaxGridCoord = 1e6f;
constexpr std::size_t kMaxNeighborsPerVertex = 128;
constexpr std::size_t kMaxHoldNeighbors = 512;
constexpr std::size_t kMaxHolds = 64;
constexpr std::size_t kMaxTotalChecks = 8'000'000;

bool is_finite_vec(const Vector3& value) {
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

bool in_grid_range(const Vector3& value) {
  return is_finite_vec(value) && std::fabs(value[0]) < kMaxGridCoord &&
         std::fabs(value[1]) < kMaxGridCoord && std::fabs(value[2]) < kMaxGridCoord;
}

float dist_sq(const Vector3& a, const Vector3& b) {
  const float dx = a[0] - b[0];
  const float dy = a[1] - b[1];
  const float dz = a[2] - b[2];
  return dx * dx + dy * dy + dz * dz;
}

struct CellKey {
  std::int32_t x = 0;
  std::int32_t y = 0;
  std::int32_t z = 0;

  bool operator<(const CellKey& other) const {
    if (x != other.x) {
      return x < other.x;
    }
    if (y != other.y) {
      return y < other.y;
    }
    return z < other.z;
  }

  bool operator==(const CellKey& other) const = default;
};

CellKey cell_of(const Vector3& place) {
  return {std::int32_t(std::floor(place[0] / kBeside)),
          std::int32_t(std::floor(place[1] / kBeside)),
          std::int32_t(std::floor(place[2] / kBeside))};
}

// Flat sorted spatial hash grid over finite cloth vertices, cell size = kBeside.
struct ClothGrid {
  struct Entry {
    CellKey key;
    std::uint32_t vertex;
  };

  std::vector<Entry> entries;

  explicit ClothGrid(const std::vector<float>& positions) {
    const std::size_t count = positions.size() / 3;
    entries.reserve(count);
    for (std::size_t vertex = 0; vertex < count; ++vertex) {
      const Vector3 place = place_at(positions, vertex);
      if (in_grid_range(place)) {
        entries.push_back({cell_of(place), std::uint32_t(vertex)});
      }
    }
    std::sort(entries.begin(), entries.end(),
              [](const Entry& a, const Entry& b) { return a.key < b.key; });
  }

  template <class Fn>
  void for_each_nearby(const Vector3& place, std::size_t max_visits, std::size_t& total_checks,
                       Fn&& fn) const {
    if (!in_grid_range(place) || entries.empty()) {
      return;
    }
    const CellKey center = cell_of(place);
    const float radius_sq = kBeside * kBeside;
    struct Candidate {
      CellKey key;
      float min_dist_sq;
    };
    std::array<Candidate, 27> candidates{};
    std::size_t candidate_count = 0;
    const auto axis_gap = [&](std::int32_t cell_coord, float value) {
      const float lo = float(cell_coord) * kBeside;
      const float hi = lo + kBeside;
      if (value < lo) {
        return lo - value;
      }
      if (value > hi) {
        return value - hi;
      }
      return 0.0f;
    };
    for (std::int32_t dx = -1; dx <= 1; ++dx) {
      for (std::int32_t dy = -1; dy <= 1; ++dy) {
        for (std::int32_t dz = -1; dz <= 1; ++dz) {
          const CellKey key{center.x + dx, center.y + dy, center.z + dz};
          const float gx = axis_gap(key.x, place[0]);
          const float gy = axis_gap(key.y, place[1]);
          const float gz = axis_gap(key.z, place[2]);
          const float min_d2 = gx * gx + gy * gy + gz * gz;
          if (min_d2 < radius_sq) {
            candidates[candidate_count++] = {key, min_d2};
          }
        }
      }
    }
    std::sort(candidates.begin(), candidates.begin() + std::ptrdiff_t(candidate_count),
              [](const Candidate& a, const Candidate& b) { return a.min_dist_sq < b.min_dist_sq; });
    std::size_t visits = 0;
    for (std::size_t i = 0; i < candidate_count; ++i) {
      const CellKey key = candidates[i].key;
      auto it = std::lower_bound(
          entries.begin(), entries.end(), key,
          [](const Entry& entry, const CellKey& target) { return entry.key < target; });
      while (it != entries.end() && it->key == key) {
        if (visits >= max_visits || total_checks >= kMaxTotalChecks) {
          return;
        }
        ++visits;
        ++total_checks;
        fn(std::size_t(it->vertex));
        ++it;
      }
    }
  }
};

std::optional<std::size_t> nearest_in_grid(const Vector3& place, const ClothGrid& grid,
                                           const std::vector<float>& positions, float max_dist_sq,
                                           std::size_t max_visits, std::size_t& total_checks) {
  std::optional<std::size_t> nearest;
  float least_sq = max_dist_sq;
  grid.for_each_nearby(place, max_visits, total_checks, [&](std::size_t vertex) {
    const Vector3 candidate = place_at(positions, vertex);
    const float d2 = dist_sq(candidate, place);
    if (d2 < least_sq) {
      least_sq = d2;
      nearest = vertex;
    }
  });
  return nearest;
}

std::optional<std::size_t> nearest_finite(const Vector3& place,
                                          const std::vector<float>& positions) {
  if (!is_finite_vec(place)) {
    return std::nullopt;
  }
  std::optional<std::size_t> nearest;
  float least_sq = INFINITY;
  for (std::size_t vertex = 0; vertex < positions.size() / 3; ++vertex) {
    const Vector3 candidate = place_at(positions, vertex);
    if (!is_finite_vec(candidate)) {
      continue;
    }
    const float d2 = dist_sq(candidate, place);
    if (d2 < least_sq) {
      least_sq = d2;
      nearest = vertex;
    }
  }
  return nearest;
}

// The cloth around its vertex `middle`, the nearer the more. All shares make 1.
std::vector<Share> around(const cut::SkinSurface& cloth, const ClothGrid& grid, std::size_t middle,
                          std::size_t& total_checks) {
  const Vector3 place = place_at(cloth.positions, middle);
  std::vector<Share> shares;
  if (!is_finite_vec(place)) {
    return shares;
  }
  const float radius_sq = kBeside * kBeside;
  float all = 0.0f;
  grid.for_each_nearby(place, kMaxHoldNeighbors, total_checks, [&](std::size_t vertex) {
    const Vector3 candidate = place_at(cloth.positions, vertex);
    if (!is_finite_vec(candidate)) {
      return;
    }
    const float d2 = dist_sq(candidate, place);
    if (d2 < radius_sq) {
      const float share = 1.0f - std::sqrt(d2) / kBeside;
      if (share > 0.0f) {
        shares.emplace_back(vertex, share);
        all += share;
      }
    }
  });
  if (all > 0.0f && std::isfinite(all)) {
    for (auto& [vertex, share] : shares) {
      share /= all;
    }
  } else {
    shares.clear();
  }
  return shares;
}

// A place of the cloth something hangs on.
struct Hold {
  float height = 0.0f;
  // Unit vector away from the body, or zero if the cloth normal is invalid.
  Vector3 out{};
  std::vector<Share> cloth;
};

std::optional<Hold> hold_at(const cut::SkinSurface& cloth, const ClothGrid& grid,
                            const Vector3& place, std::size_t& total_checks) {
  if (!is_finite_vec(place)) {
    return std::nullopt;
  }
  const float radius_sq = kBeside * kBeside;
  std::optional<std::size_t> nearest =
      nearest_in_grid(place, grid, cloth.positions, radius_sq, kMaxHoldNeighbors, total_checks);
  if (!nearest) {
    nearest = nearest_finite(place, cloth.positions);
  }
  if (!nearest) {
    return std::nullopt;
  }
  const Vector3 normal = place_at(cloth.normals, *nearest);
  Vector3 out{};
  if (is_finite_vec(normal)) {
    const float len = length_of(normal);
    if (len > 1e-5f && std::isfinite(len)) {
      // A lining faces the body.
      const float faces = normal[0] * place[0] + normal[1] * place[1] < 0.0f ? -1.0f : 1.0f;
      out = moved({}, normal, faces / len);
    }
  }
  std::vector<Share> shares = around(cloth, grid, *nearest, total_checks);
  if (shares.empty()) {
    return std::nullopt;
  }
  return Hold{place[2], out, std::move(shares)};
}

// As the cloth there goes, and further out towards the farthest of it: less so where it draws in,
// or the thing would stand off.
Vector3 move_of(const Hold& hold, const std::vector<Vector3>& moves) {
  constexpr float kGrowing = 0.6f;
  constexpr float kDrawnIn = 0.2f;
  if (hold.cloth.empty()) {
    return {};
  }
  Vector3 mean{};
  float farthest = -INFINITY;
  bool any = false;
  for (const auto& [vertex, share] : hold.cloth) {
    if (vertex >= moves.size() || !is_finite_vec(moves[vertex]) || !std::isfinite(share)) {
      continue;
    }
    mean = moved(mean, moves[vertex], share);
    farthest = std::max(farthest, dot(moves[vertex], hold.out));
    any = true;
  }
  if (!any || !std::isfinite(farthest) || !is_finite_vec(mean)) {
    return {};
  }
  const float out = dot(mean, hold.out);
  const float extra = (farthest - out) * (out > 0.0f ? kGrowing : kDrawnIn);
  const Vector3 result = std::isfinite(extra) ? moved(mean, hold.out, extra) : mean;
  return is_finite_vec(result) ? result : Vector3{};
}

// Between the two holds a height lies between; past the ends as at the ends.
Vector3 move_at(float height, const std::vector<Hold>& holds, const std::vector<Vector3>& moves) {
  if (holds.empty() || !std::isfinite(height)) {
    return {};
  }
  std::size_t below = 0;
  while (below < holds.size() && holds[below].height > height) {
    ++below;
  }
  if (below == 0 || below == holds.size()) {
    return moves[below == 0 ? 0 : below - 1];
  }
  const Hold& upper = holds[below - 1];
  const float denom = upper.height - holds[below].height;
  if (!(denom > 0.0f) || !std::isfinite(denom)) {
    return moves[below - 1];
  }
  const float share = std::clamp((upper.height - height) / denom, 0.0f, 1.0f);
  return moved(moved({}, moves[below - 1], 1.0f - share), moves[below], share);
}

}  // namespace

void go_with_cloth(const cut::SkinSurface& cloth, const std::vector<PartMoves>& before,
                   const std::vector<PartMoves>& after, const std::vector<Vector3>& holds,
                   const std::vector<float>& positions, std::vector<PartMoves>& parts) {
  const std::size_t cloth_count = cloth.positions.size() / 3;
  const std::size_t count = positions.size() / 3;
  if (cloth_count == 0 || count == 0 || cloth.normals.size() != cloth.positions.size()) {
    return;
  }
  // Check compatible shape parts first before building any spatial index or hold neighborhoods.
  struct Match {
    std::size_t part = 0;
    std::size_t target = 0;
  };
  std::vector<Match> matches;
  for (std::size_t part = 0; part < before.size() && part < after.size(); ++part) {
    const auto same = std::find_if(parts.begin(), parts.end(), [&](const auto& other) {
      return other.shape == before[part].shape;
    });
    if (same == parts.end() || same->moves.size() != count ||
        before[part].moves.size() != cloth_count || after[part].moves.size() != cloth_count) {
      continue;
    }
    matches.push_back({part, std::size_t(same - parts.begin())});
  }
  if (matches.empty()) {
    return;
  }

  const ClothGrid grid(cloth.positions);
  if (grid.entries.empty()) {
    return;
  }
  std::size_t total_checks = 0;

  std::vector<Hold> held;
  for (const Vector3& place : holds) {
    if (held.size() >= kMaxHolds) {
      break;
    }
    if (!is_finite_vec(place)) {
      continue;
    }
    // Downwards, each below the one before.
    if (held.empty() || place[2] < held.back().height - kSmallest) {
      if (std::optional<Hold> hold = hold_at(cloth, grid, place, total_checks)) {
        held.push_back(std::move(*hold));
      }
    }
  }

  if (!held.empty()) {
    for (const Match& match : matches) {
      std::vector<Vector3> held_moves;
      held_moves.reserve(held.size());
      for (const Hold& hold : held) {
        held_moves.push_back(move_of(hold, after[match.part].moves));
      }
      auto& out_moves = parts[match.target].moves;
      for (std::size_t vertex = 0; vertex < count; ++vertex) {
        const float height = positions[vertex * 3 + 2];
        if (!std::isfinite(height)) {
          continue;
        }
        const Vector3 moved_to = move_at(height, held, held_moves);
        if (is_finite_vec(moved_to)) {
          out_moves[vertex] = moved_to;
        }
      }
    }
    return;
  }

  // Incremental spatial-grid accumulation: avoids storing per-vertex Share vectors.
  const float radius_sq = kBeside * kBeside;
  std::vector<Vector3> delta_sum(matches.size(), Vector3{});
  for (std::size_t vertex = 0; vertex < count && total_checks < kMaxTotalChecks; ++vertex) {
    const Vector3 place = place_at(positions, vertex);
    if (!in_grid_range(place)) {
      continue;
    }
    const std::optional<std::size_t> nearest = nearest_in_grid(
        place, grid, cloth.positions, radius_sq, kMaxNeighborsPerVertex, total_checks);
    if (!nearest) {
      continue;
    }
    const Vector3 middle = place_at(cloth.positions, *nearest);
    std::fill(delta_sum.begin(), delta_sum.end(), Vector3{});
    float weight_sum = 0.0f;
    grid.for_each_nearby(middle, kMaxNeighborsPerVertex, total_checks, [&](std::size_t other) {
      const Vector3 candidate = place_at(cloth.positions, other);
      const float d2 = dist_sq(candidate, middle);
      if (d2 >= radius_sq) {
        return;
      }
      const float share = 1.0f - std::sqrt(d2) / kBeside;
      if (!(share > 0.0f) || !std::isfinite(share)) {
        return;
      }
      weight_sum += share;
      for (std::size_t m = 0; m < matches.size(); ++m) {
        const std::size_t part = matches[m].part;
        const Vector3 delta = minus(after[part].moves[other], before[part].moves[other]);
        if (is_finite_vec(delta)) {
          delta_sum[m] = moved(delta_sum[m], delta, share);
        }
      }
    });
    if (!(weight_sum > 0.0f) || !std::isfinite(weight_sum)) {
      continue;
    }
    const float inv = 1.0f / weight_sum;
    for (std::size_t m = 0; m < matches.size(); ++m) {
      Vector3& move = parts[matches[m].target].moves[vertex];
      const Vector3 next = moved(move, delta_sum[m], inv);
      if (is_finite_vec(next)) {
        move = next;
      }
    }
  }
}

}  // namespace kcds::runtime::appearance::shape
