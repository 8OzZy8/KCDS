#include "../over_body.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>

#include "../../cut/cloth_surface.hpp"
#include "../../cut/skin_rewrite.hpp"
#include "../shaped_skin.hpp"
#include "kcd2s/testkit.hpp"

using namespace kcds::runtime::appearance;
using shape::PartMoves;

namespace {

constexpr float kWide = 0.2f;

// An upright square in front of the y axis, `cells` along each side, facing y.
cut::SkinSurface square(int cells, float y) {
  cut::SkinSurface surface;
  for (int row = 0; row <= cells; ++row) {
    for (int column = 0; column <= cells; ++column) {
      surface.positions.insert(surface.positions.end(), {kWide * float(column) / float(cells), y,
                                                         kWide * float(row) / float(cells)});
      surface.normals.insert(surface.normals.end(), {0.0f, 1.0f, 0.0f});
    }
  }
  const auto vertex = [&](int row, int column) {
    return std::uint32_t(row * (cells + 1) + column);
  };
  for (int row = 0; row < cells; ++row) {
    for (int column = 0; column < cells; ++column) {
      for (const std::uint32_t corner :
           {vertex(row, column), vertex(row, column + 1), vertex(row + 1, column),
            vertex(row + 1, column), vertex(row, column + 1), vertex(row + 1, column + 1)}) {
        surface.indices.push_back(corner);
      }
    }
  }
  return surface;
}

// Grows a round bump in the middle, as a file's grid does.
PartMoves bump(const cut::SkinSurface& surface) {
  PartMoves part{"bump", {}, std::vector<float>(surface.positions.size() / 3, 1.0f)};
  for (std::size_t at = 0; at < surface.positions.size(); at += 3) {
    const float x = (surface.positions[at] - kWide / 2) / 0.05f;
    const float z = (surface.positions[at + 2] - kWide / 2) / 0.05f;
    part.moves.push_back({0.0f, 0.06f * std::exp(-x * x - z * z), 0.0f});
  }
  return part;
}

// How far the body comes through the cloth, with `amount` of the part.
float through(const cut::SkinSurface& body, const PartMoves& body_part,
              const cut::SkinSurface& cloth, const PartMoves& cloth_part, float amount) {
  std::vector<float> places = cloth.positions;
  for (std::size_t at = 0; at < places.size(); ++at) {
    places[at] += amount * cloth_part.moves[at / 3][at % 3];
  }
  const cut::ClothSurface surface(places, cloth.indices);
  float most = -1.0f;
  for (std::size_t vertex = 0; vertex < body_part.moves.size(); ++vertex) {
    const float* place = &body.positions[vertex * 3];
    const auto far =
        surface.over({place[0], place[1] + amount * body_part.moves[vertex][1], place[2]},
                     {0.0f, 1.0f, 0.0f}, -0.1f, 0.1f);
    most = std::max(most, far ? -*far : -1.0f);
  }
  return most;
}

}  // namespace

KCD2S_TEST(over_body, a_body_that_grows_round_stays_under_coarse_cloth) {
  const cut::SkinSurface body = square(40, 0.0f);
  const cut::SkinSurface cloth = square(5, 0.002f);
  const PartMoves grown = bump(body);
  std::vector<PartMoves> parts = {bump(cloth)};
  KCD2S_CHECK(through(body, grown, cloth, parts[0], 1.0f) > 0.004f);
  shape::keep_over_body(body, {grown}, cloth, parts);
  for (const float amount : {0.25f, 0.5f, 1.0f}) {
    KCD2S_CHECK(through(body, grown, cloth, parts[0], amount) < 0.0f);
  }
  // The corners, where nothing grows, stay.
  KCD2S_CHECK(parts[0].moves.front()[1] < 0.001f && parts[0].moves.back()[1] < 0.001f);
}

KCD2S_TEST(over_body, what_lies_on_cloth_goes_out_with_it) {
  const cut::SkinSurface body = square(40, 0.0f);
  const cut::SkinSurface cloth = square(5, 0.002f);
  const std::vector<PartMoves> before = {bump(cloth)};
  std::vector<PartMoves> after = before;
  shape::keep_over_body(body, {bump(body)}, cloth, after);
  // In the middle, where the cloth is moved out, and at a corner, where it is not.
  const std::vector<float> places{kWide / 2, 0.02f, kWide / 2, 0.0f, 0.02f, 0.0f};
  const std::vector<std::array<float, 3>> own(2, {0.0f, -0.01f, 0.0f});
  std::vector<PartMoves> parts = {{"bump", own, {1.0f, 1.0f}}, {"other", own, {1.0f, 1.0f}}};
  shape::go_with_cloth(cloth, before, after, {}, places, parts);
  float farthest = 0.0f;
  for (std::size_t vertex = 0; vertex < before[0].moves.size(); ++vertex) {
    farthest = std::max(farthest, after[0].moves[vertex][1] - before[0].moves[vertex][1]);
  }
  const float further = parts[0].moves[0][1] - own[0][1];
  KCD2S_CHECK(farthest > 0.004f);
  KCD2S_CHECK(further > 0.5f * farthest && further < farthest + 1e-5f);
  KCD2S_CHECK(std::fabs(parts[0].moves[1][1] - own[1][1]) < 0.001f);
  KCD2S_CHECK(parts[1].moves == own);
}

KCD2S_TEST(over_body, what_hangs_on_cloth_goes_with_it_in_one_piece) {
  const cut::SkinSurface body = square(40, 0.0f);
  const cut::SkinSurface cloth = square(20, 0.002f);
  // From above the bump down to its middle, and two vertices at each height, side by side.
  const std::vector<Vector3> holds{{kWide / 2, 0.002f, kWide}, {kWide / 2, 0.002f, kWide / 2}};
  const std::vector<float> places{0.06f, 0.02f, 0.1f,  0.14f, 0.05f, 0.1f,
                                  0.06f, 0.02f, 0.15f, 0.14f, 0.05f, 0.15f};
  for (const float way : {1.0f, -1.0f}) {
    PartMoves moves = bump(cloth);
    for (Vector3& move : moves.moves) {
      move[1] *= way;
    }
    std::vector<PartMoves> parts = {
        {"bump", std::vector<Vector3>(4, Vector3{}), std::vector<float>(4, 1.0f)}};
    shape::go_with_cloth(cloth, {moves}, {moves}, holds, places, parts);
    const std::vector<Vector3>& went = parts[0].moves;
    KCD2S_CHECK(went[0] == went[1] && went[2] == went[3]);
    KCD2S_CHECK(way * went[0][1] > 0.03f && std::fabs(went[0][1]) < 0.0601f);
    // Out nearly as far as the cloth, and in no farther than most of it.
    KCD2S_CHECK(way < 0.0f || went[0][1] > 0.05f);
    KCD2S_CHECK(std::fabs(went[2][1]) < std::fabs(went[0][1]));
  }
}

KCD2S_TEST(over_body, cloth_the_body_does_not_reach_keeps_its_moves) {
  const cut::SkinSurface body = square(40, 0.0f);
  const cut::SkinSurface cloth = square(5, 0.035f);
  std::vector<PartMoves> parts = {bump(cloth), {"other", bump(cloth).moves, bump(cloth).gives}};
  const std::vector<PartMoves> before = parts;
  shape::keep_over_body(body, {bump(body)}, cloth, parts);
  KCD2S_CHECK(parts[0].moves == before[0].moves);
  // Nor does a part change that the body has not.
  const cut::SkinSurface tight = square(5, 0.002f);
  shape::keep_over_body(body, {bump(body)}, tight, parts);
  KCD2S_CHECK(parts[0].moves != before[0].moves);
  KCD2S_CHECK(parts[1].moves == before[1].moves);
}

KCD2S_TEST(over_body, a_seam_stays_closed) {
  const cut::SkinSurface body = square(40, 0.0f);
  cut::SkinSurface cloth = square(5, 0.002f);
  // Every triangle gets corners of its own.
  cut::SkinSurface apart;
  for (const std::uint32_t vertex : cloth.indices) {
    apart.indices.push_back(std::uint32_t(apart.indices.size()));
    apart.positions.insert(apart.positions.end(), cloth.positions.begin() + vertex * 3,
                           cloth.positions.begin() + vertex * 3 + 3);
    apart.normals.insert(apart.normals.end(), {0.0f, 1.0f, 0.0f});
  }
  std::vector<PartMoves> whole = {bump(cloth)};
  std::vector<PartMoves> split = {bump(apart)};
  shape::keep_over_body(body, {bump(body)}, cloth, whole);
  shape::keep_over_body(body, {bump(body)}, apart, split);
  for (std::size_t at = 0; at < cloth.indices.size(); ++at) {
    KCD2S_CHECK(split[0].moves[at] == whole[0].moves[cloth.indices[at]]);
  }
}

KCD2S_TEST(over_body, a_seam_between_other_joints_stays_closed) {
  const cut::SkinSurface body = square(40, 0.0f);
  cut::SkinSurface cloth = square(5, 0.002f);
  // The corner in the middle a second time; it lies in a fold as far as its own joints go.
  const std::size_t middle = cloth.positions.size() / 6;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    cloth.positions.push_back(cloth.positions[middle * 3 + axis]);
    cloth.normals.push_back(cloth.normals[middle * 3 + axis]);
  }
  std::vector<PartMoves> parts = {bump(cloth)};
  parts[0].gives.back() = 0.0f;
  shape::keep_over_body(body, {bump(body)}, cloth, parts);
  KCD2S_CHECK(parts[0].moves.back() == parts[0].moves[middle]);
}

KCD2S_TEST(over_body, a_lining_does_not_hide_the_cloth_over_it) {
  const cut::SkinSurface body = square(40, 0.0f);
  const cut::SkinSurface outer = square(5, 0.002f);
  cut::SkinSurface cloth = square(5, 0.001f);
  for (float& axis : cloth.normals) {
    axis = -axis;
  }
  const auto lining = std::uint32_t(cloth.positions.size() / 3);
  cloth.positions.insert(cloth.positions.end(), outer.positions.begin(), outer.positions.end());
  cloth.normals.insert(cloth.normals.end(), outer.normals.begin(), outer.normals.end());
  for (const std::uint32_t vertex : outer.indices) {
    cloth.indices.push_back(lining + vertex);
  }
  std::vector<PartMoves> parts = {bump(cloth)};
  shape::keep_over_body(body, {bump(body)}, cloth, parts);
  std::vector<PartMoves> alone = {bump(outer)};
  shape::keep_over_body(body, {bump(body)}, outer, alone);
  KCD2S_CHECK(
      std::equal(alone[0].moves.begin(), alone[0].moves.end(), parts[0].moves.begin() + lining));
}

KCD2S_TEST(over_body, only_cloth_that_faces_as_the_body_does_is_moved) {
  const cut::SkinSurface body = square(40, 0.0f);
  cut::SkinSurface beside = square(5, 0.002f);
  for (float& axis : beside.normals) {
    axis = -axis;
  }
  std::vector<PartMoves> parts = {bump(beside)};
  shape::keep_over_body(body, {bump(body)}, beside, parts);
  KCD2S_CHECK(parts[0].moves == bump(beside).moves);
}

KCD2S_TEST(over_body, a_seam_to_another_skin_stays_near_it) {
  // The whole body moves out, the cloth not at all.
  const cut::SkinSurface body = square(40, 0.0f);
  const cut::SkinSurface cloth = square(5, 0.002f);
  const PartMoves out{
      "out", std::vector<Vector3>(body.positions.size() / 3, {0.0f, 0.02f, 0.0f}), {}};
  const std::size_t vertices = cloth.positions.size() / 3;
  std::vector<PartMoves> parts = {
      {"out", std::vector<Vector3>(vertices), std::vector<float>(vertices, 1.0f)}};
  // One in a fold takes nothing of it.
  parts[0].gives[15] = 0.0f;
  shape::keep_over_body(body, {out}, cloth, parts);
  KCD2S_CHECK(std::fabs(parts[0].moves.front()[1]) < 0.0021f);
  KCD2S_CHECK(std::fabs(parts[0].moves[14][1] - 0.02f) < 0.001f);
  KCD2S_CHECK(parts[0].moves[15][1] == 0.0f);
}

namespace {

using Bytes = std::vector<std::uint8_t>;

template <class T>
void append_bytes(Bytes& bytes, const T& value) {
  const auto* first = reinterpret_cast<const std::uint8_t*>(&value);
  bytes.insert(bytes.end(), first, first + sizeof(value));
}

Bytes skin_stream(std::uint32_t type, std::size_t count, std::uint32_t size) {
  Bytes out;
  for (const std::uint32_t value : {0u, type, std::uint32_t(count), size, 0u, 0u}) {
    append_bytes(out, value);
  }
  return out;
}

Bytes build_test_skin(const cut::SkinSurface& surface, bool include_normals) {
  Bytes bones(32 + 584, 0);
  const char name[] = "Spine";
  std::memcpy(&bones[32 + 312], name, sizeof(name) - 1);
  const float bind[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
  std::memcpy(&bones[32 + 264], bind, sizeof(bind));
  const std::size_t count = surface.positions.size() / 3;
  Bytes places = skin_stream(0, count, 12);
  Bytes normals = skin_stream(1, count, 12);
  Bytes colours = skin_stream(3, count, 4);
  Bytes drawn = skin_stream(5, surface.indices.size(), 2);
  Bytes tangents = skin_stream(6, count, 16);
  Bytes bone_map = skin_stream(9, count, 12);
  for (const float value : surface.positions) {
    append_bytes(places, value);
  }
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    if (include_normals) {
      append_bytes(normals, surface.normals[vertex * 3]);
      append_bytes(normals, surface.normals[vertex * 3 + 1]);
      append_bytes(normals, surface.normals[vertex * 3 + 2]);
    }
    colours.insert(colours.end(), {0, 0, 0, 0xFA});
    for (const int value : {32767, 0, 0, -32767, 0, 0, 32767, -32767}) {
      append_bytes(tangents, std::int16_t(value));
    }
    for (const std::uint16_t value :
         {std::uint16_t(0), std::uint16_t(0), std::uint16_t(0), std::uint16_t(0)}) {
      append_bytes(bone_map, value);
    }
    bone_map.insert(bone_map.end(), {255, 0, 0, 0});
  }
  for (const std::uint32_t index : surface.indices) {
    append_bytes(drawn, std::uint16_t(index));
  }
  Bytes mesh(140, 0);
  const std::uint32_t counts[3] = {std::uint32_t(count), std::uint32_t(surface.indices.size()), 1};
  std::memcpy(&mesh[8], counts, sizeof(counts));
  Bytes subsets;
  for (const std::uint32_t value :
       {0u, 1u, 0u, 0u, 0u, std::uint32_t(surface.indices.size()), 0u, std::uint32_t(count), 0u}) {
    append_bytes(subsets, value);
  }
  subsets.resize(16 + 36, 0);
  std::vector<cut::FileChunk> chunks{{0x2000, 0x800, 1, bones},    {0x1000, 0x801, 2, mesh},
                                     {0x1017, 0x800, 3, subsets},  {0x1016, 0x800, 4, places},
                                     {0x1016, 0x800, 6, colours},  {0x1016, 0x800, 7, drawn},
                                     {0x1016, 0x800, 8, tangents}, {0x1016, 0x800, 9, bone_map}};
  if (include_normals) {
    chunks.push_back({0x1016, 0x800, 5, normals});
  }
  return cut::chunk_file(chunks);
}

}  // namespace

KCD2S_TEST(over_body, unnormalized_normals_and_nan_holds_do_not_blow_up) {
  const cut::SkinSurface cloth_unit = square(10, 0.002f);
  cut::SkinSurface cloth_huge = cloth_unit;
  for (float& n : cloth_huge.normals) {
    n *= 100.0f;
  }
  const PartMoves base = bump(cloth_unit);
  const std::vector<Vector3> holds{{kWide / 2, 0.002f, kWide}, {kWide / 2, 0.002f, kWide / 2}};
  const std::vector<float> places{0.08f, 0.02f, 0.1f, 0.12f, 0.02f, 0.15f};
  std::vector<PartMoves> unit_parts = {
      {"bump", std::vector<Vector3>(2, Vector3{}), std::vector<float>(2, 1.0f)}};
  std::vector<PartMoves> huge_parts = unit_parts;
  shape::go_with_cloth(cloth_unit, {base}, {base}, holds, places, unit_parts);
  shape::go_with_cloth(cloth_huge, {base}, {base}, holds, places, huge_parts);
  for (std::size_t v = 0; v < 2; ++v) {
    for (std::size_t a = 0; a < 3; ++a) {
      KCD2S_CHECK(std::isfinite(huge_parts[0].moves[v][a]));
      KCD2S_CHECK(std::fabs(huge_parts[0].moves[v][a] - unit_parts[0].moves[v][a]) < 1e-5f);
    }
  }

  // Non-finite holds and all-non-finite cloth vertices leave moves untouched and finite.
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<Vector3> bad_holds{{kWide / 2, 0.002f, nan}, {nan, 0.0f, 0.0f}};
  const std::vector<Vector3> orig{{0.0f, 0.01f, 0.0f}, {0.0f, 0.02f, 0.0f}};
  std::vector<PartMoves> nan_parts = {{"bump", orig, {1.0f, 1.0f}}};
  shape::go_with_cloth(cloth_unit, {base}, {base}, bad_holds, places, nan_parts);
  for (std::size_t v = 0; v < 2; ++v) {
    for (std::size_t a = 0; a < 3; ++a) {
      KCD2S_CHECK(std::isfinite(nan_parts[0].moves[v][a]));
    }
  }

  cut::SkinSurface empty_cloth = cloth_unit;
  std::fill(empty_cloth.positions.begin(), empty_cloth.positions.end(), nan);
  std::vector<PartMoves> empty_parts = {{"bump", orig, {1.0f, 1.0f}}};
  shape::go_with_cloth(empty_cloth, {base}, {base}, holds, places, empty_parts);
  KCD2S_CHECK(empty_parts[0].moves == orig);
}

KCD2S_TEST(over_body, dense_mesh_cloth_following_stays_bounded_and_accurate) {
  const cut::SkinSurface cloth = square(80, 0.002f);  // 6,561 vertices
  const std::size_t cloth_count = cloth.positions.size() / 3;
  PartMoves before{"bump", std::vector<Vector3>(cloth_count, Vector3{}),
                   std::vector<float>(cloth_count, 1.0f)};
  PartMoves after{"bump", std::vector<Vector3>(cloth_count, {0.0f, 0.02f, 0.0f}),
                  std::vector<float>(cloth_count, 1.0f)};
  // Incompatible part name returns immediately without building the spatial grid.
  std::vector<PartMoves> skipped = {
      {"other", std::vector<Vector3>(1000, Vector3{}), std::vector<float>(1000, 1.0f)}};
  std::vector<float> places;
  places.reserve(1000 * 3);
  for (int i = 0; i < 1000; ++i) {
    const float t = float(i) / 1000.0f;
    places.insert(places.end(), {kWide * 0.25f + kWide * 0.5f * t, 0.01f, kWide * 0.5f});
  }
  shape::go_with_cloth(cloth, {before}, {after}, {}, places, skipped);
  KCD2S_CHECK(skipped[0].moves[0][1] == 0.0f);

  std::vector<PartMoves> matched = {
      {"bump", std::vector<Vector3>(1000, Vector3{}), std::vector<float>(1000, 1.0f)}};
  shape::go_with_cloth(cloth, {before}, {after}, {}, places, matched);
  for (const Vector3& move : matched[0].moves) {
    KCD2S_CHECK(std::isfinite(move[1]) && std::fabs(move[1] - 0.02f) < 1e-4f);
  }
}

KCD2S_TEST(over_body, shaped_skin_falls_back_to_keep_over_when_carrier_is_invalid) {
  const cut::SkinSurface body = square(20, 0.0f);
  const cut::SkinSurface cloth = square(5, 0.002f);
  const Bytes body_bytes = build_test_skin(body, true);
  const Bytes cloth_bytes = build_test_skin(cloth, true);
  const Bytes carrier_no_normals = build_test_skin(cloth, false);
  const Bytes carrier_corrupt{1, 2, 3, 4};

  auto file = std::make_shared<shape::ShapeFile>();
  file->middle = {0.0f, -0.05f, 0.2f, -0.05f};
  file->joints["Spine"] = shape::ShapeFile::kTrunk;
  shape::FilePart part;
  part.name = "bump";
  part.reshapes = true;
  shape::Grid grid;
  grid.from = {0.0f, 0.0f, 0.0f};
  grid.step = 0.1f;
  grid.size = {3, 1, 3};
  // Center grid point (1, 0, 1) moves +0.06 m in y (600 tenths of a mm), edges stay at 0.
  grid.data.assign(9 * 3, 0);
  grid.data[4 * 3 + 1] = 600;
  part.moves = grid;
  file->parts.push_back(std::move(part));

  const std::vector<shape::Layer> layers{{"l", file, {}, false}};
  const std::vector<shape::BodySkin> bodies{
      {"objects/characters/body/test.skin", std::make_shared<const Bytes>(body_bytes), nullptr}};
  const std::string path = "objects/characters/clothing/coat.skin";

  const shape::ShapedSkin baseline = shape::shaped_skin(cloth_bytes, layers, path, {}, bodies, {});
  const shape::ShapedSkin from_corrupt =
      shape::shaped_skin(cloth_bytes, layers, path, {}, bodies,
                         {"objects/characters/clothing/under.skin",
                          std::make_shared<const Bytes>(carrier_corrupt),
                          {}});
  const shape::ShapedSkin from_no_normals =
      shape::shaped_skin(cloth_bytes, layers, path, {}, bodies,
                         {"objects/characters/clothing/under.skin",
                          std::make_shared<const Bytes>(carrier_no_normals),
                          {}});

  KCD2S_CHECK(!baseline.bytes.empty());
  KCD2S_CHECK(from_corrupt.bytes == baseline.bytes);
  KCD2S_CHECK(from_no_normals.bytes == baseline.bytes);
}
