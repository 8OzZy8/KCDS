#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <limits>
#include <vector>

#include "../body_fit.hpp"
#include "../hanging.hpp"
#include "../../cut/skin_rewrite.hpp"
#include "../piece_fit.hpp"
#include "../skin_file.hpp"
#include "kcd2s/testkit.hpp"

using namespace kcds::runtime::appearance::refit;
namespace cut = kcds::runtime::appearance::cut;

namespace {

constexpr Matrix34 kIdentity = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};

void put_u16(std::vector<std::uint8_t>& bytes, std::size_t at, std::uint16_t value) {
  std::memcpy(&bytes[at], &value, sizeof(value));
}

void put_u32(std::vector<std::uint8_t>& bytes, std::size_t at, std::uint32_t value) {
  std::memcpy(&bytes[at], &value, sizeof(value));
}

void put_f32(std::vector<std::uint8_t>& bytes, std::size_t at, float value) {
  std::memcpy(&bytes[at], &value, sizeof(value));
}

std::vector<std::uint8_t> skin_bytes(const SkinFile& skin) {
  const std::size_t count = skin.influences.size();
  const std::size_t bones_at = 16 + 3 * 16;
  const std::size_t bones_size = 32 + skin.joints.size() * 584;
  const std::size_t positions_at = bones_at + bones_size;
  const std::size_t positions_size = 24 + count * 12;
  const std::size_t map_at = positions_at + positions_size;
  const std::size_t map_size = 24 + count * 12;
  std::vector<std::uint8_t> bytes(map_at + map_size, 0);
  std::memcpy(bytes.data(), "CrCh", 4);
  put_u32(bytes, 4, 0x746);
  put_u32(bytes, 8, 3);
  put_u32(bytes, 12, 16);
  const std::size_t entries[3][3] = {{0x2000, bones_size, bones_at},
                                     {0x1016, positions_size, positions_at},
                                     {0x1016, map_size, map_at}};
  for (std::size_t index = 0; index < 3; ++index) {
    put_u16(bytes, 16 + index * 16, std::uint16_t(entries[index][0]));
    put_u32(bytes, 16 + index * 16 + 8, std::uint32_t(entries[index][1]));
    put_u32(bytes, 16 + index * 16 + 12, std::uint32_t(entries[index][2]));
  }
  for (std::size_t index = 0; index < skin.joints.size(); ++index) {
    const Joint& joint = skin.joints[index];
    const std::size_t record = bones_at + 32 + index * 584;
    std::memcpy(&bytes[record + 264], joint.bind.data(), sizeof(Matrix34));
    std::memcpy(&bytes[record + 312], joint.name.data(), joint.name.size());
    if (joint.parent >= 0) {
      put_u32(bytes, record + 572, std::uint32_t(joint.parent - int(index)));
    }
  }
  put_u32(bytes, positions_at + 4, 0);
  put_u32(bytes, positions_at + 8, std::uint32_t(count));
  put_u32(bytes, positions_at + 12, 12);
  std::memcpy(&bytes[positions_at + 24], skin.positions.data(), count * 12);
  put_u32(bytes, map_at + 4, 9);
  put_u32(bytes, map_at + 8, std::uint32_t(count));
  put_u32(bytes, map_at + 12, 12);
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    const std::size_t at = map_at + 24 + vertex * 12;
    const Influence& influence = skin.influences[vertex];
    for (std::size_t k = 0; k < influence.joints.size(); ++k) {
      put_u16(bytes, at + k * 2, influence.joints[k]);
      bytes[at + 8 + k] = std::uint8_t(std::lround(influence.weights[k] * 255.0f));
    }
  }
  return bytes;
}

// A head 1.5 m above the root. One vertex is on the root, one shared half and half.
std::vector<std::uint8_t> small_skin() {
  SkinFile skin;
  skin.joints = {{"Root", -1, kIdentity}, {"Head", 0, kIdentity}};
  skin.joints[1].bind[11] = 1.5f;
  skin.positions = {0.1f, 0.2f, 0.3f, 0.0f, 0.0f, 1.6f};
  skin.influences = {{{0}, {1.0f}}, {{0, 1}, {128.0f / 255.0f, 127.0f / 255.0f}}};
  return skin_bytes(skin);
}

// A sphere of points (and its outward normals) around `centre`, all on one joint.
SkinFile sphere(float radius, int rings, int segments) {
  SkinFile skin;
  Joint root;
  root.name = "Root";
  root.bind = kIdentity;
  skin.joints.push_back(root);
  const float pi = 3.14159265f;
  for (int ring = 1; ring < rings; ++ring) {
    const float polar = pi * float(ring) / float(rings);
    for (int segment = 0; segment < segments; ++segment) {
      const float around = 2.0f * pi * float(segment) / float(segments);
      const float n[3] = {std::sin(polar) * std::cos(around), std::sin(polar) * std::sin(around),
                          std::cos(polar)};
      for (int k = 0; k < 3; ++k) {
        skin.positions.push_back(n[k] * radius);
        skin.normals.push_back(n[k]);
      }
      Influence influence;
      influence.weights = {1.0f, 0.0f, 0.0f, 0.0f};
      skin.influences.push_back(influence);
    }
  }
  return skin;
}

float mean_radius(const std::vector<float>& positions) {
  float sum = 0.0f;
  const std::size_t count = positions.size() / 3;
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    const float* p = &positions[vertex * 3];
    sum += std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
  }
  return sum / float(count);
}

}  // namespace

KCD2S_TEST(refit, reads_joints_positions_and_bone_map) {
  SkinFile skin;
  KCD2S_CHECK(read_skin(small_skin(), skin));
  KCD2S_CHECK(skin.joints.size() == 2);
  KCD2S_CHECK(skin.joints[0].name == "Root" && skin.joints[0].parent == -1);
  KCD2S_CHECK(skin.joints[1].name == "Head" && skin.joints[1].parent == 0);
  KCD2S_CHECK(std::fabs(skin.joints[1].bind[11] - 1.5f) < 1e-6f);
  KCD2S_CHECK(skin.positions.size() == 6 && std::fabs(skin.positions[5] - 1.6f) < 1e-6f);
  KCD2S_CHECK(skin.influences.size() == 2);
  KCD2S_CHECK(skin.influences[1].joints[1] == 1);
  KCD2S_CHECK(std::fabs(skin.influences[1].weights[0] - 128.0f / 255.0f) < 1e-6f);
}

KCD2S_TEST(refit, a_copy_changes_only_its_positions) {
  const std::vector<std::uint8_t> bytes = small_skin();
  SkinFile skin;
  KCD2S_CHECK(read_skin(bytes, skin));
  std::vector<float> moved = skin.positions;
  moved[0] = 9.0f;
  const std::vector<std::uint8_t> copy = with_positions(bytes, skin, moved);
  KCD2S_CHECK(copy.size() == bytes.size());
  SkinFile again;
  KCD2S_CHECK(read_skin(copy, again));
  KCD2S_CHECK(again.positions == moved);
  std::size_t differing = 0;
  for (std::size_t at = 0; at < bytes.size(); ++at) {
    differing += bytes[at] != copy[at] ? 1 : 0;
  }
  KCD2S_CHECK(differing <= 4);
  // A model with a place that is not a number is not read.
  moved[0] = std::numeric_limits<float>::quiet_NaN();
  SkinFile broken;
  KCD2S_CHECK(!read_skin(with_positions(bytes, skin, moved), broken));
  // A position list of another size gives nothing.
  KCD2S_CHECK(with_positions(bytes, skin, std::vector<float>(3, 0.0f)).empty());
}

// small_skin with the engine's own vertices (in the other order) and a cloth's data: a word that is
// no link, then the link between its two vertices.
std::vector<std::uint8_t> small_cloth() {
  const std::vector<std::uint8_t> skin = small_skin();
  const std::size_t added = 3 * 16;
  std::vector<std::uint8_t> bytes(skin.begin(), skin.begin() + 16 + 3 * 16);
  bytes.resize(bytes.size() + added, 0);
  bytes.insert(bytes.end(), skin.begin() + 16 + 3 * 16, skin.end());
  put_u32(bytes, 8, 6);
  for (std::size_t index = 0; index < 3; ++index) {
    std::uint32_t offset = 0;
    std::memcpy(&offset, &bytes[16 + index * 16 + 12], sizeof(offset));
    put_u32(bytes, 16 + index * 16 + 12, offset + std::uint32_t(added));
  }
  const std::size_t sizes[3] = {32 + 2 * 64, 2 * 2, 12 + 12};
  const std::uint16_t types[3] = {0x2005, 0x2006, 0x101A};
  for (std::size_t index = 0; index < 3; ++index) {
    const std::size_t entry = 16 + (3 + index) * 16;
    put_u16(bytes, entry, types[index]);
    put_u32(bytes, entry + 8, std::uint32_t(sizes[index]));
    put_u32(bytes, entry + 12, std::uint32_t(bytes.size()));
    bytes.resize(bytes.size() + sizes[index], 0);
  }
  const std::size_t map = bytes.size() - 24 - 4;
  put_u16(bytes, map, 1);
  put_u16(bytes, map + 2, 0);
  const std::size_t link = bytes.size() - 12;
  put_u32(bytes, link - 12, 0);
  put_u32(bytes, link - 8, 1);
  put_f32(bytes, link - 4, 77.0f);
  put_u32(bytes, link, 0);
  put_u32(bytes, link + 4, 1);
  put_f32(bytes, link + 8, 0.01f + 0.04f + 1.69f);
  return bytes;
}

KCD2S_TEST(refit, a_cloth_keeps_its_links_and_inner_vertices_in_step) {
  const std::vector<std::uint8_t> bytes = small_cloth();
  SkinFile skin;
  KCD2S_CHECK(read_skin(bytes, skin));
  const std::vector<float> moved = {0.0f, 0.0f, 0.0f, 0.0f, 3.0f, 4.0f};
  const std::vector<std::uint8_t> copy = with_positions(bytes, skin, moved);
  KCD2S_CHECK(copy.size() == bytes.size());
  float link = 0.0f;
  std::memcpy(&link, &copy[copy.size() - 4], sizeof(link));
  KCD2S_CHECK(std::fabs(link - 25.0f) < 1e-4f);
  // What is no link of these vertices stays.
  float other = 0.0f;
  std::memcpy(&other, &copy[copy.size() - 16], sizeof(other));
  KCD2S_CHECK(other == 77.0f);
  const std::size_t inner = copy.size() - 24 - 4 - 2 * 64;
  float height = 0.0f;
  std::memcpy(&height, &copy[inner + 12 + 8], sizeof(height));
  KCD2S_CHECK(height == 4.0f);
  std::memcpy(&height, &copy[inner + 64 + 12 + 8], sizeof(height));
  KCD2S_CHECK(height == 0.0f);
}

KCD2S_TEST(refit, not_a_chunk_file_is_refused) {
  SkinFile skin;
  KCD2S_CHECK(!read_skin(std::vector<std::uint8_t>(64, 0), skin));
  std::vector<std::uint8_t> bytes = small_skin();
  put_u32(bytes, 4, 0x745);
  KCD2S_CHECK(!read_skin(bytes, skin));
}

KCD2S_TEST(refit, carry_follows_her_joints_and_the_nearest_ancestor) {
  std::vector<Joint> piece(3);
  piece[0].name = "Root";
  piece[0].bind = kIdentity;
  piece[1].name = "Head";
  piece[1].parent = 0;
  piece[1].bind = kIdentity;
  piece[1].bind[11] = 1.6f;
  piece[2].name = "strap";
  piece[2].parent = 1;
  piece[2].bind = kIdentity;
  std::vector<Joint> hers(2);
  hers[0].name = "Root";
  hers[0].bind = kIdentity;
  hers[1].name = "Head";
  hers[1].parent = 0;
  hers[1].bind = kIdentity;
  hers[1].bind[11] = 1.5f;
  const Carried carry_result = carry(piece, hers);
  const std::vector<Matrix34>& carried = carry_result.moves;
  KCD2S_CHECK(std::fabs(carried[0][11]) < 1e-6f);
  // Her head is 10 cm lower: what hangs on the head comes down with it, the strap too.
  KCD2S_CHECK(std::fabs(carried[1][11] + 0.1f) < 1e-5f);
  KCD2S_CHECK(std::fabs(carried[2][11] + 0.1f) < 1e-5f);
}

KCD2S_TEST(refit, a_piece_follows_the_smaller_body) {
  // His body a sphere of 20 cm, hers of 15 cm, the piece 3 cm off his.
  const SkinFile his = sphere(0.20f, 24, 48);
  const SkinFile hers_body = sphere(0.15f, 24, 48);
  const SkinFile piece = sphere(0.23f, 12, 24);
  std::vector<Joint> her_joints = his.joints;
  BodyField field;
  FieldSettings settings;
  settings.reach = 0.10f;
  KCD2S_CHECK(field.build(his, her_joints, hers_body, settings));
  const std::vector<float> fitted = fit(piece, carry(piece.joints, her_joints), field);
  KCD2S_CHECK(fitted.size() == piece.positions.size());
  // It keeps its 3 cm off her body, give or take the mesh's own spacing.
  KCD2S_CHECK(std::fabs(mean_radius(fitted) - 0.18f) < 0.01f);
}

KCD2S_TEST(refit, a_piece_is_written_where_her_joints_rest) {
  // Her only joint rests 10 cm lower than his; her body has his shape around it.
  const SkinFile his = sphere(0.20f, 24, 48);
  const SkinFile piece = sphere(0.23f, 12, 24);
  std::vector<Joint> her_joints = his.joints;
  her_joints[0].bind[11] = -0.1f;
  SkinFile her_body = his;
  for (std::size_t at = 2; at < her_body.positions.size(); at += 3) {
    her_body.positions[at] -= 0.1f;
  }
  BodyField field;
  KCD2S_CHECK(field.build(his, her_joints, her_body));
  const std::vector<float> fitted = fit(piece, carry(piece.joints, her_joints), field);
  KCD2S_CHECK(fitted.size() == piece.positions.size());
  // The whole piece comes down with the joint, and keeps its shape.
  for (std::size_t at = 0; at < fitted.size(); at += 3) {
    KCD2S_CHECK(std::fabs(fitted[at] - piece.positions[at]) < 0.005f);
    KCD2S_CHECK(std::fabs(fitted[at + 1] - piece.positions[at + 1]) < 0.005f);
    KCD2S_CHECK(std::fabs(fitted[at + 2] - (piece.positions[at + 2] - 0.1f)) < 0.005f);
  }
}

KCD2S_TEST(refit, far_from_the_body_nothing_moves) {
  const SkinFile his = sphere(0.20f, 16, 32);
  const SkinFile hers_body = sphere(0.15f, 16, 32);
  const SkinFile piece = sphere(0.60f, 6, 12);
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, hers_body));
  const std::vector<float> fitted = fit(piece, carry(piece.joints, his.joints), field);
  KCD2S_CHECK(fitted == piece.positions);
}

namespace {

// A body 20 cm thick along the height axis from 0 to 1 m on two joints: "Hips" below the middle
// and "Spine" above it, blended over 20 cm.
SkinFile column(float radius) {
  SkinFile skin;
  for (const char* name : {"Hips", "Spine"}) {
    Joint joint;
    joint.name = name;
    joint.bind = kIdentity;
    skin.joints.push_back(joint);
  }
  for (int row = 0; row <= 50; ++row) {
    const float height = float(row) / 50.0f;
    const float upper = std::min(std::max((height - 0.4f) / 0.2f, 0.0f), 1.0f);
    for (int segment = 0; segment < 32; ++segment) {
      const float around = 6.2831853f * float(segment) / 32.0f;
      const float n[3] = {std::cos(around), std::sin(around), 0.0f};
      for (int k = 0; k < 3; ++k) {
        skin.positions.push_back(k == 2 ? height : n[k] * radius);
        skin.normals.push_back(n[k]);
      }
      Influence influence;
      influence.joints = {0, 1, 0, 0};
      influence.weights = {1.0f - upper, upper, 0.0f, 0.0f};
      skin.influences.push_back(influence);
    }
  }
  return skin;
}

}  // namespace

KCD2S_TEST(refit, cloth_on_joints_of_its_own_joins_the_rest_without_a_step) {
  const SkinFile his = column(0.10f);
  // Her hips stand 4 cm further back and her spine 1 cm; her body has his shape.
  std::vector<Joint> her_joints = his.joints;
  her_joints[0].bind[7] = 0.04f;
  her_joints[1].bind[7] = 0.01f;
  SkinFile her_body = his;
  for (std::size_t vertex = 0; vertex < her_body.positions.size() / 3; ++vertex) {
    const Influence& influence = his.influences[vertex];
    her_body.positions[vertex * 3 + 1] +=
        0.04f * influence.weights[0] + 0.01f * influence.weights[1];
  }
  BodyField field;
  KCD2S_CHECK(field.build(his, her_joints, her_body));
  // A coat 2 cm off him: above 0.45 m held by the spine, below it by a joint of the cloth.
  SkinFile coat = column(0.12f);
  Joint cloth;
  cloth.name = "vcloth_joint_0";
  cloth.parent = 0;
  cloth.bind = kIdentity;
  coat.joints.push_back(cloth);
  for (std::size_t vertex = 0; vertex < coat.influences.size(); ++vertex) {
    coat.influences[vertex].joints = {std::uint16_t(coat.positions[vertex * 3 + 2] > 0.45f ? 1 : 2),
                                      0, 0, 0};
    coat.influences[vertex].weights = {1.0f, 0.0f, 0.0f, 0.0f};
  }
  const Carried carried = carry(coat.joints, her_joints);
  KCD2S_CHECK(carried.hers[1] && !carried.hers[2]);
  const std::vector<float> fitted = fit(coat, carried, field);
  KCD2S_CHECK(fitted.size() == coat.positions.size());
  for (std::size_t vertex = 32; vertex < coat.influences.size(); ++vertex) {
    // Each row stands 2 cm above the one below it and moves at most 1 cm against it.
    const float back = fitted[vertex * 3 + 1] - coat.positions[vertex * 3 + 1];
    const std::size_t below = vertex - 32;
    const float back_below = fitted[below * 3 + 1] - coat.positions[below * 3 + 1];
    KCD2S_CHECK(std::fabs(back - back_below) < 0.01f);
  }
  // The hem goes with the hips.
  KCD2S_CHECK(std::fabs(fitted[1] - coat.positions[1] - 0.04f) < 0.005f);
}

KCD2S_TEST(refit, nothing_that_lay_off_him_ends_inside_her) {
  const SkinFile his = column(0.10f);
  // She is 3 cm wider in a band the field, told to look no further than 1 cm, does not see.
  SkinFile hers = column(0.13f);
  BodyField field;
  FieldSettings settings;
  settings.reach = 0.01f;
  SkinFile her_body = his;
  for (std::size_t vertex = 0; vertex < her_body.positions.size() / 3; ++vertex) {
    const float height = her_body.positions[vertex * 3 + 2];
    if (height > 0.4f && height < 0.6f) {
      std::copy_n(&hers.positions[vertex * 3], 3, &her_body.positions[vertex * 3]);
    }
  }
  KCD2S_CHECK(field.build(his, his.joints, her_body, settings));
  const SkinFile shirt = column(0.105f);
  const std::vector<float> fitted = fit(shirt, carry(shirt.joints, his.joints), field);
  for (std::size_t vertex = 0; vertex < fitted.size() / 3; ++vertex) {
    const float height = shirt.positions[vertex * 3 + 2];
    const float radius = std::hypot(fitted[vertex * 3], fitted[vertex * 3 + 1]);
    if (height > 0.42f && height < 0.58f) {
      KCD2S_CHECK(radius > 0.133f);
    }
    if (height < 0.3f || height > 0.7f) {
      KCD2S_CHECK(std::fabs(radius - 0.105f) < 0.006f);
    }
  }
}

KCD2S_TEST(refit, a_piece_tighter_than_the_hidden_body_comes_out_in_order) {
  const SkinFile hers = column(0.10f);
  const SkinFile his = column(0.12f);
  BodyField field;
  KCD2S_CHECK(field.build(hers, hers.joints, his));
  // The body she hides under the dress stands out 2 cm through its lining and 1 cm through the
  // rest.
  float before = 0.12f;
  for (const float radius : {0.08f, 0.09f, 0.105f}) {
    const SkinFile layer = column(radius);
    const std::vector<float> fitted = fit(layer, carry(layer.joints, hers.joints), field);
    float nearest = 1.0f;
    float farthest = 0.0f;
    for (std::size_t vertex = 0; vertex < fitted.size() / 3; ++vertex) {
      const float off = std::hypot(fitted[vertex * 3], fitted[vertex * 3 + 1]);
      nearest = std::min(nearest, off);
      farthest = std::max(farthest, off);
    }
    KCD2S_CHECK(nearest > before);
    before = farthest;
  }
  KCD2S_CHECK(before < 0.14f);
  // What lies deep inside stays there.
  const SkinFile inside = column(0.03f);
  const std::vector<float> fitted = fit(inside, carry(inside.joints, hers.joints), field);
  KCD2S_CHECK(std::hypot(fitted[0], fitted[1]) < 0.06f);
}

KCD2S_TEST(refit, a_hood_lies_as_the_shoulders_lie) {
  const SkinFile his = column(0.10f);
  std::vector<Joint> her_joints = his.joints;
  her_joints[0].bind[11] = -0.08f;
  her_joints[1].bind[11] = -0.12f;
  SkinFile her_body = his;
  for (std::size_t vertex = 0; vertex < her_body.positions.size() / 3; ++vertex) {
    her_body.positions[vertex * 3 + 2] -=
        0.08f * his.influences[vertex].weights[0] + 0.12f * his.influences[vertex].weights[1];
  }
  BodyField field;
  KCD2S_CHECK(field.build(his, her_joints, her_body));
  // It lies 2 cm off the lower body but hangs on the joint of the upper one.
  SkinFile hood = column(0.12f);
  for (Influence& influence : hood.influences) {
    influence.weights = {0.0f, 1.0f, 0.0f, 0.0f};
  }
  const Carried carried = carry(hood.joints, her_joints);
  const std::vector<float> worn = fit(hood, carried, field, Worn::Hood);
  KCD2S_CHECK(std::fabs(worn[2] - hood.positions[2] + 0.08f) < 0.005f);
  const std::vector<float> hanging = fit(hood, carried, field);
  KCD2S_CHECK(std::fabs(hanging[2] - hood.positions[2] + 0.12f) < 0.005f);
}

KCD2S_TEST(refit, a_hood_stays_over_the_clothes_under_it) {
  const SkinFile his = column(0.10f);
  // She is 2 cm wider in a band the field, told to look no further than 1 cm, does not see.
  const SkinFile wider = column(0.12f);
  SkinFile her_body = his;
  for (std::size_t vertex = 0; vertex < her_body.positions.size() / 3; ++vertex) {
    const float height = her_body.positions[vertex * 3 + 2];
    if (height > 0.4f && height < 0.6f) {
      std::copy_n(&wider.positions[vertex * 3], 3, &her_body.positions[vertex * 3]);
    }
  }
  BodyField field;
  FieldSettings settings;
  settings.reach = 0.01f;
  KCD2S_CHECK(field.build(his, his.joints, her_body, settings));
  const SkinFile hood = column(0.125f);
  const Carried carried = carry(hood.joints, his.joints);
  const std::vector<float> over = fit(hood, carried, field, Worn::Hood);
  const std::vector<float> bare = fit(hood, carried, field);
  for (std::size_t vertex = 0; vertex < over.size() / 3; ++vertex) {
    const float height = hood.positions[vertex * 3 + 2];
    if (height > 0.42f && height < 0.58f) {
      KCD2S_CHECK(std::hypot(over[vertex * 3], over[vertex * 3 + 1]) > 0.142f);
      KCD2S_CHECK(std::hypot(bare[vertex * 3], bare[vertex * 3 + 1]) < 0.135f);
    }
  }
}

namespace {

// The skin with all a drawn mesh has: normals, triangles and one material.
std::vector<std::uint8_t> drawn_skin(const SkinFile& skin,
                                     const std::vector<std::uint16_t>& triangles) {
  const std::vector<std::uint8_t> bytes = skin_bytes(skin);
  std::vector<Chunk> chunks;
  read_chunks(bytes, chunks);
  std::vector<cut::FileChunk> drawn;
  for (const Chunk& chunk : chunks) {
    const auto from = bytes.begin() + std::ptrdiff_t(chunk.offset);
    drawn.push_back({chunk.type, 0x800, 0, {from, from + std::ptrdiff_t(chunk.size)}});
  }
  const auto stream = [&](std::uint32_t type, std::size_t count, std::size_t size,
                          const void* data) {
    std::vector<std::uint8_t> chunk(24 + count * size, 0);
    put_u32(chunk, 4, type);
    put_u32(chunk, 8, std::uint32_t(count));
    put_u32(chunk, 12, std::uint32_t(size));
    std::memcpy(&chunk[24], data, count * size);
    drawn.push_back({0x1016, 0x801, 0, chunk});
  };
  const std::size_t count = skin.influences.size();
  stream(1, count, 12, skin.normals.data());
  stream(5, triangles.size(), 2, triangles.data());
  drawn.push_back({0x1000, 0x802, 0, std::vector<std::uint8_t>(140, 0)});
  std::vector<std::uint8_t> material(16 + 36, 0);
  put_u32(material, 4, 1);
  put_u32(material, 16 + 4, std::uint32_t(triangles.size()));
  put_u32(material, 16 + 12, std::uint32_t(count));
  drawn.push_back({0x1017, 0x800, 0, material});
  return cut::chunk_file(drawn);
}

}  // namespace

KCD2S_TEST(refit, the_normals_of_a_piece_turn_with_its_surface) {
  // An upright square of simulated cloth that faces y. Its lower edge goes out as far as it is
  // high.
  SkinFile piece;
  piece.joints = {{"Root", -1, kIdentity}, {"vcloth_0", 0, kIdentity}};
  piece.positions = {0, 0, 1, 0.1f, 0, 1, 0, 0, 1.1f, 0.1f, 0, 1.1f};
  for (int vertex = 0; vertex < 4; ++vertex) {
    piece.normals.insert(piece.normals.end(), {0, 1, 0});
    piece.influences.push_back({{1, 0, 0, 0}, {1.0f, 0.0f, 0.0f, 0.0f}});
  }
  SimulatedMesh simulated;
  simulated.before = {{0, 0, 1}, {0.1f, 0, 1}, {0, 0, 1.1f}, {0.1f, 0, 1.1f}};
  simulated.after = {{0, 0.1f, 1}, {0.1f, 0.1f, 1}, {0, 0, 1.1f}, {0.1f, 0, 1.1f}};
  const SkinFile body = sphere(0.20f, 24, 48);
  BodyField field;
  KCD2S_CHECK(field.build(body, body.joints, body));
  const std::vector<std::uint8_t> bytes = drawn_skin(piece, {0, 2, 1, 1, 2, 3});
  SkinFile fitted;
  KCD2S_CHECK(read_skin(fit_piece(bytes, body.joints, field, FitOptions{}, simulated), fitted));
  KCD2S_CHECK(fitted.normals.size() == piece.normals.size());
  for (std::size_t at = 0; at + 2 < fitted.normals.size(); at += 3) {
    KCD2S_CHECK(std::fabs(fitted.normals[at]) < 1e-2f);
    KCD2S_CHECK(std::fabs(fitted.normals[at + 1] - std::sqrt(0.5f)) < 1e-2f);
    KCD2S_CHECK(std::fabs(fitted.normals[at + 2] - std::sqrt(0.5f)) < 1e-2f);
  }
}

KCD2S_TEST(refit, the_joints_of_a_cloth_go_with_its_simulated_vertices) {
  // small_skin's second joint is one she lacks and lies on the simulated mesh's second vertex.
  std::vector<std::uint8_t> bytes = small_skin();
  const std::size_t bones = 16 + 3 * 16 + 32;
  const std::size_t second = bones + 584;
  std::memcpy(&bytes[second + 312], "vcloth_0", 8);
  put_f32(bytes, second + 264 + 11 * 4, 1.6f);
  // Its inverse: turned a quarter about the height axis, so the shift is turned as well.
  const Matrix34 bind = {0, -1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1.6f};
  const Matrix34 inverse = {0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1, -1.6f};
  std::memcpy(&bytes[second + 264], bind.data(), sizeof(bind));
  std::memcpy(&bytes[second + 216], inverse.data(), sizeof(inverse));
  const SkinFile his = sphere(0.20f, 24, 48);
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, his));
  SimulatedMesh simulated;
  simulated.before = {{0.0f, 0.0f, 1.6f}, {0.0f, 0.02f, 1.6f}};
  simulated.after = {{0.03f, 0.01f, 1.5f}, {0.0f, 0.0f, 0.0f}};
  const std::vector<std::uint8_t> fitted =
      fit_piece(bytes, his.joints, field, FitOptions{}, simulated);
  SkinFile skin;
  KCD2S_CHECK(read_skin(fitted, skin));
  KCD2S_CHECK(skin.joints[0].bind == kIdentity);
  KCD2S_CHECK(std::fabs(skin.joints[1].bind[3] - 0.03f) < 1e-5f);
  KCD2S_CHECK(std::fabs(skin.joints[1].bind[7] - 0.01f) < 1e-5f);
  KCD2S_CHECK(std::fabs(skin.joints[1].bind[11] - 1.5f) < 1e-5f);
  // The mesh's second vertex hangs on that joint by half and goes that far with the simulated mesh.
  SimulatedMesh still = simulated;
  still.after = still.before;
  SkinFile unmoved;
  KCD2S_CHECK(read_skin(fit_piece(bytes, his.joints, field, FitOptions{}, still), unmoved));
  KCD2S_CHECK(std::fabs(skin.positions[3] - unmoved.positions[3] - 0.03f * 127.0f / 255.0f) <
              1e-3f);
  KCD2S_CHECK(std::fabs(skin.positions[5] - unmoved.positions[5] + 0.1f * 127.0f / 255.0f) < 1e-3f);
  KCD2S_CHECK(skin.positions[0] == unmoved.positions[0]);
  Matrix34 back{};
  std::memcpy(back.data(), &fitted[second + 216], sizeof(back));
  KCD2S_CHECK(std::fabs(back[3] + 0.01f) < 1e-5f);
  KCD2S_CHECK(std::fabs(back[7] - 0.03f) < 1e-5f);
  KCD2S_CHECK(std::fabs(back[11] + 1.5f) < 1e-5f);

  // The simulated file itself: each joint goes with its own vertex.
  SimulatedMesh own;
  FitOptions options;
  options.is_simulated = true;
  KCD2S_CHECK(!fit_piece(bytes, his.joints, field, options, own).empty());
  KCD2S_CHECK(own.before.size() == 2 && own.after.size() == 2);
}

KCD2S_TEST(refit, a_skirt_is_drawn_wider_from_its_top_down) {
  std::vector<std::uint8_t> bytes = small_skin();
  const std::size_t bones = 16 + 3 * 16 + 32;
  std::memcpy(&bytes[bones + 584 + 312], "vcloth_0", 8);
  const std::size_t map = bytes.size() - 24;
  // Both vertices hang on a joint of the cloth, the first 1.3 m lower and to the side.
  put_u16(bytes, map, 1);
  const SkinFile his = sphere(0.20f, 24, 48);
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, his));
  SimulatedMesh simulated;
  simulated.before = simulated.after = {{0.0f, 0.0f, 1.6f}, {0.1f, 0.2f, 0.3f}};
  FitOptions options;
  options.skirt_room = 0.02f;
  SkinFile skin;
  KCD2S_CHECK(read_skin(fit_piece(bytes, his.joints, field, options, simulated), skin));
  const float out = std::hypot(skin.positions[0] - 0.1f, skin.positions[1] - 0.2f);
  KCD2S_CHECK(std::fabs(out - 0.02f) < 1e-4f);
  KCD2S_CHECK(std::fabs(skin.positions[0] - 0.1f - 0.02f / std::sqrt(5.0f)) < 1e-4f);
  KCD2S_CHECK(skin.positions[2] == 0.3f);
  KCD2S_CHECK(std::fabs(skin.positions[3]) < 1e-6f && std::fabs(skin.positions[4]) < 1e-6f);

  // Under armour it is widened as much at the thighs, but drawn in beside the armour.
  options.under_armour = true;
  KCD2S_CHECK(read_skin(fit_piece(bytes, his.joints, field, options, simulated), skin));
  KCD2S_CHECK(std::fabs(std::hypot(skin.positions[0] - 0.1f, skin.positions[1] - 0.2f) - 0.02f) <
              1e-4f);
  // Half of the top hangs on the cloth.
  KCD2S_CHECK(std::fabs(std::hypot(skin.positions[3], skin.positions[4]) - 0.003f) < 1e-4f);
  KCD2S_CHECK(skin.positions[3] > 0.0f && skin.positions[4] > 0.0f);
}

KCD2S_TEST(refit, a_pouch_keeps_its_size_and_hangs_outside_her_wider_hips) {
  const SkinFile his = column(0.10f);
  const SkinFile hers = column(0.13f);
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, hers));
  // 4 cm thick, 2 cm off him, 20 cm down from just under its joint, with a loop held by the hips.
  SkinFile piece = his;
  piece.positions.clear();
  piece.influences.clear();
  piece.joints.push_back({"pouch_01", 0, kIdentity});
  // Its axis points down and, by 0.6 to 0.8, out.
  piece.joints.back().bind = {0.6f, 0.8f, 0, 0.13f, 0, 0, 1, 0, -0.8f, 0.6f, 0, 0.34f};
  piece.joints.push_back({"pouch_02_end", 2, piece.joints.back().bind});
  const auto add = [&](float x, float y, float z, std::uint16_t joint) {
    piece.positions.insert(piece.positions.end(), {x, y, z});
    piece.influences.push_back({{joint, 0, 0, 0}, {1.0f, 0.0f, 0.0f, 0.0f}});
  };
  for (int row = 0; row <= 10; ++row) {
    for (const float side : {-0.03f, 0.0f, 0.03f}) {
      add(0.12f, side, 0.32f - 0.02f * float(row), 2);
      add(0.16f, side, 0.32f - 0.02f * float(row), 3);
    }
  }
  add(0.101f, 0.0f, 0.36f, 0);
  const Carried carried = carry(piece.joints, his.joints);
  std::vector<float> places = fit(piece, carried, field, Worn::Clothes);
  const std::vector<float> loop(places.end() - 3, places.end());
  const std::vector<Swing> swings = {{"Pouch_01", {1.0f, 0.0f, 0.0f}}};
  const auto shifts = hang(piece, carried, field, 0.02f, swings, places);
  KCD2S_CHECK(!shifts[0] && !shifts[1] && shifts[2] && shifts[3]);
  KCD2S_CHECK(joints_of_belt(piece.joints, carried) ==
              (std::vector<bool>{false, false, true, true}));
  KCD2S_CHECK(std::equal(loop.begin(), loop.end(), places.end() - 3));
  for (std::size_t row = 0; row <= 10; ++row) {
    const float* inner = &places[(row * 6 + 2) * 3];
    const float* outer = inner + 3;
    KCD2S_CHECK(std::fabs(outer[0] - inner[0] - 0.04f) < 0.001f);
    // As far off her as it was off him at its joint, with the room of a skirt further down.
    KCD2S_CHECK(inner[0] > 0.15f - 0.002f && inner[0] < 0.178f);
  }
  KCD2S_CHECK(places[(10 * 6 + 2) * 3] > 0.168f);
  KCD2S_CHECK(shifts[2]->shift[0] > 0.028f && shifts[2]->shift[0] < 0.04f);
  // Turned upright, so that its weight does not swing it to her.
  const std::array<float, 9>& turn = shifts[2]->turn;
  KCD2S_CHECK(std::fabs(turn[0] * 0.6f - turn[2] * 0.8f) < 1e-5f);
  KCD2S_CHECK(std::fabs(turn[3] * 0.6f - turn[5] * 0.8f) < 1e-5f);
  KCD2S_CHECK(std::fabs(turn[6] * 0.6f - turn[8] * 0.8f + 1.0f) < 1e-5f);
  // One that does not swing stays as it was.
  KCD2S_CHECK(shifts[3]->turn == JointMove{}.turn);
}

KCD2S_TEST(refit, an_axis_goes_with_the_rotation_of_its_joint) {
  // A quarter turn about z.
  const float half = std::sqrt(0.5f);
  const auto turned = turned_axis({0.4f, 0.0f, 0.0f}, {0.0f, 0.0f, half, half});
  KCD2S_CHECK(turned && std::fabs((*turned)[0]) < 1e-5f && std::fabs((*turned)[1] - 1.0f) < 1e-5f);
  KCD2S_CHECK(!turned_axis({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}));
}

KCD2S_TEST(refit, a_vertex_of_two_pouches_does_not_depend_on_their_order) {
  const SkinFile his = column(0.10f);
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, column(0.13f)));
  SkinFile piece = his;
  piece.positions.clear();
  piece.influences.clear();
  for (const char* name : {"pouch_01", "satchel_01"}) {
    piece.joints.push_back({name, 0, kIdentity});
    piece.joints.back().bind[11] = 0.34f;
  }
  for (int row = 0; row <= 10; ++row) {
    const float height = 0.32f - 0.02f * float(row);
    piece.positions.insert(piece.positions.end(), {0.12f, 0.0f, height, 0.0f, 0.12f, height});
    piece.influences.push_back({{2, 0, 0, 0}, {1.0f, 0.0f, 0.0f, 0.0f}});
    piece.influences.push_back({{3, 0, 0, 0}, {1.0f, 0.0f, 0.0f, 0.0f}});
  }
  piece.positions.insert(piece.positions.end(), {0.09f, 0.09f, 0.2f});
  piece.influences.push_back({{2, 3, 0, 0}, {0.5f, 0.5f, 0.0f, 0.0f}});
  SkinFile turned = piece;
  for (Influence& influence : turned.influences) {
    for (std::uint16_t& joint : influence.joints) {
      joint = joint == 2 ? 3 : joint == 3 ? 2 : joint;
    }
  }
  const Carried carried = carry(piece.joints, his.joints);
  std::vector<float> places = fit(piece, carried, field, Worn::Clothes);
  std::vector<float> other = places;
  hang(piece, carried, field, 0.02f, {}, places);
  hang(turned, carried, field, 0.02f, {}, other);
  for (std::size_t at = 0; at < places.size(); ++at) {
    KCD2S_CHECK(std::fabs(places[at] - other[at]) < 1e-5f);
  }
}

namespace {

struct Hand {
  float radius;
  float length;
  // Between the fingers' roots, and how far each turns from the one beside it.
  float spacing;
  float spread;
};

constexpr std::size_t kRound = 12;
constexpr std::size_t kRows = 14;

// Four fingers along the height axis, closed at their tips, `off` out of the skin.
SkinFile fingers_of_hand(const Hand& hand, float off) {
  SkinFile skin;
  skin.joints.push_back({"LeftHand", -1, kIdentity});
  for (const char* name :
       {"LeftHandIndex1", "LeftHandMiddle1", "LeftHandRing1", "LeftHandPinky1"}) {
    const float place = float(skin.joints.size()) - 2.5f;
    const float c = std::cos(place * hand.spread);
    const float s = std::sin(place * hand.spread);
    const Matrix34 bind = {c, 0, s, place * hand.spacing, 0, 1, 0, 0, -s, 0, c, 0.04f};
    const auto joint = std::uint16_t(skin.joints.size());
    skin.joints.push_back({name, 0, bind});
    for (std::size_t vertex = 0; vertex < (kRows + 1) * kRound; ++vertex) {
      const float row = float(vertex / kRound) / float(kRows - 4);
      const float tip = std::max(row - 1.0f, 0.0f) * float(kRows - 4) / 4.0f * 1.5f;
      const float around = 6.2831853f * float(vertex % kRound) / float(kRound);
      const float n[3] = {std::cos(tip) * std::cos(around), std::cos(tip) * std::sin(around),
                          std::sin(tip)};
      const float p[3] = {n[0] * (hand.radius + off), n[1] * (hand.radius + off),
                          std::min(row, 1.0f) * hand.length + n[2] * (hand.radius + off)};
      for (std::size_t axis = 0; axis < 3; ++axis) {
        const float* turn = &bind[axis * 4];
        skin.positions.push_back(turn[0] * p[0] + turn[1] * p[1] + turn[2] * p[2] + turn[3]);
        skin.normals.push_back(turn[0] * n[0] + turn[1] * n[1] + turn[2] * n[2]);
      }
      const float held = 0.5f + 0.5f * std::min(p[2] / 0.015f, 1.0f);
      skin.influences.push_back({{joint, 0, 0, 0}, {held, 1.0f - held, 0.0f, 0.0f}});
    }
  }
  return skin;
}

float between(const std::vector<float>& a, std::size_t from, const std::vector<float>& b,
              std::size_t to) {
  return std::hypot(a[from * 3] - b[to * 3], a[from * 3 + 1] - b[to * 3 + 1],
                    a[from * 3 + 2] - b[to * 3 + 2]);
}

}  // namespace

KCD2S_TEST(refit, a_glove_keeps_to_its_own_fingers) {
  const Hand his{0.0095f, 0.075f, 0.021f, 0.02f};
  const Hand hers{0.0075f, 0.072f, 0.0175f, 0.09f};
  const SkinFile her_hand = fingers_of_hand(hers, 0.0f);
  BodyField field;
  KCD2S_CHECK(field.build(fingers_of_hand(his, 0.0f), her_hand.joints, her_hand));
  const SkinFile glove = fingers_of_hand(his, 0.002f);
  const std::vector<float> fitted = fit(glove, carry(glove.joints, her_hand.joints), field);
  KCD2S_CHECK(fitted.size() == glove.positions.size());
  // It ends about where the same glove made for her would lie, no finger swollen or stretched.
  const SkinFile made_for_her = fingers_of_hand(hers, 0.002f);
  for (std::size_t vertex = 0; vertex < fitted.size() / 3; ++vertex) {
    KCD2S_CHECK(between(fitted, vertex, made_for_her.positions, vertex) < 0.006f);
    const std::size_t ring = vertex / kRound * kRound;
    const std::size_t next = ring + (vertex + 1) % kRound;
    KCD2S_CHECK(between(fitted, vertex, fitted, next) <
                2.0f * between(glove.positions, vertex, glove.positions, next));
  }
}

KCD2S_TEST(refit, a_shoe_keeps_its_shape_and_the_room_before_her_toes) {
  // A foot from the heel to the toes, the ankle above its back.
  const auto foot = [](float size, float around) {
    SkinFile skin = sphere(1.0f, 12, 16);
    skin.joints[0].name = "LeftFoot";
    skin.joints[0].bind[11] = 0.09f * size;
    const float half[3] = {0.05f * size, 0.13f * size, 0.05f * size};
    for (std::size_t at = 0; at < skin.positions.size(); ++at) {
      const float centre = at % 3 == 2 ? 0.05f * size : 0.0f;
      skin.positions[at] = centre + skin.positions[at] * half[at % 3] * around;
    }
    return skin;
  };
  const SkinFile hers = foot(0.8f, 1.0f);
  BodyField field;
  KCD2S_CHECK(field.build(foot(1.0f, 1.0f), hers.joints, hers));
  const SkinFile shoe = foot(1.0f, 1.1f);
  const std::vector<float> fitted = fit(shoe, carry(shoe.joints, hers.joints), field, Worn::Shoe);
  const SkinFile made_for_her = foot(0.8f, 1.1f);
  KCD2S_CHECK_EQ(fitted.size(), made_for_her.positions.size());
  for (std::size_t vertex = 0; vertex < fitted.size() / 3; ++vertex) {
    KCD2S_CHECK(between(fitted, vertex, made_for_her.positions, vertex) < 0.002f);
  }
}

namespace {

// The size of a head: a skull `skull` wide above ears `ears` wide, `height` high from the chin at
// `chin` on.
struct HeadSize {
  float skull = 0.0f;
  float ears = 0.0f;
  float depth = 0.0f;
  float chin = 0.0f;
  float height = 0.0f;
};

// Rings of a head, `off` metres off its skin. Below the chin its neck goes on, held by the neck;
// the last vertex hangs on a visor of its own.
SkinFile head(const HeadSize& size, float off) {
  SkinFile skin;
  const char* names[] = {"Neck", "Head", "visor"};
  for (int joint = 0; joint < 3; ++joint) {
    Joint one;
    one.name = names[joint];
    one.parent = joint - 1;
    one.bind = kIdentity;
    one.bind[11] = size.chin;
    skin.joints.push_back(one);
  }
  const auto add = [&](const float(&place)[3], const float(&normal)[3], std::uint16_t joint) {
    skin.positions.insert(skin.positions.end(), place, place + 3);
    skin.normals.insert(skin.normals.end(), normal, normal + 3);
    Influence influence;
    influence.joints = {joint, 0, 0, 0};
    influence.weights = {1.0f, 0.0f, 0.0f, 0.0f};
    skin.influences.push_back(influence);
  };
  constexpr int kAround = 48;
  for (int ring = -5; ring <= 20; ++ring) {
    const float up = float(ring) / 20.0f;
    const float width = up < 0.65f ? size.ears : size.skull;
    for (int step = 0; step < kAround; ++step) {
      const float angle = 2.0f * 3.14159265f * float(step) / float(kAround);
      const float normal[3] = {std::cos(angle), std::sin(angle), 0.0f};
      const float place[3] = {normal[0] * (width / 2 + off), normal[1] * (size.depth / 2 + off),
                              size.chin + up * size.height};
      add(place, normal, ring < 0 ? 0 : 1);
    }
  }
  const float place[3] = {0.0f, size.depth / 2 + off, size.chin + size.height / 2};
  const float normal[3] = {0.0f, 1.0f, 0.0f};
  add(place, normal, 2);
  return skin;
}

constexpr HeadSize kHis = {0.155f, 0.172f, 0.19f, 1.50f, 0.23f};
constexpr HeadSize kHers = {0.150f, 0.186f, 0.174f, 1.43f, 0.20f};

}  // namespace

KCD2S_TEST(refit, a_helmet_takes_the_size_of_her_head) {
  const SkinFile hers = head(kHers, 0.0f);
  BodyField field;
  KCD2S_CHECK(field.build(head(kHis, 0.0f), hers.joints, hers));
  std::array<float, 3> place{};
  KCD2S_CHECK(!field.has_heads() && !field.on_her_head({0.0f, 0.0f, 1.6f}, place));
  KCD2S_CHECK(field.add_heads(head(kHis, 0.0f), hers));
  const SkinFile helmet = head(kHis, 0.02f);
  const std::vector<float> fitted =
      fit(helmet, carry(helmet.joints, hers.joints), field, Worn::Hood);
  const SkinFile made_for_her = head(kHers, 0.02f);
  KCD2S_CHECK_EQ(fitted.size(), made_for_her.positions.size());
  for (std::size_t vertex = 0; vertex < fitted.size() / 3; ++vertex) {
    const float up = (made_for_her.positions[vertex * 3 + 2] - kHers.chin) / kHers.height;
    // Between the ears and the skull it goes over from one width to the other.
    if (up >= 0.0f && (up < 0.55f || up > 0.9f)) {
      KCD2S_CHECK(between(fitted, vertex, made_for_her.positions, vertex) < 0.004f);
    }
  }
}

KCD2S_TEST(refit, she_looks_out_of_the_holes_made_for_his_eyes) {
  const auto with_eyes = [](const HeadSize& size, float height) {
    SkinFile skin = head(size, 0.0f);
    for (const char* name : {"m008_eye_left_ext", "m008_eye_right_ext"}) {
      Joint eye;
      eye.name = name;
      eye.parent = 1;
      eye.bind = kIdentity;
      eye.bind[11] = height;
      skin.joints.push_back(eye);
    }
    return skin;
  };
  const SkinFile hers = with_eyes(kHers, 1.55f);
  BodyField field;
  KCD2S_CHECK(field.build(head(kHis, 0.0f), hers.joints, hers));
  KCD2S_CHECK(field.add_heads(with_eyes(kHis, 1.62f), hers));
  const auto height = [&](float his) {
    std::array<float, 3> place{};
    KCD2S_CHECK(field.on_her_head({0.0f, 0.1f, his}, place));
    return place[2];
  };
  KCD2S_CHECK(std::abs(height(1.62f) - 1.55f) < 0.0001f);
  KCD2S_CHECK(std::abs(height(kHis.chin) - kHers.chin) < 0.0001f);
  KCD2S_CHECK(std::abs(height(kHis.chin + kHis.height) - kHers.chin - kHers.height) < 0.0001f);
}

KCD2S_TEST(refit, a_tight_coif_lies_over_her_ears) {
  const SkinFile hers = head(kHers, 0.0f);
  BodyField field;
  KCD2S_CHECK(field.build(head(kHis, 0.0f), hers.joints, hers));
  KCD2S_CHECK(field.add_heads(head(kHis, 0.0f), hers));
  const SkinFile coif = head(kHis, 0.001f);
  const SkinFile mail = head(kHis, 0.008f);
  const std::vector<float> under = fit(coif, carry(coif.joints, hers.joints), field, Worn::Hood);
  const std::vector<float> over = fit(mail, carry(mail.joints, hers.joints), field, Worn::Hood);
  const std::vector<Hold> holds = holds_of(coif);
  for (std::size_t vertex = 0; vertex < holds.size(); ++vertex) {
    if (holds[vertex].head < 1.0f) {
      continue;
    }
    float off = 0.0f;
    float further = 0.0f;
    std::array<float, 3> normal{};
    KCD2S_CHECK(field.off_her_head(
        {under[vertex * 3], under[vertex * 3 + 1], under[vertex * 3 + 2]}, off, normal));
    KCD2S_CHECK(field.off_her_head({over[vertex * 3], over[vertex * 3 + 1], over[vertex * 3 + 2]},
                                   further, normal));
    KCD2S_CHECK(off > 0.004f && further > off);
  }
}

KCD2S_TEST(refit, what_hangs_on_the_head_is_of_the_head) {
  std::vector<Joint> joints(5);
  const char* names[] = {"Neck", "Head", "visor", "HeadEnd", "Spine"};
  const int parents[] = {-1, 0, 1, 1, 0};
  for (std::size_t index = 0; index < joints.size(); ++index) {
    joints[index].name = names[index];
    joints[index].parent = parents[index];
  }
  const std::vector<bool> wanted = {false, true, true, true, false};
  KCD2S_CHECK(joints_of_head(joints) == wanted);
}

KCD2S_TEST(refit, the_joints_of_a_raised_hoods_cloth_go_with_its_simulated_vertices) {
  std::vector<std::uint8_t> bytes = small_skin();
  const std::size_t first = 16 + 3 * 16 + 32;
  const std::size_t second = first + 584;
  std::memcpy(&bytes[first + 312], "Head", 4);
  std::memcpy(&bytes[second + 312], "vcloth_0", 8);
  put_f32(bytes, second + 264 + 11 * 4, 1.6f);
  const SkinFile hers = head(kHers, 0.0f);
  BodyField field;
  KCD2S_CHECK(field.build(head(kHis, 0.0f), hers.joints, hers));
  KCD2S_CHECK(field.add_heads(head(kHis, 0.0f), hers));
  SimulatedMesh simulated;
  simulated.before = {{0.0f, 0.0f, 1.6f}, {0.0f, 0.02f, 1.6f}};
  simulated.after = {{0.03f, 0.01f, 1.5f}, {0.0f, 0.0f, 0.0f}};
  FitOptions options;
  options.worn = Worn::Hood;
  SkinFile hood;
  KCD2S_CHECK(read_skin(fit_piece(bytes, hers.joints, field, options, simulated), hood));
  KCD2S_CHECK(std::fabs(hood.joints[1].bind[3] - 0.03f) < 1e-5f);
  KCD2S_CHECK(std::fabs(hood.joints[1].bind[11] - 1.5f) < 1e-5f);
}

namespace {

struct NeckSize {
  float narrowest = 0.0f;
  float radius = 0.0f;
  float depth = 0.0f;
};

// Rings of a neck `off` metres off its skin, which widens to the shoulders below its narrowest
// place and to the head above it.
SkinFile neck(const NeckSize& size, float off, float lowest = -0.16f, float highest = 0.08f) {
  SkinFile skin;
  const char* names[] = {"Spine4", "Neck", "Head"};
  const float heights[] = {-0.2f, -0.05f, 0.05f};
  for (int joint = 0; joint < 3; ++joint) {
    Joint one;
    one.name = names[joint];
    one.parent = joint - 1;
    one.bind = kIdentity;
    one.bind[7] = size.depth;
    one.bind[11] = size.narrowest + heights[joint];
    skin.joints.push_back(one);
  }
  constexpr int kAround = 48;
  for (float up = lowest; up <= highest + 0.0001f; up += 0.005f) {
    const float widening = up < 0.0f ? 0.6f : 0.3f;
    const float radius = size.radius + widening * std::fabs(up) + off;
    for (int step = 0; step < kAround; ++step) {
      const float angle = 2.0f * 3.14159265f * float(step) / float(kAround);
      const float x = std::cos(angle);
      const float y = std::sin(angle);
      skin.positions.insert(skin.positions.end(),
                            {x * radius, size.depth + y * radius, size.narrowest + up});
      skin.normals.insert(skin.normals.end(), {x, y, 0.0f});
      Influence influence;
      influence.joints = {std::uint16_t(up < -0.08f ? 0 : 1), 0, 0, 0};
      influence.weights = {1.0f, 0.0f, 0.0f, 0.0f};
      skin.influences.push_back(influence);
    }
  }
  return skin;
}

}  // namespace

KCD2S_TEST(refit, a_collar_takes_the_size_of_her_neck) {
  const NeckSize his = {1.50f, 0.062f, 0.02f};
  const NeckSize her = {1.41f, 0.050f, -0.01f};
  const SkinFile hers = neck(her, 0.0f);
  BodyField field;
  KCD2S_CHECK(field.build(neck(his, 0.0f), hers.joints, hers));
  std::array<float, 3> place{};
  float share = 0.0f;
  // Without the skins of the heads there is no neck.
  KCD2S_CHECK(!field.on_her_neck({0.07f, 0.02f, 1.5f}, false, place, share));
  field.add_heads(neck(his, 0.0f), hers);

  // At the narrowest place a point goes to hers, as far off as the necks differ.
  KCD2S_CHECK(field.on_her_neck({0.062f, 0.02f, 1.5f}, false, place, share));
  KCD2S_CHECK(share > 0.99f);
  KCD2S_CHECK(std::fabs(place[0] - 0.05f) < 0.003f && std::fabs(place[1] + 0.01f) < 0.003f);
  KCD2S_CHECK(std::fabs(place[2] - 1.41f) < 0.006f);
  // A lowered hood stands farther off than a collar and gets as much narrower.
  KCD2S_CHECK(field.on_her_neck({0.16f, 0.02f, 1.5f}, true, place, share));
  KCD2S_CHECK(share > 0.99f && std::fabs(place[0] - 0.16f * 0.8f) < 0.006f);
  // The shoulders and the belly do not go with the neck.
  KCD2S_CHECK(!field.on_her_neck({0.2f, 0.02f, 1.5f}, false, place, share));
  KCD2S_CHECK(!field.on_her_neck({0.0f, 0.1f, 1.1f}, false, place, share));

  // It is not pushed wide again: the collar it lies over got narrower too.
  const SkinFile hood = neck(his, 0.04f, -0.05f, 0.0f);
  const std::vector<float> lowered = fit(hood, carry(hood.joints, hers.joints), field, Worn::Hood);
  const std::size_t round = (lowered.size() / 3 / 48 - 1) * 48 * 3;
  const float off = std::hypot(lowered[round], lowered[round + 1] + 0.01f) - 0.05f;
  KCD2S_CHECK(off > 0.028f && off < 0.036f);

  // The collar reaches as far up her neck as it did up his, in the size of the neck, and no
  // vertex of it lies above one that was above it.
  const SkinFile collar = neck(his, 0.01f, -0.10f, 0.04f);
  const std::vector<float> fitted =
      fit(collar, carry(collar.joints, hers.joints), field, Worn::Clothes);
  const std::size_t count = collar.positions.size() / 3;
  const float top = fitted[(count - 1) * 3 + 2];
  KCD2S_CHECK(std::fabs(top - (1.41f + 0.04f * 0.8f)) < 0.008f);
  for (std::size_t vertex = 48; vertex < count; ++vertex) {
    KCD2S_CHECK(fitted[vertex * 3 + 2] > fitted[(vertex - 48) * 3 + 2]);
  }
}

namespace {

// A trunk that goes down to the ankles with one arm beside it, as rings `off` metres off the skin.
SkinFile trunk(float radius, float off) {
  SkinFile skin;
  const char* names[] = {"Hips", "Spine3", "LeftArm", "LeftHand", "LeftLeg", "LeftFoot"};
  const float heights[] = {1.0f, 1.3f, 1.45f, 0.9f, 0.8f, 0.7f};
  const int parents[] = {-1, 0, 1, 2, 0, 4};
  for (int joint = 0; joint < 6; ++joint) {
    Joint one;
    one.name = names[joint];
    one.parent = parents[joint];
    one.bind = kIdentity;
    one.bind[3] = joint == 2 || joint == 3 ? -0.4f : 0.0f;
    one.bind[11] = heights[joint];
    skin.joints.push_back(one);
  }
  constexpr int kAround = 48;
  const auto rings = [&](float middle, float around, std::uint16_t joint) {
    for (int ring = 0; ring <= 80; ++ring) {
      for (int step = 0; step < kAround; ++step) {
        const float angle = 2.0f * 3.14159265f * float(step) / float(kAround);
        const float x = std::cos(angle);
        const float y = std::sin(angle);
        skin.positions.insert(
            skin.positions.end(),
            {middle + x * (around + off), y * (around + off), 0.7f + 0.01f * float(ring)});
        skin.normals.insert(skin.normals.end(), {x, y, 0.0f});
        skin.influences.push_back({{joint, 0, 0, 0}, {1.0f, 0.0f, 0.0f, 0.0f}});
      }
    }
  };
  rings(0.0f, radius, 0);
  rings(-0.4f, radius / 4, 2);
  return skin;
}

}  // namespace

KCD2S_TEST(refit, a_coat_stands_off_a_slimmer_trunk_by_its_size) {
  const SkinFile his = trunk(0.16f, 0.0f);
  const SkinFile hers = trunk(0.12f, 0.0f);
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, hers));
  const auto fitted = [&](float off) {
    const SkinFile coat = trunk(0.16f, off);
    return fit(coat, carry(coat.joints, his.joints), field, Worn::Clothes);
  };
  const std::vector<float> coat = fitted(0.04f);
  const std::vector<float> shirt = fitted(0.02f);
  const auto off_trunk = [](const std::vector<float>& places, std::size_t ring) {
    return std::hypot(places[ring * 48 * 3], places[ring * 48 * 3 + 1]) - 0.12f;
  };
  // At the waist, three quarters of what it was on him, and the layers keep their order.
  KCD2S_CHECK(std::fabs(off_trunk(coat, 45) - 0.03f) < 0.002f);
  KCD2S_CHECK(std::fabs(off_trunk(shirt, 45) - 0.015f) < 0.002f);
  // Far below the hips it hangs as it did.
  KCD2S_CHECK(off_trunk(coat, 5) > 0.036f);
  // The sleeve goes with the arm in the same way.
  const std::size_t sleeve = (81 + 45) * 48 * 3;
  KCD2S_CHECK(std::fabs(coat[sleeve] + 0.4f - 0.03f - 0.03f) < 0.002f);
}

KCD2S_TEST(refit, a_sleeve_is_known_by_what_its_joints_hang_on) {
  SkinFile skin = trunk(0.16f, 0.0f);
  const auto add = [&](const char* name, int parent) {
    Joint one = skin.joints[0];
    one.name = name;
    one.parent = parent;
    skin.joints.push_back(one);
    skin.positions.insert(skin.positions.end(), {0.0f, 0.0f, 1.0f});
    skin.influences.push_back(
        {{std::uint16_t(skin.joints.size() - 1), 0, 0, 0}, {1.0f, 0.0f, 0.0f, 0.0f}});
  };
  add("LeftElbow", 2);
  add("laces", int(skin.joints.size() - 1));
  add("LeftWeaponSheath", 0);
  const std::vector<Hold> holds = holds_of(skin);
  const std::size_t first = holds.size() - 3;
  KCD2S_CHECK(holds[first].arm[0] == 1.0f && holds[first + 1].arm[0] == 1.0f);
  KCD2S_CHECK(holds[first + 2].arm[0] == 0.0f && holds[first + 2].sheath == 1.0f);
}

namespace {

// The mouth and tip lie on the sword, 80 cm apart. The strap joins the scabbard to the hips.
SkinFile scabbard() {
  SkinFile skin;
  skin.joints = {
      {"Hips", -1, kIdentity}, {"LeftWeaponSheath", 0, kIdentity}, {"LeftWeaponEnd", 1, kIdentity}};
  skin.joints[1].bind[11] = 1.0f;
  skin.joints[2].bind[11] = 0.2f;
  skin.positions = {0.1f, 0, 1, 0.1f, 0, 0.2f, 0.1f, 0, 0.9f, 0.1f, 0, 0.95f};
  skin.influences = {
      {{1}, {1.0f}}, {{2}, {1.0f}}, {{0, 1}, {128.0f / 255.0f, 127.0f / 255.0f}}, {{0}, {1.0f}}};
  return skin;
}

// The sword points down in the male slot. The anchor carries it and both skinned joints
// together, here at rest or turned a quarter turn about x. For a skinned joint the male bind
// times the slot correction is the skeleton's own rest. Skinning then divides out that rest.
float scabbard_angle(const SkinFile& fitted, const std::vector<Joint>& rest, bool turned) {
  std::vector<Joint> posed = rest;
  for (std::size_t index : {1, 2}) {
    Joint& joint = posed[index];
    if (turned) {
      for (std::size_t k = 0; k < 4; ++k) {
        const float y = joint.bind[4 + k];
        joint.bind[4 + k] = -joint.bind[8 + k];
        joint.bind[8 + k] = y;
      }
    }
    joint.bind[7] += rest[0].bind[7];
  }
  const Carried palette = carry(rest, posed);
  const auto point = [&](std::size_t vertex) {
    const Matrix34& move = palette.moves[fitted.influences[vertex].joints[0]];
    const float* p = &fitted.positions[vertex * 3];
    std::array<float, 3> place{};
    for (std::size_t row = 0; row < 3; ++row) {
      const float* m = &move[row * 4];
      place[row] = m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3];
    }
    return place;
  };
  const auto mouth = point(0);
  const auto tip = point(1);
  const float x = tip[0] - mouth[0];
  const float y = tip[1] - mouth[1];
  const float z = tip[2] - mouth[2];
  // The attached sword's axis goes from -z to +y.
  const float along = turned ? y : -z;
  const float across = std::hypot(x, turned ? z : y);
  return std::atan2(across, along) * 180.0f / 3.14159265f;
}

}  // namespace

KCD2S_TEST(refit, the_scabbard_follows_the_sword_at_rest_and_on_a_turned_anchor) {
  const SkinFile piece = scabbard();
  std::vector<Joint> hers = piece.joints;
  hers[0].bind[7] = 0.1f;
  // Her two rest frames tilt 36.87 degrees about y around the mouth joint.
  hers[1].bind = {0.8f, 0, 0.6f, 0, 0, 1, 0, 0, -0.6f, 0, 0.8f, 1};
  hers[2].bind = hers[1].bind;
  hers[2].bind[3] = -0.48f;
  hers[2].bind[11] = 0.36f;
  SkinFile as_cloth = piece;
  as_cloth.positions = fit(piece, carry(piece.joints, hers), {});
  SimulatedMesh simulated;
  SkinFile fitted;
  KCD2S_CHECK(read_skin(fit_piece(skin_bytes(piece), hers, {}, {}, simulated), fitted));
  for (bool turned : {false, true}) {
    KCD2S_CHECK(scabbard_angle(piece, hers, turned) < 0.001f);
    KCD2S_CHECK(std::fabs(scabbard_angle(as_cloth, hers, turned) - 36.8699f) < 0.001f);
    KCD2S_CHECK(scabbard_angle(fitted, hers, turned) < 0.001f);
  }
  KCD2S_CHECK(
      std::equal(piece.positions.begin(), piece.positions.begin() + 6, fitted.positions.begin()));
}

KCD2S_TEST(refit, a_scabbard_strap_takes_the_hips_move_once) {
  const SkinFile piece = scabbard();
  std::vector<Joint> hers = piece.joints;
  hers[0].bind[7] = 0.1f;
  hers[1].bind[3] = 0.2f;
  SimulatedMesh simulated;
  SkinFile fitted;
  KCD2S_CHECK(read_skin(fit_piece(skin_bytes(piece), hers, {}, {}, simulated), fitted));
  KCD2S_CHECK(fitted.positions[6] == piece.positions[6]);
  KCD2S_CHECK(std::fabs(fitted.positions[7] - 0.1f * 128.0f / 255.0f) < 1e-6f);
  KCD2S_CHECK(fitted.positions[10] == 0.1f);
  KCD2S_CHECK(fitted.influences[2].weights == piece.influences[2].weights);
}

KCD2S_TEST(refit, a_scabbard_extending_the_skeleton_keeps_its_binds_and_vertices) {
  const SkinFile piece = scabbard();
  const SkinFile body = column(0.10f);
  BodyField field;
  KCD2S_CHECK(field.build(body, body.joints, column(0.13f)));
  FitOptions options;
  options.swings = {{"LeftWeaponSheath", {0.6f, 0, -0.8f}}};
  SimulatedMesh simulated;
  SkinFile fitted;
  KCD2S_CHECK(
      read_skin(fit_piece(skin_bytes(piece), body.joints, field, options, simulated), fitted));
  KCD2S_CHECK(fitted.joints[1].bind == piece.joints[1].bind);
  KCD2S_CHECK(fitted.joints[2].bind == piece.joints[2].bind);
  KCD2S_CHECK(
      std::equal(piece.positions.begin(), piece.positions.begin() + 6, fitted.positions.begin()));
  KCD2S_CHECK(fitted.positions[9] > piece.positions[9]);
  // A second skin can supply a different rest for the end. The same rest must be used for
  // the slot correction and for skinning, whichever skin supplied it.
  std::vector<Joint> other = fitted.joints;
  other[2].bind = {0, -1, 0, 0.05f, 1, 0, 0, 0, 0, 0, 1, 0.2f};
  for (bool turned : {false, true}) {
    KCD2S_CHECK(scabbard_angle(fitted, fitted.joints, turned) < 0.001f);
    KCD2S_CHECK(scabbard_angle(fitted, other, turned) < 0.001f);
  }
}

KCD2S_TEST(refit, the_scabbard_does_not_pin_loose_cloth_beside_it) {
  const SkinFile his = sphere(0.20f, 12, 24);
  SkinFile hers = his;
  hers.joints[0].bind[7] = 0.04f;
  for (std::size_t at = 1; at < hers.positions.size(); at += 3) {
    hers.positions[at] += 0.04f;
  }
  BodyField field;
  KCD2S_CHECK(field.build(his, hers.joints, hers));
  SkinFile piece = scabbard();
  piece.joints[0].name = "Root";
  piece.joints[2] = {"vcloth_joint_0", 0, kIdentity};
  piece.positions = {0.1f, 0, 1, 0.1f, 0, 1};
  piece.influences.resize(2);
  SimulatedMesh simulated;
  SkinFile fitted;
  KCD2S_CHECK(read_skin(fit_piece(skin_bytes(piece), hers.joints, field, {}, simulated), fitted));
  KCD2S_CHECK(fitted.joints[1].bind == piece.joints[1].bind);
  KCD2S_CHECK(fitted.positions[1] == 0.0f);
  KCD2S_CHECK(std::fabs(fitted.positions[4] - 0.04f) < 1e-5f);
}

KCD2S_TEST(refit, a_scabbard_on_a_man_and_other_slots_still_follow_the_wearer) {
  const auto check_fit = [&](const SkinFile& piece, bool for_woman) {
    std::vector<Joint> wearer = piece.joints;
    wearer[1].bind[7] = 0.1f;
    wearer[2].bind[7] = 0.2f;
    FitOptions options;
    options.for_woman = for_woman;
    SimulatedMesh simulated;
    SkinFile fitted;
    KCD2S_CHECK(read_skin(fit_piece(skin_bytes(piece), wearer, {}, options, simulated), fitted));
    KCD2S_CHECK(fitted.positions[1] == 0.1f);
    KCD2S_CHECK(fitted.positions[4] == 0.2f);
  };
  SkinFile piece = scabbard();
  check_fit(piece, false);
  piece.joints[1].name = "RightWeaponSheath";
  piece.joints[2].name = "BackSlot_bow";
  check_fit(piece, true);
  KCD2S_CHECK(holds_of(piece)[0].sheath == 1.0f);
}

KCD2S_TEST(refit, a_loose_coat_is_drawn_in_at_the_waist_and_stays_wide_at_the_thighs) {
  const SkinFile his = trunk(0.16f, 0.0f);
  FieldSettings settings;
  settings.loose = 0.5f;
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, his, settings));
  constexpr std::size_t kWaistRing = 46;
  constexpr std::size_t kHipRing = 30;
  constexpr std::size_t kThighRing = 20;
  const auto stands_off = [&](float off, std::size_t ring) {
    const SkinFile coat = trunk(0.16f, off);
    const std::vector<float> places =
        fit(coat, carry(coat.joints, his.joints), field, Worn::Clothes);
    return std::hypot(places[ring * 48 * 3], places[ring * 48 * 3 + 1]) - 0.16f;
  };
  // What is close stays; of the rest over it half is left, and no layer passes another.
  KCD2S_CHECK(std::fabs(stands_off(0.012f, kWaistRing) - 0.012f) < 0.001f);
  KCD2S_CHECK(std::fabs(stands_off(0.055f, kWaistRing) - 0.035f) < 0.001f);
  KCD2S_CHECK(stands_off(0.055f, kWaistRing) > stands_off(0.05f, kWaistRing) + 0.002f);
  // Over the hips it widens evenly to what it was, so the thighs have the room they had.
  KCD2S_CHECK(stands_off(0.055f, kHipRing) > 0.040f);
  KCD2S_CHECK(stands_off(0.055f, kHipRing) < 0.052f);
  KCD2S_CHECK(stands_off(0.055f, kThighRing) > 0.053f);
  KCD2S_CHECK(stands_off(0.055f, 3) > 0.053f);
  // A wide sleeve or a cloak comes only so much nearer.
  KCD2S_CHECK(std::fabs(stands_off(0.12f, kWaistRing) - 0.08f) < 0.001f);
  // What hangs from the belt lies on the skirt.
  const float hung = field.skirt_off({0.2f, 0.0f, 1.0f}, 0.055f);
  KCD2S_CHECK(std::fabs(hung - stands_off(0.055f, kHipRing)) < 0.001f);
}

namespace {

// A trunk on two legs, as rings `off` metres off the skin.
SkinFile legs(float radius, float off) {
  SkinFile skin;
  const char* names[] = {"Hips",     "Spine3",     "LeftArm",  "LeftUpLeg", "LeftLeg",
                         "LeftFoot", "RightUpLeg", "RightLeg", "RightFoot"};
  const float heights[] = {1.0f, 1.3f, 1.45f, 0.95f, 0.5f, 0.1f, 0.95f, 0.5f, 0.1f};
  const float sides[] = {0.0f, 0.0f, 0.0f, -0.13f, -0.13f, -0.13f, 0.13f, 0.13f, 0.13f};
  const int parents[] = {-1, 0, 1, 0, 3, 4, 0, 6, 7};
  for (int joint = 0; joint < 9; ++joint) {
    Joint one;
    one.name = names[joint];
    one.parent = parents[joint];
    one.bind = kIdentity;
    one.bind[3] = sides[joint];
    one.bind[11] = heights[joint];
    skin.joints.push_back(one);
  }
  constexpr int kAround = 48;
  const auto rings = [&](std::uint16_t joint, float around, float from, int count) {
    for (int ring = 0; ring <= count; ++ring) {
      for (int step = 0; step < kAround; ++step) {
        const float angle = 2.0f * 3.14159265f * float(step) / float(kAround);
        const float x = std::cos(angle);
        const float y = std::sin(angle);
        skin.positions.insert(
            skin.positions.end(),
            {sides[joint] + x * (around + off), y * (around + off), from + 0.01f * float(ring)});
        skin.normals.insert(skin.normals.end(), {x, y, 0.0f});
        skin.influences.push_back({{joint, 0, 0, 0}, {1.0f, 0.0f, 0.0f, 0.0f}});
      }
    }
  };
  rings(3, radius, 0.05f, 90);
  rings(6, radius, 0.05f, 90);
  rings(0, 2.0f * radius, 0.96f, 60);
  return skin;
}

}  // namespace

KCD2S_TEST(refit, hose_go_round_each_leg_and_a_skirt_round_both) {
  const SkinFile his = legs(0.08f, 0.0f);
  FieldSettings settings;
  settings.loose = 0.5f;
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, his, settings));
  const SkinFile hose = legs(0.08f, 0.035f);
  const std::vector<float> on_legs = fit(hose, carry(hose.joints, his.joints), field, Worn::Hose);
  const std::vector<float> of_shoe = fit(hose, carry(hose.joints, his.joints), field, Worn::Shoe);
  // In the middle of the thigh, all round the leg.
  for (std::size_t step = 0; step < 48; ++step) {
    const std::size_t at = (60 * 48 + step) * 3;
    const float off = std::hypot(on_legs[at] + 0.13f, on_legs[at + 1]) - 0.08f;
    const float shaft = std::hypot(of_shoe[at] + 0.13f, of_shoe[at + 1]) - 0.08f;
    // Hose 3.5 cm off the leg come nearer than a shoe's shaft does.
    KCD2S_CHECK(std::fabs(off - 0.02f) < 0.001f);
    KCD2S_CHECK(std::fabs(shaft - 0.025f) < 0.001f);
  }
  // Between the legs a skirt is stretched from one to the other, so in front it stands off that
  // line and is not drawn in to a hollow.
  SkinFile skirt = legs(0.08f, 0.0f);
  skirt.positions = {0.0f, 0.12f, 0.85f, 0.0f, 0.09f, 0.85f};
  skirt.normals = {0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f};
  skirt.influences.resize(2);
  const std::vector<float> over = fit(skirt, carry(skirt.joints, his.joints), field, Worn::Clothes);
  KCD2S_CHECK(std::fabs(over[1] - 0.12f) < 0.001f);
  KCD2S_CHECK(std::fabs(over[4] - 0.09f) < 0.001f);
}

KCD2S_TEST(refit, a_turned_joint_keeps_its_inverse) {
  std::vector<std::uint8_t> bytes = small_skin();
  const std::size_t record = 16 + 3 * 16 + 32 + 584;
  const Matrix34 bind = {0, -1, 0, 0.1f, 1, 0, 0, 0.2f, 0, 0, 1, 1.5f};
  const Matrix34 inverse = {0, 1, 0, -0.2f, -1, 0, 0, 0.1f, 0, 0, 1, -1.5f};
  std::memcpy(&bytes[record + 264], bind.data(), sizeof(bind));
  std::memcpy(&bytes[record + 216], inverse.data(), sizeof(inverse));
  std::vector<JointMove> moves(2);
  moves[1].shift = {0.3f, 0.0f, -0.1f};
  moves[1].turn = {0.8f, 0, 0.6f, 0, 1, 0, -0.6f, 0, 0.8f};
  move_joints(bytes, moves);
  Matrix34 moved{};
  Matrix34 back{};
  std::memcpy(moved.data(), &bytes[record + 264], sizeof(moved));
  std::memcpy(back.data(), &bytes[record + 216], sizeof(back));
  KCD2S_CHECK(std::fabs(moved[3] - 0.4f) < 1e-6f && std::fabs(moved[11] - 1.4f) < 1e-6f);
  KCD2S_CHECK(std::fabs(moved[1] + 0.8f) < 1e-6f && std::fabs(moved[9] - 0.6f) < 1e-6f);
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 4; ++column) {
      float sum = column == 3 ? back[row * 4 + 3] : 0.0f;
      for (std::size_t k = 0; k < 3; ++k) {
        sum += back[row * 4 + k] * moved[k * 4 + column];
      }
      KCD2S_CHECK(std::fabs(sum - (row == column ? 1.0f : 0.0f)) < 1e-5f);
    }
  }
}

KCD2S_TEST(refit, a_vertex_at_the_ankle_goes_with_the_foot_of_its_foot_joint) {
  SkinFile skin;
  skin.joints = {{"Hips", -1, kIdentity},
                 {"LeftLeg", 0, kIdentity},
                 {"LeftFoot", 1, kIdentity},
                 {"RightLeg", 0, kIdentity},
                 {"RightFoot", 3, kIdentity}};
  skin.positions.assign(3 * 3, 0.0f);
  skin.influences = {{{3, 4, 0, 0}, {0.6f, 0.4f, 0.0f, 0.0f}},
                     {{1, 2, 0, 0}, {0.7f, 0.3f, 0.0f, 0.0f}},
                     {{3, 2, 0, 0}, {0.6f, 0.4f, 0.0f, 0.0f}}};
  const std::vector<Hold> holds = holds_of(skin);
  // The right leg weighs more than the right foot, and the vertex still goes with that foot.
  KCD2S_CHECK_EQ(holds[0].side, 1);
  KCD2S_CHECK(std::fabs(holds[0].foot - 0.4f) < 1e-6f);
  KCD2S_CHECK_EQ(holds[1].side, 0);
  // The leg of the other side does not choose the foot either.
  KCD2S_CHECK_EQ(holds[2].side, 0);
}

KCD2S_TEST(refit, a_fade_and_a_size_of_nothing_give_numbers) {
  KCD2S_CHECK(fading(0.5f, 0.0f, 1.0f) == 0.5f);
  KCD2S_CHECK(fading(-1.0f, 0.0f, 1.0f) == 0.0f);
  // Where it fades over no span at all it is a step.
  KCD2S_CHECK(fading(0.1f, 0.2f, 0.2f) == 0.0f);
  KCD2S_CHECK(fading(0.2f, 0.2f, 0.2f) == 1.0f);
  KCD2S_CHECK(fading(0.3f, 0.2f, 0.2f) == 1.0f);
  KCD2S_CHECK(size_share(0.2f, 0.1f) == 0.5f);
  KCD2S_CHECK(size_share(0.1f, 0.2f) == 1.0f);
  // His outline of no size keeps everything rather than share by nothing.
  KCD2S_CHECK(size_share(0.0f, 0.0f) == 1.0f);
  KCD2S_CHECK(size_share(0.0f, 0.1f) == 1.0f);
  KCD2S_CHECK(size_share(-0.1f, 0.1f) == 1.0f);
}

KCD2S_TEST(refit, a_skin_beyond_any_body_or_with_a_parent_out_of_reach_is_refused) {
  SkinFile far;
  far.joints = {{"Root", -1, kIdentity}};
  far.positions = {0.0f, 0.0f, 150.0f};
  far.influences = {{{0}, {1.0f}}};
  SkinFile placed_far;
  KCD2S_CHECK(!read_skin(skin_bytes(far), placed_far));
  far.positions = {0.0f, 0.0f, 99.0f};
  far.joints[0].bind[11] = -150.0f;
  SkinFile bound_far;
  KCD2S_CHECK(!read_skin(skin_bytes(far), bound_far));
  far.joints[0].bind[11] = 0.0f;
  SkinFile near;
  KCD2S_CHECK(read_skin(skin_bytes(far), near));

  // A parent as many records on as an int holds, and one as many back.
  std::vector<std::uint8_t> bytes = small_skin();
  const std::size_t record = 16 + 3 * 16 + 32 + 584;
  put_u32(bytes, record + 572, 0x7FFFFFFFu);
  SkinFile after;
  KCD2S_CHECK(!read_skin(bytes, after));
  put_u32(bytes, record + 572, 0x80000000u);
  SkinFile before;
  KCD2S_CHECK(!read_skin(bytes, before));
}

KCD2S_TEST(refit, a_joint_whose_inverse_is_no_number_is_not_moved) {
  std::vector<std::uint8_t> bytes = small_skin();
  const std::size_t first = 16 + 3 * 16 + 32;
  const std::size_t second = first + 584;
  put_f32(bytes, second + 216, std::numeric_limits<float>::quiet_NaN());
  const std::vector<std::uint8_t> kept = bytes;
  std::vector<JointMove> moves(2);
  moves[0].shift = {0.1f, 0.0f, 0.0f};
  moves[1].shift = {0.3f, 0.0f, -0.1f};
  move_joints(bytes, moves);
  KCD2S_CHECK(std::equal(bytes.begin() + std::ptrdiff_t(second),
                         bytes.begin() + std::ptrdiff_t(second + 584),
                         kept.begin() + std::ptrdiff_t(second)));
  // The joint whose pose is whole is moved all the same.
  float moved = 0.0f;
  std::memcpy(&moved, &bytes[first + 264 + 3 * sizeof(float)], sizeof(moved));
  KCD2S_CHECK(std::fabs(moved - 0.1f) < 1e-6f);
}

namespace {

// The turn of the pouch of a_pouch_keeps_its_size_and_hangs_outside_her_wider_hips when its joint
// swings by `axis`.
std::array<float, 9> pouch_turn(const std::array<float, 3>& axis) {
  const SkinFile his = column(0.10f);
  BodyField field;
  field.build(his, his.joints, column(0.13f));
  SkinFile piece = his;
  piece.positions.clear();
  piece.influences.clear();
  piece.joints.push_back({"pouch_01", 0, kIdentity});
  piece.joints.back().bind = {0.6f, 0.8f, 0, 0.13f, 0, 0, 1, 0, -0.8f, 0.6f, 0, 0.34f};
  for (int row = 0; row <= 10; ++row) {
    piece.positions.insert(piece.positions.end(), {0.12f, 0.0f, 0.32f - 0.02f * float(row)});
    piece.influences.push_back({{2, 0, 0, 0}, {1.0f, 0.0f, 0.0f, 0.0f}});
  }
  const Carried carried = carry(piece.joints, his.joints);
  std::vector<float> places = fit(piece, carried, field, Worn::Clothes);
  const auto shifts = hang(piece, carried, field, 0.02f, {{"pouch_01", axis}}, places);
  return shifts.size() > 2 && shifts[2] ? shifts[2]->turn : std::array<float, 9>{};
}

}  // namespace

KCD2S_TEST(refit, a_swing_axis_of_any_length_gives_the_same_turn) {
  const std::array<float, 9> unit = pouch_turn({1.0f, 0.0f, 0.0f});
  const std::array<float, 9> longer = pouch_turn({2.5f, 0.0f, 0.0f});
  KCD2S_CHECK((unit != std::array<float, 9>{}));
  for (std::size_t k = 0; k < unit.size(); ++k) {
    KCD2S_CHECK(std::fabs(unit[k] - longer[k]) < 1e-5f);
  }
  // It is a turn: each row of it is of unit length.
  for (std::size_t row = 0; row < 3; ++row) {
    const float* at = &longer[row * 3];
    KCD2S_CHECK(std::fabs(at[0] * at[0] + at[1] * at[1] + at[2] * at[2] - 1.0f) < 1e-5f);
  }
  // An axis of no length turns nothing.
  KCD2S_CHECK(pouch_turn({0.0f, 0.0f, 0.0f}) == JointMove{}.turn);
}
