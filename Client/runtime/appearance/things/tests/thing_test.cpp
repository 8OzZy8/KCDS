#include "../thing.hpp"

#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <utility>

#include "../../cut/skin_rewrite.hpp"
#include "../../cut/worn_skin.hpp"
#include "../thing_selection.hpp"
#include "kcd2s/testkit.hpp"

using namespace kcds::runtime::appearance;

namespace {

using Bytes = std::vector<std::uint8_t>;

template <class T>
void append(Bytes& bytes, const T& value) {
  const auto* first = reinterpret_cast<const std::uint8_t*>(&value);
  bytes.insert(bytes.end(), first, first + sizeof(value));
}

Bytes stream(std::uint32_t type, std::size_t count, std::uint32_t size) {
  Bytes out;
  for (const std::uint32_t value : {0u, type, std::uint32_t(count), size, 0u, 0u}) {
    append(out, value);
  }
  return out;
}

// Squares that face away from y, each held by one joint of the skeleton.
struct Garment {
  std::vector<std::string> joints;
  std::vector<float> positions;
  std::vector<std::uint16_t> held;
  std::vector<std::uint16_t> indices;

  void square(const Vector3& from, float size, std::uint16_t joint) {
    const auto first = std::uint16_t(held.size());
    for (const auto& [x, z] : {std::pair{0.0f, 0.0f}, std::pair{size, 0.0f}, std::pair{0.0f, size},
                               std::pair{size, size}}) {
      positions.insert(positions.end(), {from[0] + x, from[1], from[2] + z});
      held.push_back(joint);
    }
    for (const int corner : {0, 1, 2, 2, 1, 3}) {
      indices.push_back(std::uint16_t(first + corner));
    }
  }

  Bytes file() const {
    Bytes bones(32 + joints.size() * 584, 0);
    for (std::size_t joint = 0; joint < joints.size(); ++joint) {
      const std::size_t record = 32 + joint * 584;
      std::memcpy(&bones[record + 312], joints[joint].data(), joints[joint].size());
      const float bind[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
      std::memcpy(&bones[record + 264], bind, sizeof(bind));
    }
    const std::size_t count = held.size();
    Bytes places = stream(0, count, 12);
    Bytes normals = stream(1, count, 12);
    Bytes colours = stream(3, count, 4);
    Bytes drawn = stream(5, indices.size(), 2);
    Bytes tangents = stream(6, count, 16);
    Bytes bone_map = stream(9, count, 12);
    for (const float value : positions) {
      append(places, value);
    }
    for (const std::uint16_t joint : held) {
      append(normals, Vector3{0.0f, -1.0f, 0.0f});
      colours.insert(colours.end(), {0, 0, 0, 0xFA});
      for (const int value : {32767, 0, 0, -32767, 0, 0, 32767, -32767}) {
        append(tangents, std::int16_t(value));
      }
      for (const std::uint16_t value :
           {joint, std::uint16_t(0), std::uint16_t(0), std::uint16_t(0)}) {
        append(bone_map, value);
      }
      bone_map.insert(bone_map.end(), {255, 0, 0, 0});
    }
    for (const std::uint16_t index : indices) {
      append(drawn, index);
    }
    Bytes mesh(140, 0);
    const std::uint32_t counts[3] = {std::uint32_t(count), std::uint32_t(indices.size()), 1};
    std::memcpy(&mesh[8], counts, sizeof(counts));
    Bytes subsets;
    for (const std::uint32_t value :
         {0u, 1u, 0u, 0u, 0u, std::uint32_t(indices.size()), 0u, std::uint32_t(count), 0u}) {
      append(subsets, value);
    }
    subsets.resize(16 + 36, 0);
    return cut::chunk_file({{0x2000, 0x800, 1, bones},
                            {0x1000, 0x801, 2, mesh},
                            {0x1017, 0x800, 3, subsets},
                            {0x1016, 0x800, 4, places},
                            {0x1016, 0x800, 5, normals},
                            {0x1016, 0x800, 6, colours},
                            {0x1016, 0x800, 7, drawn},
                            {0x1016, 0x800, 8, tangents},
                            {0x1016, 0x800, 9, bone_map}});
  }
};

// A coat with a pouch (vertices 4 to 11, two squares) that hangs from a joint of its own.
Garment coat() {
  Garment made;
  made.joints = {"Hips", "Spine", "coat_pouch"};
  made.square({-0.5f, 0.0f, 0.0f}, 1.0f, 1);
  made.square({0.1f, 0.10f, 0.4f}, 0.1f, 2);
  made.square({0.1f, 0.14f, 0.4f}, 0.1f, 2);
  return made;
}

// A dress whose joints are numbered another way: the left half on one, the right on another.
Garment dress() {
  Garment made;
  made.joints = {"Hips", "LeftUpLeg", "RightUpLeg", "Spine"};
  made.square({-1.0f, 0.2f, 0.0f}, 0.9f, 1);
  made.square({0.1f, 0.2f, 0.0f}, 0.9f, 2);
  return made;
}

things::Thing pouch() {
  things::Thing thing;
  thing.vertices = {4, 9};
  return thing;
}

bool close(float a, float b) {
  return std::fabs(a - b) < 1e-4f;
}

}  // namespace

KCD2S_TEST(thing, a_thing_is_never_the_garment_even_after_a_skin_swap) {
  using cut::worn::is_thing;
  KCD2S_CHECK(is_thing("kcds_thing_3", "objects/shapes/clothing/coat.skin"));
  KCD2S_CHECK(is_thing("coat", "data/objects/kcds_things/7/clothing/coat.skin"));
  KCD2S_CHECK(!is_thing("coat", "objects/clothing/coat.skin"));
  KCD2S_CHECK(!is_thing("coat_kcds_thing_0", "objects/kcds_things_extra/coat.skin"));
}

KCD2S_TEST(thing, remote_bag_changes_follow_the_latest_field_once_per_cooldown) {
  things::Selection body;
  const std::vector<std::shared_ptr<const things::Thing>> wanted{std::make_shared<things::Thing>()};
  KCD2S_CHECK(body.update(wanted, 1, 0.0, true));
  for (int tick = 1; tick < 50; ++tick) {
    KCD2S_CHECK(!body.update(wanted, tick % 2 ? 3 : 1, tick * 0.01, true));
    KCD2S_CHECK_EQ(body.bags, 1);
  }
  KCD2S_CHECK(body.update(wanted, 5, 0.5, true));
  KCD2S_CHECK_EQ(body.bags, 5);
  KCD2S_CHECK(!body.update(wanted, 3, 0.6, true));
  KCD2S_CHECK(!body.update(wanted, 5, 1.0, true));
  KCD2S_CHECK(body.update(wanted, 3, 1.01, true));
  KCD2S_CHECK(body.update({}, 1, 1.02, true));
  KCD2S_CHECK(body.things.empty());
}

KCD2S_TEST(thing, the_cooldown_is_per_body_and_local_changes_are_immediate) {
  things::Selection first;
  things::Selection second;
  things::Selection local;
  const std::vector<std::shared_ptr<const things::Thing>> wanted{std::make_shared<things::Thing>()};
  KCD2S_CHECK(first.update(wanted, 1, 0.0, true));
  KCD2S_CHECK(second.update(wanted, 1, 0.3, true));
  KCD2S_CHECK(local.update(wanted, 1, 0.4, false));
  KCD2S_CHECK(first.update(wanted, 3, 0.5, true));
  KCD2S_CHECK(!second.update(wanted, 3, 0.5, true));
  KCD2S_CHECK(local.update(wanted, 3, 0.5, false));
  KCD2S_CHECK(second.update({std::make_shared<things::Thing>()}, 3, 0.6, true));
}

KCD2S_TEST(thing, excess_things_neither_take_slots_nor_trigger_another_look) {
  things::Selection body;
  std::vector<std::shared_ptr<const things::Thing>> wanted(65, std::make_shared<things::Thing>());
  KCD2S_CHECK(body.update(wanted, 1, 0.0, true));
  KCD2S_CHECK_EQ(body.things.size(), std::size_t(64));
  wanted.back() = std::make_shared<things::Thing>();
  KCD2S_CHECK(!body.update(wanted, 1, 0.1, true));
  wanted[63] = wanted.back();
  KCD2S_CHECK(body.update(wanted, 1, 0.2, true));
  KCD2S_CHECK(body.things.back() == wanted[63]);
}

KCD2S_TEST(thing, only_the_pieces_asked_for_are_taken) {
  const Bytes skin = things::thing_skin(pouch(), coat().file(), dress().file());
  cut::SkinSurface surface;
  if (!cut::read_surface(skin, surface)) {
    KCD2S_CHECK(false);
    return;
  }
  KCD2S_CHECK_EQ(surface.positions.size(), std::size_t(8 * 3));
  KCD2S_CHECK_EQ(surface.indices.size(), std::size_t(12));
  KCD2S_CHECK(close(surface.positions[0], 0.1f) && close(surface.positions[1], 0.10f));
  std::vector<std::uint8_t> groups;
  if (!cut::read_hiding_groups(skin, groups)) {
    KCD2S_CHECK(false);
    return;
  }
  KCD2S_CHECK_EQ(int(groups[0]), 0xFE);
}

KCD2S_TEST(thing, it_goes_with_the_cloth_beside_it) {
  things::Thing thing = pouch();
  thing.at = Vector3{-0.9f, 0.25f, 0.8f};
  refit::SkinFile left;
  if (!refit::read_skin(things::thing_skin(thing, coat().file(), dress().file()), left)) {
    KCD2S_CHECK(false);
    return;
  }
  KCD2S_CHECK_EQ(left.joints.size(), std::size_t(4));
  for (const refit::Influence& influence : left.influences) {
    KCD2S_CHECK_EQ(left.joints[influence.joints[0]].name, std::string("LeftUpLeg"));
    KCD2S_CHECK(close(influence.weights[0], 1.0f));
  }
  thing.at = Vector3{0.9f, 0.25f, 0.8f};
  refit::SkinFile right;
  if (!refit::read_skin(things::thing_skin(thing, coat().file(), dress().file()), right)) {
    KCD2S_CHECK(false);
    return;
  }
  KCD2S_CHECK_EQ(right.joints[right.influences[0].joints[0]].name, std::string("RightUpLeg"));
}

KCD2S_TEST(thing, a_long_one_bends_with_the_cloth) {
  Garment belted = coat();
  belted.square({-0.9f, 0.2f, 0.0f}, 1.8f, 1);
  things::Thing belt;
  belt.vertices = {12};
  refit::SkinFile skin;
  if (!refit::read_skin(things::thing_skin(belt, belted.file(), dress().file()), skin)) {
    KCD2S_CHECK(false);
    return;
  }
  KCD2S_CHECK_EQ(skin.joints[skin.influences[0].joints[0]].name, std::string("LeftUpLeg"));
  KCD2S_CHECK_EQ(skin.joints[skin.influences[1].joints[0]].name, std::string("RightUpLeg"));
}

KCD2S_TEST(thing, things_held_at_one_place_stay_together) {
  // Two halves of one thing on both sides of the dress's middle.
  things::Thing left = pouch();
  left.at = Vector3{-0.9f, 0.25f, 0.8f};
  things::Thing right = pouch();
  right.at = Vector3{0.9f, 0.25f, 0.8f};
  for (things::Thing* half : {&left, &right}) {
    half->held = Vector3{0.8f, 0.2f, 0.9f};
    refit::SkinFile skin;
    if (!refit::read_skin(things::thing_skin(*half, coat().file(), dress().file()), skin)) {
      KCD2S_CHECK(false);
      return;
    }
    for (const refit::Influence& influence : skin.influences) {
      KCD2S_CHECK_EQ(skin.joints[influence.joints[0]].name, std::string("RightUpLeg"));
    }
  }
}

KCD2S_TEST(thing, a_short_one_can_bend_with_the_cloth) {
  things::Thing beads = pouch();
  beads.at = Vector3{0.0f, 0.2f, 0.5f};
  beads.scale = 3.0f;
  beads.bends = true;
  refit::SkinFile skin;
  if (!refit::read_skin(things::thing_skin(beads, coat().file(), dress().file()), skin)) {
    KCD2S_CHECK(false);
    return;
  }
  KCD2S_CHECK_EQ(skin.joints[skin.influences[0].joints[0]].name, std::string("LeftUpLeg"));
  KCD2S_CHECK_EQ(skin.joints[skin.influences[1].joints[0]].name, std::string("RightUpLeg"));
}

KCD2S_TEST(thing, it_is_turned_and_scaled_about_its_middle) {
  things::Thing thing = pouch();
  thing.at = Vector3{0.0f, 0.0f, 1.0f};
  thing.turn = {0.0f, 0.0f, 90.0f};
  thing.scale = 2.0f;
  refit::SkinFile skin;
  if (!refit::read_skin(things::thing_skin(thing, coat().file(), dress().file()), skin)) {
    KCD2S_CHECK(false);
    return;
  }
  // Its first corner was 5 cm to the left of the middle, 2 cm before it and 5 cm below.
  KCD2S_CHECK(close(skin.positions[0], 0.04f));
  KCD2S_CHECK(close(skin.positions[1], -0.1f));
  KCD2S_CHECK(close(skin.positions[2], 0.9f));
  KCD2S_CHECK(close(skin.normals[0], 1.0f) && close(skin.normals[1], 0.0f));
}

KCD2S_TEST(thing, one_that_swings_has_the_shapes_for_it) {
  things::Thing thing = pouch();
  std::vector<cut::ReadShape> shapes;
  KCD2S_CHECK(cut::read_shapes(things::thing_skin(thing, coat().file(), dress().file()), shapes));
  KCD2S_CHECK(shapes.empty());
  thing.swings.emplace().from = {0.15f, 0.12f, 0.5f};
  const Bytes skin = things::thing_skin(thing, coat().file(), dress().file());
  refit::SkinFile held;
  if (!cut::read_shapes(skin, shapes) || !refit::read_skin(skin, held)) {
    KCD2S_CHECK(false);
    return;
  }
  KCD2S_CHECK_EQ(shapes.size(), things::kSwingShapes);
  for (std::size_t number = 0; number < shapes.size(); ++number) {
    KCD2S_CHECK_EQ(shapes[number].name, std::string(things::kSwingNames[number]));
    // The lower corners of both squares.
    KCD2S_CHECK_EQ(shapes[number].shape.vertices.size(), std::size_t(4));
  }
  KCD2S_CHECK_EQ(held.joints[held.influences[0].joints[0]].name, std::string("RightUpLeg"));
}

KCD2S_TEST(thing, it_moves_with_the_cloth_of_a_fitted_garment) {
  things::Thing thing = pouch();
  thing.at = Vector3{0.8f, 0.25f, 0.8f};
  // The right half of the dress lies further back and lower on another body.
  Garment fitted = dress();
  for (std::size_t vertex = 4; vertex < 8; ++vertex) {
    fitted.positions[vertex * 3 + 1] -= 0.06f;
    fitted.positions[vertex * 3 + 2] -= 0.1f;
  }
  refit::SkinFile on_made;
  refit::SkinFile on_fitted;
  refit::SkinFile on_other;
  // A file of another garment does not count.
  if (!refit::read_skin(things::thing_skin(thing, coat().file(), dress().file()), on_made) ||
      !refit::read_skin(things::thing_skin(thing, coat().file(), fitted.file(), dress().file()),
                        on_fitted) ||
      !refit::read_skin(things::thing_skin(thing, coat().file(), dress().file(), coat().file()),
                        on_other)) {
    KCD2S_CHECK(false);
    return;
  }
  for (std::size_t vertex = 0; vertex < on_made.positions.size() / 3; ++vertex) {
    const float* before = &on_made.positions[vertex * 3];
    const float* after = &on_fitted.positions[vertex * 3];
    KCD2S_CHECK(close(after[0], before[0]) && close(after[1], before[1] - 0.06f));
    KCD2S_CHECK(close(after[2], before[2] - 0.1f));
  }
  KCD2S_CHECK_EQ(on_fitted.joints[on_fitted.influences[0].joints[0]].name,
                 std::string("RightUpLeg"));
  KCD2S_CHECK(on_other.positions == on_made.positions);
}

KCD2S_TEST(thing, what_is_not_there_gives_nothing) {
  things::Thing thing = pouch();
  thing.vertices = {4000};
  KCD2S_CHECK(things::thing_skin(thing, coat().file(), dress().file()).empty());
  KCD2S_CHECK(things::thing_skin(pouch(), {}, dress().file()).empty());
  KCD2S_CHECK(things::thing_skin(pouch(), coat().file(), {1, 2, 3}).empty());
}
