#include "bone_lengths.cpp"

#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "kcd2s/testkit.hpp"

namespace kcds::runtime::animation::upper_body {
void add_pass_listener(PassListener) {
}
}  // namespace kcds::runtime::animation::upper_body

namespace {

using namespace kcds::runtime::animation;
namespace shape = kcds::runtime::appearance::shape;

struct FakeSkeleton {
  void** vtable = nullptr;
  const char* joints = nullptr;
  std::vector<std::uint8_t> joint_storage;
  std::vector<std::string> names;
  std::vector<hand_ik::QuatT> rest;
  void* slots[16] = {};

  static std::int16_t __fastcall joint_id_by_name(void* self, const char* name) {
    const auto* skel = static_cast<const FakeSkeleton*>(self);
    for (std::size_t i = 0; i < skel->names.size(); ++i) {
      if (skel->names[i] == name) {
        return std::int16_t(i);
      }
    }
    return -1;
  }

  static const hand_ik::QuatT* __fastcall default_absolute(void* self, std::int16_t joint) {
    const auto* skel = static_cast<const FakeSkeleton*>(self);
    if (joint < 0 || std::size_t(joint) >= skel->rest.size()) {
      return nullptr;
    }
    return &skel->rest[std::size_t(joint)];
  }

  FakeSkeleton(std::vector<std::string> joint_names, const std::vector<std::uint16_t>& parents,
               std::vector<hand_ik::QuatT> rest_poses)
      : names(std::move(joint_names)), rest(std::move(rest_poses)) {
    const int count = int(parents.size());
    joint_storage.assign(sizeof(int) + std::size_t(count) * bone_lengths::kJointSize, 0);
    std::memcpy(joint_storage.data(), &count, sizeof(int));
    joints = reinterpret_cast<const char*>(joint_storage.data() + sizeof(int));
    for (int i = 0; i < count; ++i) {
      std::memcpy(joint_storage.data() + sizeof(int) + std::size_t(i) * bone_lengths::kJointSize +
                      bone_lengths::kJointParent,
                  &parents[std::size_t(i)], sizeof(std::uint16_t));
    }
    slots[bone_lengths::kJointIdByNameSlot] = reinterpret_cast<void*>(&joint_id_by_name);
    slots[bone_lengths::kDefaultAbsoluteSlot] = reinterpret_cast<void*>(&default_absolute);
    vtable = slots;
  }
};

struct FakeCharacter {
  void** vtable = nullptr;
  FakeSkeleton* skeleton = nullptr;
  void* slots[16] = {};

  static void* __fastcall default_skeleton(void* self) {
    return static_cast<FakeCharacter*>(self)->skeleton;
  }

  explicit FakeCharacter(FakeSkeleton* skel) : skeleton(skel) {
    slots[bone_lengths::kDefaultSkeletonSlot] = reinterpret_cast<void*>(&default_skeleton);
    vtable = slots;
  }
};

struct FakePoseObject {
  alignas(16) std::uint8_t data[48] = {};

  FakePoseObject(void* buffer, std::uintptr_t absolute_offset) {
    const auto raw = reinterpret_cast<std::uintptr_t>(buffer);
    std::memcpy(data + bone_lengths::kPoseAbsoluteOffset, &absolute_offset,
                sizeof(absolute_offset));
    std::memcpy(data + bone_lengths::kPoseBuffer, &raw, sizeof(raw));
  }
};

struct Params {
  void* character = nullptr;
  void* pose_object = nullptr;
};

std::shared_ptr<const bone_lengths::Changes> make_changes() {
  auto file = std::make_shared<shape::ShapeFile>();
  file->middle = {0.8f, 0.0f, 1.5f, 0.0f};
  auto& part = file->parts.emplace_back();
  part.name = "fullness";
  part.reshapes = true;
  part.growth = shape::Line{1.0f, 1.0f, {0.3f}};
  auto weapons = std::make_shared<shape::WeaponParts>(shape::weapon_parts({{"body", file, {}}}));
  auto changes = std::make_shared<bone_lengths::Changes>();
  changes->lengths = {{"RightForeArm", 0.2f}};
  changes->weapons = weapons;
  changes->weights = {1.0f};
  return changes;
}

}  // namespace

KCD2S_TEST(bone_lengths, set_null_and_switching_to_smaller_skeleton_clear_stale_state) {
  const std::vector<std::string> big_names{"Spine", "RightUpperArm", "RightForeArm", "RightHand",
                                           "LeftWeaponSlot"};
  const std::vector<std::uint16_t> big_parents{hand_ik::kNoParent, 0, 1, 2, 0};
  const std::vector<hand_ik::QuatT> big_rel{{{0, 0, 0, 1}, {0, 0, 1}},
                                            {{0, 0, 0, 1}, {0.2f, 0, 0.2f}},
                                            {{0, 0, 0, 1}, {0.3f, 0, 0}},
                                            {{0, 0, 0, 1}, {0.25f, 0, 0}},
                                            {{0, 0, 0, 1}, {0, 0.2f, 0}}};
  std::vector<hand_ik::QuatT> big_abs = big_rel;
  for (std::size_t i = 1; i < big_parents.size(); ++i) {
    big_abs[i] = hand_ik::compose(big_abs[big_parents[i]], big_rel[i]);
  }
  FakeSkeleton big_skeleton(big_names, big_parents, big_abs);
  FakeCharacter big_char(&big_skeleton);

  const auto reset_big_buffer = [&](std::vector<hand_ik::QuatT>& buffer) {
    buffer.clear();
    buffer.insert(buffer.end(), big_rel.begin(), big_rel.end());
    buffer.insert(buffer.end(), big_abs.begin(), big_abs.end());
  };

  std::vector<hand_ik::QuatT> big_buffer;
  reset_big_buffer(big_buffer);
  FakePoseObject big_pose(big_buffer.data(), big_rel.size() * sizeof(hand_ik::QuatT));
  Params big_params{&big_char, &big_pose};

  bone_lengths::LengthModifier modifier;
  const auto changes = make_changes();
  modifier.set(changes);
  KCD2S_CHECK(modifier.execute(&big_params));
  KCD2S_CHECK(big_buffer[2].t[0] > 0.35f);
  KCD2S_CHECK(big_buffer[big_rel.size() + 4].t[1] > 0.25f);

  // Setting null changes clears stretches, mounts, arms and applied state without crashing.
  reset_big_buffer(big_buffer);
  modifier.set(nullptr);
  KCD2S_CHECK(!modifier.execute(&big_params));
  KCD2S_CHECK(std::fabs(big_buffer[2].t[0] - 0.3f) < 1e-6f);
  KCD2S_CHECK(std::fabs(big_buffer[big_rel.size() + 4].t[1] - 0.2f) < 1e-6f);

  // Populate state again, then set null and switch directly to a smaller skeleton: learn() must
  // clear stretches_, mounts_ and arms_ so no stale indices write past the 2-joint buffer.
  reset_big_buffer(big_buffer);
  modifier.set(changes);
  KCD2S_CHECK(modifier.execute(&big_params));

  FakeSkeleton small_skeleton({"Root", "Spine"}, {hand_ik::kNoParent, 0},
                              {{{0, 0, 0, 1}, {0, 0, 0}}, {{0, 0, 0, 1}, {0, 0, 1}}});
  FakeCharacter small_char(&small_skeleton);
  std::vector<unsigned char> guarded(10 * sizeof(hand_ik::QuatT), 0x55);
  std::vector<hand_ik::QuatT> small_rel{{{0, 0, 0, 1}, {0, 0, 0}}, {{0, 0, 0, 1}, {0, 0, 1}}};
  std::memcpy(guarded.data(), small_rel.data(), 2 * sizeof(hand_ik::QuatT));
  std::memcpy(guarded.data() + 2 * sizeof(hand_ik::QuatT), small_rel.data(),
              2 * sizeof(hand_ik::QuatT));
  FakePoseObject small_pose(guarded.data(), 2 * sizeof(hand_ik::QuatT));
  Params small_params{&small_char, &small_pose};

  modifier.set(nullptr);
  KCD2S_CHECK(!modifier.execute(&small_params));
  for (std::size_t i = 4 * sizeof(hand_ik::QuatT); i < guarded.size(); ++i) {
    KCD2S_CHECK(guarded[i] == 0x55);
  }
}
