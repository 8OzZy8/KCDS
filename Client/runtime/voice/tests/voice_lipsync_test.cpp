#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "../voice_lipsync.hpp"
#include "kcd2s/testkit.hpp"

using namespace kcds::runtime::voice::lipsync;
namespace viseme = kcds::voice::viseme;

namespace {

// A game of fake bodies: each has a character and a skeleton whose speech poses start at
// `first_joint`; what the driver sets and takes away is recorded.
struct FakeGame final : Sink {
  struct Body {
    void* character = nullptr;
    int joints = 500;
    int first_joint = 100;
    bool has_face = true;
  };
  std::map<void*, Body> bodies;
  std::map<void*, std::vector<FacialWeight>> facial;
  std::vector<void*> forgotten;
  int lookups = 0;
  int sets = 0;
  bool accept_facial = true;

  void* character(void* body) override {
    const auto found = bodies.find(body);
    return found == bodies.end() ? nullptr : found->second.character;
  }
  int joint_count(void* body) override {
    const auto found = bodies.find(body);
    return found == bodies.end() ? 0 : found->second.joints;
  }
  int joint_id(void* body, const char* name) override {
    lookups += 1;
    const auto found = bodies.find(body);
    if (found == bodies.end() || !found->second.has_face) {
      return -1;
    }
    for (std::size_t i = 0; i < kLipsyncVisemes; ++i) {
      if (std::strcmp(name, kcds::voice::kLipsyncJoints[i]) == 0) {
        return found->second.first_joint + int(i);
      }
    }
    return -1;
  }
  bool set_facial(void* character, std::vector<FacialWeight> weights) override {
    sets += 1;
    if (!accept_facial) {
      return false;
    }
    facial[character] = std::move(weights);
    return true;
  }
  void forget_facial(void* character) override {
    forgotten.push_back(character);
    facial.erase(character);
  }

  bool has_poses(void* character) const {
    return facial.count(character) != 0;
  }
  float weight_of(void* character, int joint) const {
    const auto found = facial.find(character);
    if (found == facial.end()) {
      return -1.0f;
    }
    for (const FacialWeight& weight : found->second) {
      if (weight.joint == joint) {
        return weight.weight;
      }
    }
    return -1.0f;
  }
};

// Addresses that stand for bodies and characters; never read.
int storage[8];
void* const kBody = &storage[0];
void* const kCharacter = &storage[1];
void* const kOtherBody = &storage[2];
void* const kOtherCharacter = &storage[3];
void* const kNewCharacter = &storage[4];

LipsyncPose talking(float jaw) {
  LipsyncPose pose;
  pose.weights[viseme::kJawDrop] = jaw;
  pose.weights[viseme::kLipPart] = 0.5f;
  pose.weights[viseme::kCloseMax] = 0.9f;  // never driven
  pose.active = true;
  return pose;
}

std::vector<std::pair<std::uint32_t, LipsyncPose>> one_talker(std::uint32_t player, float jaw) {
  return {{player, talking(jaw)}};
}

struct Scene {
  FakeGame game;
  Driver driver{game};

  Scene() {
    game.bodies[kBody] = FakeGame::Body{kCharacter};
    game.bodies[kOtherBody] = FakeGame::Body{kOtherCharacter};
  }
};

}  // namespace

KCD2S_TEST(voice_lipsync, a_live_voice_moves_the_replicas_mouth) {
  Scene scene;
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, Guards{}) == Drive::Moving);
  KCD2S_CHECK(scene.game.has_poses(kCharacter));
  KCD2S_CHECK_EQ(scene.game.facial[kCharacter].size(), kLipsyncVisemes);
  KCD2S_CHECK_EQ(scene.game.weight_of(kCharacter, 100 + int(viseme::kJawDrop)), 0.6f);
  KCD2S_CHECK_EQ(scene.game.weight_of(kCharacter, 100 + int(viseme::kLipPart)), 0.5f);
  // The strongest closure is held at rest.
  KCD2S_CHECK_EQ(scene.game.weight_of(kCharacter, 100 + int(viseme::kCloseMax)), 0.0f);
  // Another replica, not talking: its mouth is left alone.
  KCD2S_CHECK(scene.driver.drive_remote(6, kOtherBody, Guards{}) == Drive::Quiet);
  KCD2S_CHECK(!scene.game.has_poses(kOtherCharacter));
}

KCD2S_TEST(voice_lipsync, the_voice_falling_silent_gives_the_mouth_back) {
  Scene scene;
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  scene.driver.drive_remote(5, kBody, Guards{});
  scene.driver.take_snapshot(true, LipsyncPose{}, {});
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, Guards{}) == Drive::Quiet);
  KCD2S_CHECK(!scene.game.has_poses(kCharacter));
  KCD2S_CHECK_EQ(scene.game.forgotten.size(), std::size_t{1});
  // Quiet again: nothing more to take away.
  scene.driver.take_snapshot(true, LipsyncPose{}, {});
  scene.driver.drive_remote(5, kBody, Guards{});
  KCD2S_CHECK_EQ(scene.game.forgotten.size(), std::size_t{1});
}

KCD2S_TEST(voice_lipsync, the_scripts_talking_style_wins) {
  Scene scene;
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  scene.driver.drive_remote(5, kBody, Guards{});
  KCD2S_CHECK(scene.game.has_poses(kCharacter));
  Guards script;
  script.script_speaking = true;
  // Even with every other guard off and the voice live, the script's face clip plays.
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, script) == Drive::Script);
  KCD2S_CHECK(!scene.game.has_poses(kCharacter));
  // Also without a mix: still the script's, not the caller's fallback.
  scene.driver.take_snapshot(false, LipsyncPose{}, {});
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, script) == Drive::Script);
  // And over the player's own mouth.
  LipsyncPose own = talking(0.4f);
  scene.driver.take_snapshot(true, own, {});
  KCD2S_CHECK(scene.driver.drive_local(kOtherBody, script) == Drive::Script);
  KCD2S_CHECK(!scene.game.has_poses(kOtherCharacter));
}

KCD2S_TEST(voice_lipsync, a_closed_visor_dialogue_a_knockout_and_a_hidden_head_keep_it_still) {
  const auto check_guard = [&](Guards guards, bool local) {
    Scene scene;
    scene.driver.take_snapshot(true, talking(0.5f), one_talker(5, 0.6f));
    const auto drive = [&](const Guards& with) {
      return local ? scene.driver.drive_local(kBody, with)
                   : scene.driver.drive_remote(5, kBody, with);
    };
    KCD2S_CHECK(drive(Guards{}) == Drive::Moving);
    KCD2S_CHECK(scene.game.has_poses(kCharacter));
    KCD2S_CHECK(drive(guards) == Drive::Suppressed);
    KCD2S_CHECK(!scene.game.has_poses(kCharacter));
    // The guard gone, the mouth follows the voice again.
    KCD2S_CHECK(drive(Guards{}) == Drive::Moving);
    KCD2S_CHECK(scene.game.has_poses(kCharacter));
  };
  Guards visor;
  visor.visor_closed = true;
  check_guard(visor, false);
  check_guard(visor, true);
  Guards dialogue;
  dialogue.in_dialogue = true;
  check_guard(dialogue, true);
  Guards out_cold;
  out_cold.knocked_out_or_dead = true;
  check_guard(out_cold, false);
  check_guard(out_cold, true);
  Guards head;
  head.head_hidden = true;
  check_guard(head, true);
}

KCD2S_TEST(voice_lipsync, without_a_mix_the_caller_falls_back) {
  Scene scene;
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  scene.driver.drive_remote(5, kBody, Guards{});
  // The output stalled (or the listener went deaf): the poses are no longer live.
  scene.driver.take_snapshot(false, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, Guards{}) == Drive::Unavailable);
  KCD2S_CHECK(!scene.game.has_poses(kCharacter));
  // A suppressed mouth without a mix stays suppressed rather than falling back to the canned loop.
  Guards visor;
  visor.visor_closed = true;
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, visor) == Drive::Suppressed);
  // The player's own mouth needs no mix.
  scene.driver.take_snapshot(false, talking(0.5f), {});
  KCD2S_CHECK(scene.driver.drive_local(kBody, Guards{}) == Drive::Moving);
}

KCD2S_TEST(voice_lipsync, a_skeleton_without_speech_poses_falls_back) {
  Scene scene;
  scene.game.bodies[kBody].has_face = false;
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, Guards{}) == Drive::Unavailable);
  KCD2S_CHECK_EQ(scene.game.sets, 0);
  // Ids past the skeleton's joints count as none.
  Scene short_skeleton;
  short_skeleton.game.bodies[kBody].joints = 50;
  short_skeleton.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(short_skeleton.driver.drive_remote(5, kBody, Guards{}) == Drive::Unavailable);
  // Non-positive joint counts are rejected without looking up any joints and clear old poses.
  Scene zero_joints;
  zero_joints.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(zero_joints.driver.drive_remote(5, kBody, Guards{}) == Drive::Moving);
  KCD2S_CHECK(zero_joints.game.has_poses(kCharacter));
  const int lookups_before_zero = zero_joints.game.lookups;
  zero_joints.game.bodies[kBody].joints = 0;
  zero_joints.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(zero_joints.driver.drive_remote(5, kBody, Guards{}) == Drive::Unavailable);
  KCD2S_CHECK(!zero_joints.game.has_poses(kCharacter));
  KCD2S_CHECK_EQ(zero_joints.game.lookups, lookups_before_zero);
  zero_joints.game.bodies[kBody].joints = -3;
  zero_joints.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(zero_joints.driver.drive_remote(5, kBody, Guards{}) == Drive::Unavailable);
  KCD2S_CHECK_EQ(zero_joints.game.lookups, lookups_before_zero);
  // A sink that rejects the facial pose reports Unavailable so the caller can fall back.
  Scene rejected;
  rejected.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(rejected.driver.drive_remote(5, kBody, Guards{}) == Drive::Moving);
  rejected.game.accept_facial = false;
  rejected.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(rejected.driver.drive_remote(5, kBody, Guards{}) == Drive::Unavailable);
  KCD2S_CHECK(!rejected.game.has_poses(kCharacter));
  // No body, or a body without a character: nothing to move.
  KCD2S_CHECK(scene.driver.drive_remote(5, nullptr, Guards{}) == Drive::Unavailable);
  void* const stranger = &storage[6];
  KCD2S_CHECK(scene.driver.drive_remote(5, stranger, Guards{}) == Drive::Unavailable);
}

KCD2S_TEST(voice_lipsync, joints_are_looked_up_once_per_skeleton) {
  Scene scene;
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  scene.driver.drive_remote(5, kBody, Guards{});
  const int first = scene.game.lookups;
  KCD2S_CHECK_EQ(first, int(kLipsyncVisemes));
  for (int frame = 0; frame < 10; ++frame) {
    scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
    scene.driver.drive_remote(5, kBody, Guards{});
  }
  KCD2S_CHECK_EQ(scene.game.lookups, first);

  // Clothes that bring their own skeleton: the same character, another joint count and other
  // ids. The poses go on the new ids.
  scene.game.bodies[kBody].joints = 666;
  scene.game.bodies[kBody].first_joint = 300;
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.7f));
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, Guards{}) == Drive::Moving);
  KCD2S_CHECK_EQ(scene.game.lookups, first + int(kLipsyncVisemes));
  KCD2S_CHECK_EQ(scene.game.weight_of(kCharacter, 300 + int(viseme::kJawDrop)), 0.7f);
  KCD2S_CHECK_EQ(scene.game.weight_of(kCharacter, 100 + int(viseme::kJawDrop)), -1.0f);
}

KCD2S_TEST(voice_lipsync, a_new_character_takes_the_poses_off_the_old_one) {
  Scene scene;
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  scene.driver.drive_remote(5, kBody, Guards{});
  KCD2S_CHECK(scene.game.has_poses(kCharacter));
  // The body rebuilt with another look: another character on the same entity.
  scene.game.bodies[kBody].character = kNewCharacter;
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, Guards{}) == Drive::Moving);
  KCD2S_CHECK(!scene.game.has_poses(kCharacter));
  KCD2S_CHECK(scene.game.has_poses(kNewCharacter));
  KCD2S_CHECK_EQ(scene.game.forgotten.size(), std::size_t{1});
  KCD2S_CHECK(scene.game.forgotten[0] == kCharacter);
}

KCD2S_TEST(voice_lipsync, a_despawn_a_world_reset_and_an_undriven_body_are_cleaned_up) {
  Scene scene;
  scene.driver.take_snapshot(true, talking(0.4f), one_talker(5, 0.6f));
  scene.driver.drive_remote(5, kBody, Guards{});
  scene.driver.drive_local(kOtherBody, Guards{});
  KCD2S_CHECK_EQ(scene.driver.tracked(), std::size_t{2});

  // The replica despawns.
  scene.driver.forget(Holder(5));
  KCD2S_CHECK(!scene.game.has_poses(kCharacter));
  KCD2S_CHECK_EQ(scene.driver.tracked(), std::size_t{1});
  scene.driver.forget(Holder(5));
  KCD2S_CHECK_EQ(scene.game.forgotten.size(), std::size_t{1});

  // The world resets: every pose goes, and the copy with them.
  scene.driver.forget_all();
  KCD2S_CHECK(!scene.game.has_poses(kOtherCharacter));
  KCD2S_CHECK_EQ(scene.driver.tracked(), std::size_t{0});
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, Guards{}) == Drive::Unavailable);
  KCD2S_CHECK(scene.driver.drive_local(kOtherBody, Guards{}) == Drive::Quiet);

  // A body nobody drives any more (its field stopped coming): a few frames without it keep its
  // poses (no flicker while a replica is skipped), kUndrivenFrames take them away.
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  scene.driver.drive_remote(5, kBody, Guards{});
  KCD2S_CHECK(scene.game.has_poses(kCharacter));
  // The first copy ends the frame it was driven in; the next kUndrivenFrames find it undriven.
  for (std::uint64_t frame = 0; frame < Driver::kUndrivenFrames; ++frame) {
    scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  }
  KCD2S_CHECK(scene.game.has_poses(kCharacter));
  KCD2S_CHECK_EQ(scene.driver.tracked(), std::size_t{1});
  scene.driver.take_snapshot(true, LipsyncPose{}, one_talker(5, 0.6f));
  KCD2S_CHECK(!scene.game.has_poses(kCharacter));
  KCD2S_CHECK_EQ(scene.driver.tracked(), std::size_t{0});
}

KCD2S_TEST(voice_lipsync, broken_weights_are_held_to_what_the_face_takes) {
  Scene scene;
  LipsyncPose wild;
  wild.active = true;
  wild.weights[viseme::kJawDrop] = std::numeric_limits<float>::quiet_NaN();
  wild.weights[viseme::kLipPart] = 5.0f;
  wild.weights[viseme::kMouthStretch] = -2.0f;
  wild.weights[viseme::kRoundO] = std::numeric_limits<float>::infinity();
  scene.driver.take_snapshot(true, LipsyncPose{}, {{5, wild}});
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, Guards{}) == Drive::Moving);
  for (const FacialWeight& weight : scene.game.facial[kCharacter]) {
    KCD2S_CHECK(std::isfinite(weight.weight));
    KCD2S_CHECK(weight.weight >= 0.0f && weight.weight <= 1.0f);
  }
  KCD2S_CHECK_EQ(scene.game.weight_of(kCharacter, 100 + int(viseme::kJawDrop)), 0.0f);
  KCD2S_CHECK_EQ(scene.game.weight_of(kCharacter, 100 + int(viseme::kLipPart)), 1.0f);
  KCD2S_CHECK_EQ(scene.game.weight_of(kCharacter, 100 + int(viseme::kMouthStretch)), 0.0f);
  // Anything not finite is no weight at all, as the analyzer treats a broken sample.
  KCD2S_CHECK_EQ(scene.game.weight_of(kCharacter, 100 + int(viseme::kRoundO)), 0.0f);
}

KCD2S_TEST(voice_lipsync, suppression_takes_precedence_over_unavailable) {
  Scene scene;
  scene.game.bodies[kBody].has_face = false;
  scene.driver.take_snapshot(false, LipsyncPose{}, {});
  Guards visor;
  visor.visor_closed = true;
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, visor) == Drive::Suppressed);
  Guards unconscious;
  unconscious.knocked_out_or_dead = true;
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, unconscious) == Drive::Suppressed);
  Guards dialogue;
  dialogue.in_dialogue = true;
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, dialogue) == Drive::Suppressed);
  Guards hidden;
  hidden.head_hidden = true;
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, hidden) == Drive::Suppressed);
  // Even without a character, suppression still beats Unavailable.
  KCD2S_CHECK(scene.driver.drive_remote(5, nullptr, visor) == Drive::Suppressed);
  // Without suppression, missing poses/mix remains Unavailable.
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, Guards{}) == Drive::Unavailable);
  // Script speaking still beats suppression.
  Guards both;
  both.script_speaking = true;
  both.visor_closed = true;
  KCD2S_CHECK(scene.driver.drive_remote(5, kBody, both) == Drive::Script);
  KCD2S_CHECK(scene.driver.drive_remote(5, nullptr, both) == Drive::Script);
}
