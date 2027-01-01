// Live lip-sync: each body's mouth follows the voice heard from it. The voice engine turns every
// voice into the weights of the lower face's speech poses on its audio threads
// (kcds/voice/lipsync_analyzer.hpp) and hands over a copy once per frame; this puts them on the
// body's FA_POSE_* driver joints through the joint operator queue
// (pose_animation/joint_turns.hpp, set_facial), where the game's face model reads them. No hook,
// no signature and no network data of its own: the voice itself is what every screen gets.
//
// The mouth is left to the game (and the driver's poses taken away) when something else moves
// it or nobody would see it:
//   - the script's talking style (Player.setSpeaking) plays its own face clip: Drive::Script;
//   - no mix runs (no output device, deaf, a stalled output) or the skeleton has no speech
//     poses: Drive::Unavailable, and the caller may loop the canned talking clip instead while
//     the packets say the player talks;
//   - the game's own dialogue moves the face, the body is knocked out or dead, the visor is
//     down, or the local player's head is hidden in first person: Drive::Suppressed;
//   - the voice is silent: Drive::Quiet.
//
// Each body's joint ids belong to its skeleton, so they are looked up again when its character or
// its joint count changes (a new look, clothes that bring their own skeleton); a character that
// went has its poses taken away. This part knows nothing of the game: the Sink does the game's
// side (voice_client.cpp), and tests give their own.
//
// Engine thread.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../pose_animation/joint_turns.hpp"
#include "kcds/voice/lipsync_analyzer.hpp"

namespace kcds::runtime::voice::lipsync {

using kcds::voice::kLipsyncVisemes;
using kcds::voice::LipsyncPose;
using pose_animation::joint_turns::FacialWeight;

// Whose mouth: a replica by its player's network id, or the local player.
using Holder = std::uint64_t;
inline constexpr Holder kLocalHolder = Holder(1) << 32;

// The game's side.
class Sink {
 public:
  virtual ~Sink() = default;
  // The body's character (null without one), its skeleton's joint count and a joint's id by name
  // (-1 without it).
  virtual void* character(void* body) = 0;
  virtual int joint_count(void* body) = 0;
  virtual int joint_id(void* body, const char* name) = 0;
  // The character's face poses (joint_turns::set_facial and forget_facial).
  // Returns false if the sink cannot accept the pose.
  virtual bool set_facial(void* character, std::vector<FacialWeight> weights) = 0;
  virtual void forget_facial(void* character) = 0;
};

// What keeps a mouth from following its voice this frame.
struct Guards {
  bool script_speaking = false;
  bool in_dialogue = false;
  bool knocked_out_or_dead = false;
  bool visor_closed = false;
  bool head_hidden = false;
};

enum class Drive : std::uint8_t {
  Moving,
  Quiet,
  Suppressed,
  Script,
  Unavailable,
};

class Driver {
 public:
  explicit Driver(Sink& sink);
  Driver(const Driver&) = delete;
  Driver& operator=(const Driver&) = delete;

  // Once per frame: the voice engine's copy (VoiceEngine::lipsync_snapshot). A body not driven
  // for kUndrivenFrames copies (its replica went without a word, the local player left the world)
  // has its poses taken away; a frame or two without it (a replica skipped while its body is
  // rebuilt) keeps them, so the mouth does not flicker.
  void take_snapshot(bool mixing, const LipsyncPose& local,
                     const std::vector<std::pair<std::uint32_t, LipsyncPose>>& remotes);

  // A replica's mouth, and the local player's, this frame.
  Drive drive_remote(std::uint32_t player, void* body, const Guards& guards);
  Drive drive_local(void* body, const Guards& guards);

  // The body went (a replica despawned): its poses are taken away.
  void forget(Holder holder);
  // Every body (a world reset, the session's end): the copy is forgotten too.
  void forget_all();

  static constexpr std::uint64_t kUndrivenFrames = 30;

  // For the tests: how many bodies it keeps.
  std::size_t tracked() const {
    return entries_.size();
  }

 private:
  struct Entry {
    void* character = nullptr;
    int joint_count = -1;
    std::array<int, kLipsyncVisemes> joints{};
    bool any_joint = false;
    // Whether the character has poses from here now.
    bool pushed = false;
    std::uint64_t frame = 0;
  };

  // pose null: no live voice for this body.
  Drive drive(Holder holder, void* body, const LipsyncPose* pose, const Guards& guards);
  void resolve(Entry& entry, void* body, void* character, int joint_count);
  void let_go(Entry& entry);

  Sink& sink_;
  bool mixing_ = false;
  LipsyncPose local_{};
  std::unordered_map<std::uint32_t, LipsyncPose> remotes_;
  std::unordered_map<Holder, Entry> entries_;
  std::uint64_t frame_ = 1;
};

}  // namespace kcds::runtime::voice::lipsync
