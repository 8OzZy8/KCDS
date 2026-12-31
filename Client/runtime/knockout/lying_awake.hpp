// The local player's body left lying as a ragdoll after a revive.
//
// The game gets a body up through its fallen action (the ragdoll action a blow's knock-out runs,
// with its fallen restriction) and the getting up that follows it. A body laid down by the
// sleeping ragdoll profile alone (setHealth(0, { fall: true })) has no such action: nothing gets
// it up when its unconsciousness ends, and the player lay awake, unable to move. It is made alive
// again instead, told by the body itself and not by who laid it down.
#pragma once

#include <cstdint>

namespace kcds::runtime::knockout {

struct LyingBody {
  // The physics is a ragdoll (sleeping or not).
  bool ragdoll = false;
  // The game's fallen action or its getting up runs on the body and ends the fall itself.
  bool game_owns_fall = false;
  bool unconscious = false;
};

// Whether a revive has to make the body alive itself, before its unconsciousness ends.
inline bool revive_stands_body_up(const LyingBody& body) {
  return body.ragdoll && !body.game_owns_fall;
}

// After a revive: a body still lying awake with nothing of the game's to get it up.
class LyingAwake {
 public:
  // Longer than the frames between the game's fallen action and its getting up.
  static constexpr std::uint64_t kWaitMs = 1500;
  // Only a fall from before the revive is its business: a later one (a trample) ends itself.
  static constexpr std::uint64_t kWatchMs = 10000;

  void revived(std::uint64_t now_ms) {
    watching_ = true;
    revived_ms_ = now_ms;
    lying_ = false;
  }

  void clear() {
    watching_ = false;
    lying_ = false;
  }

  // Each frame. True once when the body has to be made alive.
  bool update(std::uint64_t now_ms, const LyingBody& body) {
    if (!watching_) {
      return false;
    }
    // On its feet, or the revive is long past.
    if (!body.ragdoll || now_ms - revived_ms_ > kWatchMs) {
      clear();
      return false;
    }
    if (body.game_owns_fall || body.unconscious) {
      lying_ = false;
      return false;
    }
    if (!lying_) {
      lying_ = true;
      lying_since_ms_ = now_ms;
      return false;
    }
    if (now_ms - lying_since_ms_ < kWaitMs) {
      return false;
    }
    clear();
    return true;
  }

 private:
  bool watching_ = false;
  bool lying_ = false;
  std::uint64_t revived_ms_ = 0;
  std::uint64_t lying_since_ms_ = 0;
};

}  // namespace kcds::runtime::knockout
