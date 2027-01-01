#include "voice_lipsync.hpp"

#include <cmath>

namespace kcds::runtime::voice::lipsync {
namespace {

namespace viseme = kcds::voice::viseme;

// A weight the face model can take: finite, 0 to 1.
float face_weight(float weight) {
  if (!std::isfinite(weight) || weight < 0.0f) {
    return 0.0f;
  }
  return weight > 1.0f ? 1.0f : weight;
}

bool suppressed(const Guards& guards) {
  return guards.in_dialogue || guards.knocked_out_or_dead || guards.visor_closed ||
         guards.head_hidden;
}

}  // namespace

Driver::Driver(Sink& sink) : sink_(sink) {
}

void Driver::take_snapshot(bool mixing, const LipsyncPose& local,
                           const std::vector<std::pair<std::uint32_t, LipsyncPose>>& remotes) {
  for (auto it = entries_.begin(); it != entries_.end();) {
    if (frame_ - it->second.frame >= kUndrivenFrames) {
      let_go(it->second);
      it = entries_.erase(it);
    } else {
      ++it;
    }
  }
  frame_ += 1;
  mixing_ = mixing;
  local_ = local;
  remotes_.clear();
  if (mixing) {
    for (const auto& [player, pose] : remotes) {
      remotes_[player] = pose;
    }
  }
}

Drive Driver::drive_remote(std::uint32_t player, void* body, const Guards& guards) {
  static const LipsyncPose kSilent{};
  const LipsyncPose* pose = nullptr;
  if (mixing_) {
    const auto found = remotes_.find(player);
    pose = found != remotes_.end() ? &found->second : &kSilent;
  }
  return drive(Holder(player), body, pose, guards);
}

Drive Driver::drive_local(void* body, const Guards& guards) {
  // The player's own microphone needs no mix: its pose is live whenever the engine runs (and
  // closed when it does not).
  return drive(kLocalHolder, body, &local_, guards);
}

Drive Driver::drive(Holder holder, void* body, const LipsyncPose* pose, const Guards& guards) {
  void* character = body ? sink_.character(body) : nullptr;
  if (!character) {
    forget(holder);
    if (guards.script_speaking) {
      return Drive::Script;
    }
    return suppressed(guards) ? Drive::Suppressed : Drive::Unavailable;
  }
  Entry& entry = entries_[holder];
  entry.frame = frame_;
  const int joint_count = sink_.joint_count(body);
  if (entry.character != character || entry.joint_count != joint_count) {
    // Another character (a new look, a respawn) has its own skeleton: the old one's poses go.
    if (entry.pushed && entry.character != character) {
      sink_.forget_facial(entry.character);
      entry.pushed = false;
    }
    resolve(entry, body, character, joint_count);
  }
  if (guards.script_speaking) {
    let_go(entry);
    return Drive::Script;
  }
  if (suppressed(guards)) {
    let_go(entry);
    return Drive::Suppressed;
  }
  if (!pose || !entry.any_joint) {
    let_go(entry);
    return Drive::Unavailable;
  }
  if (!pose->active) {
    let_go(entry);
    return Drive::Quiet;
  }
  std::vector<FacialWeight> weights;
  weights.reserve(kLipsyncVisemes);
  for (std::size_t i = 0; i < kLipsyncVisemes; ++i) {
    if (entry.joints[i] < 0) {
      continue;
    }
    FacialWeight weight;
    weight.joint = entry.joints[i];
    // The strongest closure stays at rest while the voice moves the mouth.
    weight.weight = i == viseme::kCloseMax ? 0.0f : face_weight(pose->weights[i]);
    weights.push_back(weight);
  }
  if (!sink_.set_facial(character, std::move(weights))) {
    let_go(entry);
    return Drive::Unavailable;
  }
  entry.pushed = true;
  return Drive::Moving;
}

void Driver::resolve(Entry& entry, void* body, void* character, int joint_count) {
  entry.character = character;
  entry.joint_count = joint_count;
  entry.any_joint = false;
  entry.joints.fill(-1);
  if (joint_count <= 0) {
    return;
  }
  for (std::size_t i = 0; i < kLipsyncVisemes; ++i) {
    const int id = sink_.joint_id(body, kcds::voice::kLipsyncJoints[i]);
    // An id past the skeleton's joints is none of its joints.
    const bool valid = id >= 0 && id < joint_count;
    entry.joints[i] = valid ? id : -1;
    if (valid) {
      entry.any_joint = true;
    }
  }
}

void Driver::let_go(Entry& entry) {
  if (entry.pushed && entry.character) {
    sink_.forget_facial(entry.character);
  }
  entry.pushed = false;
}

void Driver::forget(Holder holder) {
  const auto found = entries_.find(holder);
  if (found == entries_.end()) {
    return;
  }
  let_go(found->second);
  entries_.erase(found);
}

void Driver::forget_all() {
  for (auto& [holder, entry] : entries_) {
    let_go(entry);
  }
  entries_.clear();
  mixing_ = false;
  local_ = LipsyncPose{};
  remotes_.clear();
}

}  // namespace kcds::runtime::voice::lipsync
