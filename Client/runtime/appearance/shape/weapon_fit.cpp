#include "weapon_fit.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <set>

#include "step_room.hpp"

namespace kcds::runtime::appearance::shape {
namespace {

namespace ik = animation::hand_ik;

// The joints worn weapons hang on, and the body joint each keeps its place to where that is not its
// parent. A woman's slots hang elsewhere in her skeleton but are placed as on a man
// (female_retarget.cpp), so next to her own parent they move whenever she bends. Nothing held in a
// hand is among them. An axe and a quiver hang down along the skirt.
struct Slot {
  const char* name;
  const char* placed_on = nullptr;
  bool hangs_down = false;
};
constexpr Slot kSlots[] = {{"LeftWeaponSecondaryBelt", "Spine1"},
                           {"LeftWeaponSheath", "Spine1"},
                           {"LeftWeaponEnd", "Spine1"},
                           {"LeftWeaponSlot", "Spine1"},
                           {"RightWeaponRoot", nullptr, true},
                           {"RightWeaponSlot"},
                           {"DaggerSlot"},
                           {"BackSlot_bow"},
                           {"BackSlot_crossbow"},
                           {"BackSlot_quiver", "Hips", true},
                           {"BackSlot_shield"}};

bool is_slot(const std::string& joint) {
  return std::any_of(std::begin(kSlots), std::end(kSlots),
                     [&](const Slot& slot) { return joint == slot.name; });
}

// A hand this near to where a weapon was goes all the way with it, one this far away not at all
// (metres). In the clips the left hand rests up to 14 cm from the scabbard, and the right hand
// hangs more than 35 cm away from it.
constexpr float kHandOnWeapon = 0.15f;
constexpr float kHandAway = 0.30f;

// A skirt grows more the farther down it is, so what hangs along it leans out with it: by what the
// clothes do this far below its upper end (metres), and at most so much (radians).
constexpr float kLiesDown = 0.15f;
constexpr float kMostLean = 0.14f;
// What hangs straight down lies on the skirt as far as this, a scabbard only right below its mouth.
constexpr float kAlongSkirt = 0.35f;

// Ignore sub-10-micron displacements and tiny rotations so division never overflows on near-zero
// values.
constexpr float kMinLength = 1e-5f;
constexpr float kMinTurn = 1e-6f;

bool is_finite(const Vector3& v) {
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool is_finite_vec3(const float (&v)[3]) {
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool is_finite_quat(const float (&q)[4]) {
  return std::isfinite(q[0]) && std::isfinite(q[1]) && std::isfinite(q[2]) && std::isfinite(q[3]);
}

bool is_finite_quat(const std::array<float, 4>& q) {
  return std::isfinite(q[0]) && std::isfinite(q[1]) && std::isfinite(q[2]) && std::isfinite(q[3]);
}

bool is_finite(const ik::QuatT& joint) {
  return is_finite_quat(joint.q) && is_finite_vec3(joint.t);
}

bool has_way(const WeaponWay& way) {
  return (is_finite(way.by) && length_of(way.by) > kMinLength) ||
         (is_finite(way.turn) && length_of(way.turn) > kMinLength);
}

bool has_move(const WeaponMove& move) {
  if (!is_finite(move.by) || !is_finite(move.pivot) || !is_finite_quat(move.turn)) {
    return false;
  }
  const bool moves = length_of(move.by) > kMinLength;
  const float sin_half = std::hypot(move.turn[0], move.turn[1], move.turn[2]);
  const bool turns = sin_half > kMinTurn || std::fabs(move.turn[3] - 1.0f) > kMinTurn;
  return moves || turns;
}

Vector3 on_axes(const float q[4], const Vector3& move) {
  const float inverse[] = {-q[0], -q[1], -q[2], q[3]};
  Vector3 local{};
  animation::arm_ik::rotate(inverse, move.data(), local.data());
  return local;
}

Vector3 position(const ik::QuatT& joint) {
  return {joint.t[0], joint.t[1], joint.t[2]};
}

// How far what lies on the clothes at a place goes with a part: as far as a skirt there, which
// makes room for the steps of a body that stands with its hips at this height.
Vector3 clothes_move(const WeaponPart& part, const Vector3& place, float hips) {
  if (!part.file || part.part >= part.file->parts.size() || !is_finite(place)) {
    return {};
  }
  constexpr float kApart = 0.02f;
  const auto move_at = [&](float below) {
    return weapon_move(*part.file, part.file->parts[part.part],
                       {place[0], place[1], place[2] - below});
  };
  const Vector3 move = move_at(0.0f);
  if (!is_finite(move)) {
    return {};
  }
  const float own = length_of(move);
  if (!std::isfinite(hips) || !std::isfinite(own) || own <= kMinLength) {
    return move;
  }
  const float below_hips = hips - place[2];
  const Vector3 away = off_trunk(part.file->middle, place);
  if (!std::isfinite(below_hips) || below_hips <= 0.0f || !is_finite(away)) {
    return move;
  }
  const float outward = dot(move, away);
  if (!std::isfinite(outward) || outward <= 0.0f) {
    return move;
  }
  float farthest = own;
  for (float below = kApart; below < kStepEnds; below += kApart) {
    const Vector3 lower = move_at(below);
    const float lower_len = length_of(lower);
    if (is_finite(lower) && std::isfinite(lower_len)) {
      farthest = std::max(farthest, lower_len * counts_in_step(below));
    }
  }
  const float further = further_for_step(own, farthest, below_hips);
  const float scale = further / own;
  if (!std::isfinite(scale)) {
    return move;
  }
  const Vector3 result = moved(move, move, scale);
  return is_finite(result) ? result : move;
}

// How a weapon with its upper end at `mouth` and its far end at `tip` goes with a part. The mouth
// of a scabbard is where it lies against the body: the hilt stands in the air, where the same
// growth is farther. It never leans in, also when a part makes the body slimmer.
WeaponWay hanging_way(const WeaponPart& part, const Vector3& mouth, const Vector3& tip, float along,
                      float hips) {
  if (!part.file || part.part >= part.file->parts.size() || !is_finite(mouth) || !is_finite(tip) ||
      !std::isfinite(along)) {
    return {};
  }
  WeaponWay way{clothes_move(part, mouth, hips), {}};
  if (!is_finite(way.by)) {
    return {};
  }
  const Vector3 down = minus(tip, mouth);
  const float length = length_of(down);
  const float distance = length_of(way.by);
  if (!std::isfinite(length) || length <= kMinLength || !std::isfinite(distance) ||
      distance <= kMinLength) {
    return way;
  }
  const Vector3 away = off_trunk(part.file->middle, mouth);
  if (!is_finite(away)) {
    return way;
  }
  const float outward = dot(way.by, away);
  if (!std::isfinite(outward)) {
    return way;
  }
  const bool inwards = outward < 0.0f;
  const Vector3 out = moved({}, way.by, (inwards ? -1.0f : 1.0f) / distance);
  if (!is_finite(out)) {
    return way;
  }
  float lean = 0.0f;
  constexpr float kApart = 0.05f;
  for (float far_down = kLiesDown; far_down < along + kApart / 2; far_down += kApart) {
    const Vector3 below = clothes_move(part, moved(mouth, down, far_down / length), hips);
    if (!is_finite(below)) {
      continue;
    }
    const float extra = dot(minus(below, way.by), out) / far_down;
    if (std::isfinite(extra)) {
      lean = std::max(lean, extra);
    }
  }
  lean = std::min(lean, kMostLean);
  const Vector3 turn = moved({}, cross(down, out), lean / length);
  if (is_finite(turn)) {
    way.turn = turn;
  }
  return way;
}

bool hand_goal(const ik::Pose& pose, const Vector3& hand, const WeaponMount& mount,
               const WeaponMove& move, float& away_out, Vector3& to_out) {
  if (!has_move(move)) {
    return false;
  }
  float away = kHandAway;
  for (const int joint : mount.held_at) {
    if (joint < 0 || joint >= pose.count || !is_finite(pose.absolute[joint])) {
      continue;
    }
    const Vector3 before = move.before(position(pose.absolute[joint]));
    if (!is_finite(before)) {
      continue;
    }
    const float distance = length_of(minus(hand, before));
    if (std::isfinite(distance)) {
      away = std::min(away, distance);
    }
  }
  const float share = std::clamp((kHandAway - away) / (kHandAway - kHandOnWeapon), 0.0f, 1.0f);
  if (!(share > 0.0f && std::isfinite(share))) {
    return false;
  }
  const Vector3 after = move.after(hand);
  if (!is_finite(after)) {
    return false;
  }
  const Vector3 to = moved(hand, minus(after, hand), share * share * (3.0f - 2.0f * share));
  if (!is_finite(to)) {
    return false;
  }
  away_out = away;
  to_out = to;
  return true;
}

}  // namespace

WeaponParts weapon_parts(const std::vector<Layer>& layers) {
  WeaponParts parts;
  std::set<std::string> seen;
  for (const Layer& layer : layers) {
    // The weights of repeated files have already been added. Leaving layers still have a weight.
    if (!layer.file || !layer.models.empty() || !seen.insert(layer.path).second) {
      continue;
    }
    for (std::size_t index = 0; index < layer.file->parts.size(); ++index) {
      const FilePart& part = layer.file->parts[index];
      if (part.growth || part.moves || part.hanging) {
        parts.push_back({shape_name(layer, part.name), layer.file, index});
      }
    }
  }
  return parts;
}

std::vector<WeaponMount> weapon_mounts(const ik::Pose& pose, const WeaponParts& parts,
                                       const std::function<int(const char*)>& joint_id,
                                       const std::function<const ik::QuatT*(int)>& rest) {
  if (pose.count <= 0 || !pose.parents || !pose.absolute || !pose.relative || !joint_id || !rest) {
    return {};
  }
  std::vector<int> roots(pose.count, -1);
  std::vector<int> slots;
  std::vector<int> placed_on(pose.count, -1);
  std::vector<bool> hangs_down(pose.count, false);
  for (const Slot& slot : kSlots) {
    const int joint = joint_id(slot.name);
    if (joint >= 0 && joint < pose.count) {
      roots[joint] = joint;
      slots.push_back(joint);
      placed_on[joint] = slot.placed_on ? joint_id(slot.placed_on) : -1;
      hangs_down[joint] = slot.hangs_down;
    }
  }
  // The belt can carry the sheath, or the sheath can hang directly on the spine.
  for (int joint = 0; joint < pose.count; ++joint) {
    const auto parent = pose.parents[joint];
    if (parent != ik::kNoParent && parent < pose.count && roots[parent] >= 0) {
      roots[joint] = roots[parent];
    }
  }
  // Even when the sword or the far end is on another branch it needs the exact same translation.
  const int sheath = joint_id("LeftWeaponSheath");
  const int tip = joint_id("LeftWeaponEnd");
  const int belt = joint_id("LeftWeaponSecondaryBelt");
  const int hips = joint_id("Hips");
  const ik::QuatT* hips_rest = hips >= 0 && hips < pose.count ? rest(hips) : nullptr;
  const float hips_height = hips_rest && is_finite(*hips_rest) ? hips_rest->t[2] : -INFINITY;
  if (sheath >= 0 && sheath < pose.count) {
    for (const int joint : {joint_id("LeftWeaponSlot"), tip}) {
      if (joint >= 0 && joint < pose.count && roots[joint] != roots[sheath]) {
        const int branch = roots[joint];
        std::replace(roots.begin(), roots.end(), branch, roots[sheath]);
      }
    }
  }
  std::vector<WeaponMount> mounts;
  for (int root = 0; root < pose.count; ++root) {
    if (roots[root] != root || pose.parents[root] == ik::kNoParent ||
        pose.parents[root] >= pose.count) {
      continue;
    }
    const int placed = placed_on[root];
    const int body = placed >= 0 && placed < pose.count ? placed : pose.parents[root];
    const ik::QuatT* bind = rest(body);
    if (!bind || !is_finite(*bind)) {
      continue;
    }
    WeaponMount mount{body, {}, {}, {}, std::vector<WeaponWay>(parts.size()), root};
    for (int joint = 0; joint < pose.count; ++joint) {
      if (roots[joint] == root) {
        mount.carried.push_back(joint);
        const auto above = pose.parents[joint];
        if (above != ik::kNoParent && above < pose.count && roots[above] != root) {
          mount.roots.push_back(joint);
        }
      }
    }
    const bool is_scabbard = sheath >= 0 && sheath < pose.count && roots[sheath] == root;
    // The clips swing a man's scabbard when he crouches, so its place is the skeleton's own. The
    // other slots keep still on their body joint: taking them from the pose keeps the retarget's
    // placement, which a woman's skeleton does not know.
    const bool swung_by_clips = is_scabbard && pose.parents[root] == body;
    const auto resting = [&](int joint) -> std::optional<Vector3> {
      const ik::QuatT* own = swung_by_clips ? rest(joint) : nullptr;
      if (own) {
        return is_finite(*own) ? std::optional<Vector3>(position(*own)) : std::nullopt;
      }
      if (!is_finite(pose.absolute[body]) || !is_finite(pose.absolute[joint])) {
        return std::nullopt;
      }
      const ik::QuatT placed =
          ik::compose(*bind, ik::relative_to(pose.absolute[body], pose.absolute[joint]));
      return is_finite(placed) ? std::optional<Vector3>(position(placed)) : std::nullopt;
    };
    for (const int joint : slots) {
      if (roots[joint] == root && joint != tip && joint != belt) {
        mount.held_at.push_back(joint);
      }
    }
    if (is_scabbard) {
      mount.pivot = sheath;
    }
    const std::optional<Vector3> place = resting(mount.pivot);
    if (!place) {
      continue;
    }
    Vector3 end = *place;
    float along = kLiesDown;
    if (is_scabbard && tip >= 0 && tip < pose.count) {
      const std::optional<Vector3> tip_place = resting(tip);
      if (!tip_place) {
        continue;
      }
      end = *tip_place;
    } else if (hangs_down[root]) {
      end[2] -= kAlongSkirt;
      along = kAlongSkirt;
    }
    for (std::size_t index = 0; index < parts.size(); ++index) {
      const WeaponWay way = hanging_way(parts[index], *place, end, along, hips_height);
      const Vector3 local_by = on_axes(bind->q, way.by);
      const Vector3 local_turn = on_axes(bind->q, way.turn);
      if (is_finite(local_by) && is_finite(local_turn)) {
        mount.ways[index] = {local_by, local_turn};
      }
    }
    if (std::any_of(mount.ways.begin(), mount.ways.end(),
                    [](const WeaponWay& way) { return has_way(way); })) {
      mounts.push_back(std::move(mount));
    }
  }
  return mounts;
}

Vector3 WeaponMove::after(const Vector3& place) const {
  const Vector3 off = minus(place, pivot);
  Vector3 turned{};
  animation::arm_ik::rotate(turn.data(), off.data(), turned.data());
  return moved(moved(pivot, turned, 1.0f), by, 1.0f);
}

Vector3 WeaponMove::before(const Vector3& place) const {
  return moved(pivot, on_axes(turn.data(), minus(minus(place, by), pivot)), 1.0f);
}

void WeaponMount::blend(const std::vector<float>& weights) {
  way = {};
  const std::size_t count = std::min(ways.size(), weights.size());
  for (std::size_t index = 0; index < count; ++index) {
    if (!std::isfinite(weights[index]) || !is_finite(ways[index].by) ||
        !is_finite(ways[index].turn)) {
      continue;
    }
    way.by = moved(way.by, ways[index].by, weights[index]);
    way.turn = moved(way.turn, ways[index].turn, weights[index]);
  }
  if (!is_finite(way.by)) {
    way.by = {};
  }
  if (!is_finite(way.turn)) {
    way.turn = {};
  }
}

WeaponMove WeaponMount::apply(ik::Pose& pose) const {
  WeaponMove move;
  if (!pose.absolute || !pose.relative || !pose.parents || pose.count <= 0) {
    return move;
  }
  if (!is_finite(way.by) || !is_finite(way.turn)) {
    return move;
  }
  const bool moves = length_of(way.by) > kMinLength;
  const float angle = length_of(way.turn);
  const bool turns = angle > kMinLength;
  if (!moves && !turns) {
    return move;
  }
  if (body < 0 || body >= pose.count || pivot < 0 || pivot >= pose.count) {
    return move;
  }
  if (!is_finite(pose.absolute[body]) || !is_finite(pose.absolute[pivot])) {
    return move;
  }
  const float* axes = pose.absolute[body].q;
  if (moves) {
    animation::arm_ik::rotate(axes, way.by.data(), move.by.data());
  }
  move.pivot = position(pose.absolute[pivot]);
  if (turns) {
    Vector3 about{};
    animation::arm_ik::rotate(axes, way.turn.data(), about.data());
    if (!is_finite(about)) {
      return {};
    }
    const float scale = std::sin(angle / 2) / angle;
    for (int axis = 0; axis < 3; ++axis) {
      move.turn[axis] = about[axis] * scale;
    }
    move.turn[3] = std::cos(angle / 2);
  }
  if (!is_finite(move.by) || !is_finite(move.pivot) || !is_finite_quat(move.turn)) {
    return {};
  }
  for (const int joint : carried) {
    if (joint < 0 || joint >= pose.count) {
      continue;
    }
    ik::QuatT& now = pose.absolute[joint];
    if (!is_finite(now)) {
      continue;
    }
    const Vector3 place = move.after(position(now));
    float turned[4];
    ik::multiply(move.turn.data(), now.q, turned);
    if (!is_finite(place) || !is_finite_quat(turned)) {
      continue;
    }
    std::copy(place.begin(), place.end(), now.t);
    std::copy(turned, turned + 4, now.q);
  }
  // Everything below the roots keeps its place on them, and with it its swing.
  for (const int root : roots) {
    if (root < 0 || root >= pose.count) {
      continue;
    }
    const auto parent = pose.parents[root];
    if (parent == ik::kNoParent || parent >= pose.count) {
      continue;
    }
    if (!is_finite(pose.absolute[parent]) || !is_finite(pose.absolute[root])) {
      continue;
    }
    const ik::QuatT rel = ik::relative_to(pose.absolute[parent], pose.absolute[root]);
    if (is_finite(rel)) {
      pose.relative[root] = rel;
    }
  }
  return move;
}

bool valid_arm_pose(const ik::Pose& pose, const ik::Chain& arm) {
  if (!pose.absolute || !pose.relative || !pose.parents || pose.count <= 0) {
    return false;
  }
  for (const int joint : {arm.upper, arm.fore, arm.hand, arm.grip}) {
    if (joint < 0 || joint >= pose.count || !is_finite(pose.absolute[joint])) {
      return false;
    }
    const auto parent = pose.parents[joint];
    if (parent != ik::kNoParent && (parent >= pose.count || !is_finite(pose.absolute[parent]))) {
      return false;
    }
  }
  for (const int joint : arm.below) {
    if (joint < 0 || joint >= pose.count || !is_finite(pose.relative[joint])) {
      return false;
    }
    const auto parent = pose.parents[joint];
    if (parent != ik::kNoParent && parent >= pose.count) {
      return false;
    }
  }
  return true;
}

void bring_hand(ik::Pose& pose, const ik::Chain& arm, const WeaponMount& mount,
                const WeaponMove& move) {
  if (!valid_arm_pose(pose, arm)) {
    return;
  }
  const Vector3 hand = position(pose.absolute[arm.grip]);
  float away = 0.0f;
  Vector3 to{};
  if (!hand_goal(pose, hand, mount, move, away, to)) {
    return;
  }
  const float shift = length_of(minus(to, hand));
  if (!std::isfinite(shift) || shift <= kMinLength) {
    return;
  }
  ik::Goal goal;
  std::copy(to.begin(), to.end(), goal.position);
  ik::solve(pose, arm, goal);
}

void bring_hand(ik::Pose& pose, const ik::Chain& arm, const std::vector<WeaponMount>& mounts,
                const std::vector<WeaponMove>& moves) {
  if (!valid_arm_pose(pose, arm)) {
    return;
  }
  const Vector3 hand = position(pose.absolute[arm.grip]);
  const std::size_t count = std::min(mounts.size(), moves.size());
  bool found = false;
  float best_away = kHandAway;
  float best_shift = -1.0f;
  Vector3 best_to = hand;
  for (std::size_t index = 0; index < count; ++index) {
    float away = 0.0f;
    Vector3 to{};
    if (!hand_goal(pose, hand, mounts[index], moves[index], away, to)) {
      continue;
    }
    const float shift = length_of(minus(to, hand));
    if (!std::isfinite(shift)) {
      continue;
    }
    if (!found || away + 1e-6f < best_away ||
        (std::fabs(away - best_away) <= 1e-6f && shift > best_shift)) {
      best_away = away;
      best_shift = shift;
      best_to = to;
      found = true;
    }
  }
  if (!found || !std::isfinite(best_shift) || best_shift <= kMinLength) {
    return;
  }
  ik::Goal goal;
  std::copy(best_to.begin(), best_to.end(), goal.position);
  ik::solve(pose, arm, goal);
}

void leave_weapons_to_joints(const refit::SkinFile& skin, std::vector<PartMoves>& parts) {
  if (std::none_of(parts.begin(), parts.end(), [&](const PartMoves& part) {
        return part.whole_body && part.moves.size() == skin.influences.size();
      })) {
    return;
  }
  std::vector<bool> carried(skin.joints.size());
  for (std::size_t index = 0; index < skin.joints.size(); ++index) {
    const auto& joint = skin.joints[index];
    carried[index] = (joint.parent >= 0 && joint.parent < int(index) && carried[joint.parent]) ||
                     is_slot(joint.name);
  }
  if (std::none_of(carried.begin(), carried.end(), [](bool held) { return held; })) {
    return;
  }
  for (std::size_t vertex = 0; vertex < skin.influences.size(); ++vertex) {
    const refit::Influence& influence = skin.influences[vertex];
    float all = 0.0f;
    float held = 0.0f;
    bool valid = true;
    for (std::size_t k = 0; k < influence.joints.size(); ++k) {
      const float weight = influence.weights[k];
      if (!std::isfinite(weight) || weight < 0.0f) {
        valid = false;
        break;
      }
      all += weight;
      if (influence.joints[k] < carried.size() && carried[influence.joints[k]]) {
        held += weight;
      }
    }
    if (valid && all > 0.0f && std::isfinite(all) && held > 0.0f && std::isfinite(held)) {
      const float keep = 1.0f - std::clamp(held / all, 0.0f, 1.0f);
      for (PartMoves& part : parts) {
        if (part.whole_body && part.moves.size() == skin.influences.size()) {
          part.moves[vertex] = moved({}, part.moves[vertex], keep);
        }
      }
    }
  }
}

}  // namespace kcds::runtime::appearance::shape
