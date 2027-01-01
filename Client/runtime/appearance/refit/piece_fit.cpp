#include "piece_fit.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>

#include "../../animation/female_retarget.hpp"
#include "../cut/skin_rewrite.hpp"
#include "hanging.hpp"

namespace kcds::runtime::appearance::refit {
namespace {

using Vec3 = std::array<float, 3>;

// How near a simulated vertex lies to the joint it moves, as the game looks for it (metres).
constexpr float kDrivenWithin = 0.01f;
// A skirt is widened whole from this far below its top on (metres): at the thighs, not at the hips.
constexpr float kWidensOver = 0.30f;
// Armour that lies close over a skirt ends less than this far below its top, and is not widened.
constexpr float kArmourEnds = 0.12f;
// So much closer lies the top of a skirt under armour (metres), as his waist left more room between
// them: whole as far down as this, then less and less. Lower down hose would come through it.
constexpr float kUnderArmour = 0.006f;
constexpr float kDrawnIn = 0.06f;
constexpr float kDrawnInLess = 0.04f;
// Nearer to its middle line than this it is widened less.
constexpr float kMiddle = 0.08f;

std::vector<Vec3> points_of(const std::vector<float>& positions) {
  std::vector<Vec3> points;
  for (std::size_t at = 0; at + 2 < positions.size(); at += 3) {
    points.push_back({positions[at], positions[at + 1], positions[at + 2]});
  }
  return points;
}

// How the simulated vertex that drives a joint moves, if one does.
std::optional<Vec3> driven_shift(const Vec3& place, const SimulatedMesh& simulated) {
  float nearest = kDrivenWithin * kDrivenWithin;
  const Vec3* before = nullptr;
  const Vec3* after = nullptr;
  for (std::size_t vertex = 0; vertex < simulated.before.size(); ++vertex) {
    float squared = 0.0f;
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const float part = simulated.before[vertex][axis] - place[axis];
      squared += part * part;
    }
    if (squared < nearest) {
      nearest = squared;
      before = &simulated.before[vertex];
      after = &simulated.after[vertex];
    }
  }
  if (!before) {
    return std::nullopt;
  }
  return Vec3{(*after)[0] - (*before)[0], (*after)[1] - (*before)[1], (*after)[2] - (*before)[2]};
}

// How a joint she lacks moves with the body beside it.
Vec3 shift_beside(const Vec3& place, const BodyField& field) {
  float distance = 0.0f;
  Vec3 shift = field.surface_move_at(place, distance);
  const Vec3 move = field.move_at({place[0] + shift[0], place[1] + shift[1], place[2] + shift[2]});
  for (std::size_t axis = 0; axis < 3; ++axis) {
    shift[axis] += move[axis];
  }
  return shift;
}

// How the simulated mesh moves around a place: a mean of its nearest few vertices.
Vec3 simulated_move_at(const float* place, const SimulatedMesh& simulated) {
  constexpr std::size_t kNearest = 4;
  constexpr float kSame = 1e-7f;
  std::array<std::pair<float, std::size_t>, kNearest> nearest;
  nearest.fill({std::numeric_limits<float>::max(), 0});
  for (std::size_t vertex = 0; vertex < simulated.before.size(); ++vertex) {
    float squared = 0.0f;
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const float part = simulated.before[vertex][axis] - place[axis];
      squared += part * part;
    }
    if (squared < nearest.back().first) {
      nearest.back() = {squared, vertex};
      std::sort(nearest.begin(), nearest.end());
    }
  }
  Vec3 move{};
  float whole = 0.0f;
  for (const auto& [squared, vertex] : nearest) {
    // A place not filled by a vertex counts for nothing, and neither does one without its move.
    if (squared == std::numeric_limits<float>::max() || vertex >= simulated.after.size()) {
      continue;
    }
    const float weight = 1.0f / (squared + kSame);
    for (std::size_t axis = 0; axis < 3; ++axis) {
      move[axis] += (simulated.after[vertex][axis] - simulated.before[vertex][axis]) * weight;
    }
    whole += weight;
  }
  // The weights of vertices far off may all be flushed to zero: the mesh then does not move here.
  if (!(whole > 0.0f) || !std::isfinite(whole)) {
    return {};
  }
  for (float& axis : move) {
    axis /= whole;
  }
  return move;
}

// The retarget places the scabbard with the sword from his rest pose. Treat its joints as hers
// even when this skin adds them, so neither the belt nor the cloth moves their binds. Fit just
// the other influences of a strap and blend once at the end. The file keeps its original weights.
std::vector<float> set_aside_scabbard(SkinFile& skin, Carried& carried) {
  std::vector<bool> scabbard(skin.joints.size());
  for (std::size_t index = 0; index < skin.joints.size(); ++index) {
    if (animation::female_retarget::is_skinned_slot(skin.joints[index].name)) {
      scabbard[index] = true;
      carried.hers[index] = true;
    }
  }
  if (std::find(scabbard.begin(), scabbard.end(), true) == scabbard.end()) {
    return {};
  }
  std::vector<float> shares;
  shares.reserve(skin.influences.size());
  for (Influence& influence : skin.influences) {
    float held = 0.0f;
    float total = 0.0f;
    for (std::size_t k = 0; k < influence.joints.size(); ++k) {
      float& weight = influence.weights[k];
      total += weight;
      if (weight > 0.0f && scabbard[influence.joints[k]]) {
        held += weight;
        weight = 0.0f;
      }
    }
    shares.push_back(total > 0.0f ? held / total : 0.0f);
  }
  return shares;
}

// How much of each vertex hangs on joints she lacks, 0 to 1: those of the cloth and of what lies on
// it, such as a scarf, but not of what hangs from the belt (hanging.hpp).
std::vector<float> loose_shares(const SkinFile& piece, const Carried& carried) {
  const std::vector<bool> on_belt = joints_of_belt(piece.joints, carried);
  std::vector<float> shares;
  for (const Influence& influence : piece.influences) {
    float loose = 0.0f;
    float whole = 0.0f;
    for (std::size_t k = 0; k < influence.joints.size(); ++k) {
      const std::size_t joint = influence.joints[k];
      if (joint < piece.joints.size()) {
        whole += influence.weights[k];
        loose += !carried.hers[joint] && !on_belt[joint] ? influence.weights[k] : 0.0f;
      }
    }
    shares.push_back(whole > 0.0f ? loose / whole : 0.0f);
  }
  return shares;
}

// What hangs on the joints of the cloth lies to the simulated mesh as it did on him. Only that mesh
// is kept off the legs, so cloth that came to lie inside it would let them through.
void keep_over_simulated(const SkinFile& piece, const std::vector<float>& shares,
                         const SimulatedMesh& simulated, std::vector<float>& places) {
  for (std::size_t vertex = 0; vertex < shares.size(); ++vertex) {
    if (shares[vertex] <= 0.0f) {
      continue;
    }
    const float* before = &piece.positions[vertex * 3];
    const Vec3 move = simulated_move_at(before, simulated);
    for (std::size_t axis = 0; axis < 3; ++axis) {
      float& place = places[vertex * 3 + axis];
      place += (before[axis] + move[axis] - place) * shares[vertex];
    }
  }
}

// Widens a skirt evenly by `room` metres away from its upright middle line, from nothing at its top
// on.
void widen(const std::vector<float>& shares, float room, bool under_armour,
           std::vector<float>& places) {
  const float from = under_armour ? kArmourEnds : 0.0f;
  Vec3 middle{};
  float whole = 0.0f;
  float top = std::numeric_limits<float>::lowest();
  for (std::size_t vertex = 0; vertex < shares.size(); ++vertex) {
    if (shares[vertex] > 0.0f) {
      middle[0] += places[vertex * 3];
      middle[1] += places[vertex * 3 + 1];
      whole += 1.0f;
      top = std::max(top, places[vertex * 3 + 2]);
    }
  }
  for (std::size_t vertex = 0; vertex < shares.size(); ++vertex) {
    if (shares[vertex] <= 0.0f) {
      continue;
    }
    float* place = &places[vertex * 3];
    const float x = place[0] - middle[0] / whole;
    const float y = place[1] - middle[1] / whole;
    const float down = top - place[2];
    const float below = std::clamp((down - from) / (kWidensOver - from), 0.0f, 1.0f);
    float out = room * below * below * (3.0f - 2.0f * below);
    if (under_armour) {
      out -= kUnderArmour * (1.0f - std::clamp((down - kDrawnIn) / kDrawnInLess, 0.0f, 1.0f));
    }
    const float by = out * shares[vertex] / std::max(std::hypot(x, y), kMiddle);
    place[0] += x * by;
    place[1] += y * by;
  }
}

}  // namespace

std::vector<std::uint8_t> fit_piece(const std::vector<std::uint8_t>& bytes,
                                    const std::vector<Joint>& her_joints, const BodyField& field,
                                    const FitOptions& options, SimulatedMesh& simulated) {
  SkinFile skin;
  if (!read_skin(bytes, skin)) {
    return {};
  }
  Carried carried = carry(skin.joints, her_joints);
  std::vector<float> scabbard;
  if (options.for_woman) {
    scabbard = set_aside_scabbard(skin, carried);
  }
  std::vector<float> moved = fit(skin, carried, field, options.worn, scabbard);
  if (!options.is_simulated && !simulated.before.empty() && !moved.empty()) {
    const std::vector<float> shares = loose_shares(skin, carried);
    keep_over_simulated(skin, shares, simulated, moved);
    if (options.skirt_room > 0.0f) {
      widen(shares, options.skirt_room, options.under_armour, moved);
    }
    if (options.worn != Worn::Hood) {
      keep_off_skin(skin, shares, field, moved);
    }
  }
  std::vector<std::optional<JointMove>> hung(skin.joints.size());
  const bool can_hang = options.worn == Worn::Clothes || options.worn == Worn::Hose;
  if (!options.is_simulated && can_hang && !moved.empty()) {
    hung = hang(skin, carried, field, options.hanging_room, options.swings, moved);
  }
  for (std::size_t vertex = 0; vertex < scabbard.size(); ++vertex) {
    if (scabbard[vertex] <= 0.0f) {
      continue;
    }
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const std::size_t at = vertex * 3 + axis;
      moved[at] = std::lerp(moved[at], skin.positions[at], scabbard[vertex]);
    }
  }
  // What is drawn is lit by its new shape: the folds of his waist would stay as dark patches on
  // hers.
  const std::vector<std::uint8_t> turned =
      options.is_simulated ? std::vector<std::uint8_t>() : cut::placed_skin(bytes, moved);
  std::vector<std::uint8_t> fitted = with_positions(turned.empty() ? bytes : turned, skin, moved);
  if (fitted.empty()) {
    return {};
  }
  if (options.is_simulated) {
    simulated.before = points_of(skin.positions);
    simulated.after = points_of(moved);
  }
  std::vector<JointMove> moves(skin.joints.size());
  const std::vector<bool> on_head = joints_of_head(skin.joints);
  for (std::size_t index = 0; index < skin.joints.size(); ++index) {
    if (hung[index]) {
      moves[index] = *hung[index];
    } else if (!carried.hers[index]) {
      const Matrix34& bind = skin.joints[index].bind;
      const Vec3 place = {bind[3], bind[7], bind[11]};
      Vec3 at_her_head;
      if (const auto driven = driven_shift(place, simulated)) {
        moves[index].shift = *driven;
      } else if (options.worn == Worn::Hood && on_head[index] &&
                 field.on_her_head(place, at_her_head)) {
        // A visor turns about its joint, which goes with the helmet.
        for (std::size_t axis = 0; axis < 3; ++axis) {
          moves[index].shift[axis] = at_her_head[axis] - place[axis];
        }
      } else {
        moves[index].shift = shift_beside(place, field);
      }
    }
  }
  move_joints(fitted, moves);
  return fitted;
}

}  // namespace kcds::runtime::appearance::refit
