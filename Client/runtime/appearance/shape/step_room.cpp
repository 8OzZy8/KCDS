#include "step_room.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>

namespace kcds::runtime::appearance::shape {
namespace {

// How far a step lifts the thigh inside the skirt, metres. What is farther down counts less and
// less, up to kStepEnds.
constexpr float kLifted = 0.12f;
// The most a place moves farther out, for each metre it lies below the hips.
constexpr float kWidens = 0.5f;

// A vertex below the hips and how much of it the simulation moves.
struct Hanging {
  std::size_t vertex;
  Vector3 place;
  float share;
};

std::optional<Vector3> hips_of(const refit::SkinFile& skirt) {
  for (const refit::Joint& joint : skirt.joints) {
    if (joint.name == "Hips") {
      return Vector3{joint.bind[3], joint.bind[7], joint.bind[11]};
    }
  }
  return std::nullopt;
}

// From the lowest up.
std::vector<Hanging> hanging_below(const refit::SkinFile& skirt, float height) {
  std::vector<bool> simulated;
  for (const refit::Joint& joint : skirt.joints) {
    simulated.push_back(joint.name.rfind(kClothJoint, 0) == 0);
  }
  std::vector<Hanging> hanging;
  for (std::size_t vertex = 0; vertex < skirt.influences.size(); ++vertex) {
    const refit::Influence& influence = skirt.influences[vertex];
    float all = 0.0f;
    float moved_by_cloth = 0.0f;
    for (std::size_t k = 0; k < influence.joints.size(); ++k) {
      all += influence.weights[k];
      if (influence.joints[k] < simulated.size() && simulated[influence.joints[k]]) {
        moved_by_cloth += influence.weights[k];
      }
    }
    const Vector3 place = place_at(skirt.positions, vertex);
    if (moved_by_cloth > 0.0f && std::isfinite(place[0]) && std::isfinite(place[1]) &&
        std::isfinite(place[2]) && place[2] < height) {
      hanging.push_back({vertex, place, moved_by_cloth / all});
    }
  }
  std::sort(hanging.begin(), hanging.end(), [](const Hanging& a, const Hanging& b) {
    if (a.place[2] != b.place[2]) {
      return a.place[2] < b.place[2];
    }
    if (a.place[0] != b.place[0]) {
      return a.place[0] < b.place[0];
    }
    if (a.place[1] != b.place[1]) {
      return a.place[1] < b.place[1];
    }
    return a.vertex < b.vertex;
  });
  return hanging;
}

// How far out of the body's middle line the move goes, 0 for one inwards.
float outwards(const Vector3& move, const Vector3& place, const Vector3& hips) {
  const Vector3 out{place[0] - hips[0], place[1] - hips[1], 0.0f};
  return dot(move, out) > 0.0f ? length_of(move) : 0.0f;
}

}  // namespace

float counts_in_step(float distance) {
  return std::clamp((kStepEnds - distance) / (kStepEnds - kLifted), 0.0f, 1.0f);
}

float further_for_step(float own, float below, float below_hips) {
  if (!std::isfinite(own) || !std::isfinite(below) || !std::isfinite(below_hips) || own <= 0.0f) {
    return 0.0f;
  }
  return std::clamp(kWidens * below_hips, 0.0f, std::max(below - own, 0.0f));
}

void make_room_for_steps(const refit::SkinFile& skirt, std::vector<PartMoves>& parts) {
  const std::optional<Vector3> hips = hips_of(skirt);
  const std::size_t vertices = skirt.positions.size() / 3;
  if (!hips || parts.empty() || vertices == 0 || skirt.influences.size() != vertices) {
    return;
  }
  const std::vector<Hanging> hanging = hanging_below(skirt, (*hips)[2]);
  // How far out each part moves the vertices, and the cloth a step farther down.
  std::vector<std::vector<float>> own(parts.size());
  for (std::size_t part = 0; part < parts.size(); ++part) {
    if (parts[part].moves.size() != vertices) {
      continue;
    }
    own[part].reserve(hanging.size());
    for (const Hanging& one : hanging) {
      own[part].push_back(outwards(parts[part].moves[one.vertex], one.place, *hips));
    }
  }
  std::vector<std::vector<float>> below = own;
  std::size_t lowest = 0;
  for (std::size_t index = 0; index < hanging.size(); ++index) {
    const Vector3& place = hanging[index].place;
    while (place[2] - hanging[lowest].place[2] > kStepEnds) {
      ++lowest;
    }
    // Include equal-height vertices symmetrically so the result does not depend on vertex order.
    for (std::size_t other = lowest; other < hanging.size() && hanging[other].place[2] <= place[2];
         ++other) {
      if (other == index) {
        continue;
      }
      const Vector3 way = minus(hanging[other].place, place);
      const float squared = dot(way, way);
      if (squared >= kStepEnds * kStepEnds) {
        continue;
      }
      const float counts = counts_in_step(std::sqrt(squared));
      for (std::size_t part = 0; part < parts.size(); ++part) {
        if (own[part].empty()) {
          continue;
        }
        below[part][index] = std::max(below[part][index], own[part][other] * counts);
      }
    }
  }
  for (std::size_t part = 0; part < parts.size(); ++part) {
    if (own[part].empty()) {
      continue;
    }
    for (std::size_t index = 0; index < hanging.size(); ++index) {
      const Hanging& one = hanging[index];
      const float now = own[part][index];
      if (now <= 0.0f) {
        continue;
      }
      const float further =
          one.share * further_for_step(now, below[part][index], (*hips)[2] - one.place[2]);
      Vector3& move = parts[part].moves[one.vertex];
      move = moved(move, move, further / now);
    }
  }
}

}  // namespace kcds::runtime::appearance::shape
