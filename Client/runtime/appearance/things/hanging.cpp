#include "hanging.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

#include "../../props/pose_math.hpp"

namespace kcds::runtime::appearance::things {
namespace {

constexpr float kRadians = 3.14159265f / 180.0f;
constexpr float kGravity = 9.81f;
constexpr Vector3 kDown{0.0f, 0.0f, -1.0f};
// So much of a thing below its hinge bends before the rest goes as one piece, metres.
constexpr float kStrap = 0.02f;
// Shorter moves are not seen, metres.
constexpr float kSmallest = 0.0002f;
// Where the cloth under it is looked at, in lengths below the hinge, and how far below that has to
// be, metres.
constexpr std::array<float, 3> kUnder{0.5f, 1.0f, 1.6f};
constexpr float kShallowest = 0.05f;
constexpr double kStep = 1.0 / 120.0;
// After a longer pause, or a longer way in one frame, it is at rest.
constexpr double kPause = 0.25;
constexpr float kJump = 1.0f;

bool is_finite_vec(const Vector3& value) {
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

bool is_finite_quat(const std::array<float, 4>& value) {
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]) &&
         std::isfinite(value[3]);
}

bool is_finite_matrix(const refit::Matrix34& matrix) {
  return std::all_of(matrix.begin(), matrix.end(),
                     [](float value) { return std::isfinite(value); });
}

bool valid_swings(const Swings& swings) {
  return is_finite_vec(swings.from) && std::isfinite(swings.length) && swings.length > 1e-4f &&
         std::isfinite(swings.angle) && swings.angle > 0.0f && std::isfinite(swings.stiffness) &&
         swings.stiffness >= 0.0f && std::isfinite(swings.damping) && swings.damping >= 0.0f;
}

float clamp01(float value) {
  return std::isfinite(value) ? std::clamp(value, 0.0f, 1.0f) : 0.0f;
}

Vector3 scaled(const Vector3& way, float by) {
  return {way[0] * by, way[1] * by, way[2] * by};
}

Vector3 unit(const Vector3& way, const Vector3& otherwise) {
  if (!is_finite_vec(way)) {
    return otherwise;
  }
  const float length = length_of(way);
  return std::isfinite(length) && length > 1e-5f ? scaled(way, 1.0f / length) : otherwise;
}

std::size_t nearest_to(const Vector3& place, const std::vector<float>& positions) {
  std::size_t nearest = 0;
  float least = INFINITY;
  for (std::size_t vertex = 0; vertex < positions.size() / 3; ++vertex) {
    const Vector3 candidate = place_at(positions, vertex);
    if (!is_finite_vec(candidate)) {
      continue;
    }
    const Vector3 way = minus(candidate, place);
    const float distance = dot(way, way);
    if (std::isfinite(distance) && distance < least) {
      least = distance;
      nearest = vertex;
    }
  }
  return nearest;
}

// Level, away from the body: as the cloth there faces, or a lining the other way.
Vector3 outward(const refit::SkinFile& cloth, std::size_t vertex) {
  const Vector3 place = place_at(cloth.positions, vertex);
  const Vector3 from_middle = unit({place[0], place[1], 0.0f}, {0.0f, 1.0f, 0.0f});
  if (cloth.normals.size() != cloth.positions.size()) {
    return from_middle;
  }
  const Vector3 faces = place_at(cloth.normals, vertex);
  const Vector3 way = unit({faces[0], faces[1], 0.0f}, from_middle);
  return dot(way, from_middle) < 0.0f ? scaled(way, -1.0f) : way;
}

// A way in the space of a joint: the columns of its bind pose are its own axes.
Vector3 along_joint(const refit::Matrix34& bind, const Vector3& way) {
  Vector3 in;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    in[axis] = way[0] * bind[axis] + way[1] * bind[4 + axis] + way[2] * bind[8 + axis];
  }
  return in;
}

Vector3 in_joint(const refit::Matrix34& bind, const Vector3& place) {
  return along_joint(bind, minus(place, {bind[3], bind[7], bind[11]}));
}

Vector3 turned(const std::array<float, 4>& turn, const Vector3& way) {
  Vector3 out;
  pose_math::rotate(turn.data(), way.data(), out.data());
  return out;
}

// How far it hangs away from the body, radians.
float angle_of(const Vector3& way, const Vector3& out, const Vector3& down) {
  return std::atan2(dot(way, out), dot(way, down));
}

// The hinge in the world.
struct Hung {
  Vector3 from;
  Vector3 out;
  Vector3 side;
  Vector3 down;
};

// The way it hangs, no nearer to the body than `least` and no further than it goes, and what shows
// of it.
Vector3 kept(const Hung& hung, const Vector3& way, float least, float most, SwingWeights& weights) {
  if (!(most > 0.0f) || !std::isfinite(most) || !std::isfinite(least) || !is_finite_vec(way) ||
      !is_finite_vec(hung.out) || !is_finite_vec(hung.side) || !is_finite_vec(hung.down)) {
    weights = {};
    return is_finite_vec(hung.down) ? hung.down : kDown;
  }
  const float down = dot(way, hung.down);
  const float out_raw = angle_of(way, hung.out, hung.down);
  const float side_raw = std::atan2(dot(way, hung.side), down);
  if (!std::isfinite(out_raw) || !std::isfinite(side_raw)) {
    weights = {};
    return hung.down;
  }
  const float out = std::clamp(out_raw, least, most);
  const float side = std::clamp(side_raw, -most, most);
  weights = {clamp01(out / most), clamp01(std::max(side, 0.0f) / most),
             clamp01(std::max(-side, 0.0f) / most)};
  const float tan_out = std::tan(out);
  const float tan_side = std::tan(side);
  if (!std::isfinite(tan_out) || !std::isfinite(tan_side)) {
    return hung.down;
  }
  return unit(moved(moved(hung.down, hung.out, tan_out), hung.side, tan_side), hung.down);
}

// How far the cloth under it, which a leg lifts, has come out since the body was at rest.
float pushed_out(const Hinge& hinge, const Hung& hung, const PoseOf& pose_of) {
  float most = 0.0f;
  for (const Hinge::Under& under : hinge.under) {
    if (!std::isfinite(under.at_rest)) {
      continue;
    }
    Vector3 way{};
    float weight = 0.0f;
    for (const Hinge::Held& held : under.held) {
      if (!is_finite_vec(held.place) || !std::isfinite(held.weight) || held.weight <= 0.0f) {
        continue;
      }
      if (const std::optional<JointPose> joint = pose_of(held.joint)) {
        if (!is_finite_vec(joint->place) || !is_finite_quat(joint->turn)) {
          continue;
        }
        const Vector3 there = moved(turned(joint->turn, held.place), joint->place, 1.0f);
        if (!is_finite_vec(there)) {
          continue;
        }
        // From the hinge: far out in the world small ways get lost in a sum of places.
        way = moved(way, minus(there, hung.from), held.weight);
        weight += held.weight;
      }
    }
    if (weight > 0.0f && is_finite_vec(way)) {
      const float angle = angle_of(way, hung.out, hung.down);
      if (std::isfinite(angle)) {
        most = std::max(most, angle - under.at_rest);
      }
    }
  }
  return most;
}

}  // namespace

const refit::SkinFile& as_made(const refit::SkinFile& cloth, const refit::SkinFile& made) {
  return made.positions.size() >= 3 && made.positions.size() == cloth.positions.size() ? made
                                                                                       : cloth;
}

Hinge hinge_on(const Swings& swings, const Vector3& held, const refit::SkinFile& cloth,
               const refit::SkinFile& made) {
  if (cloth.positions.size() < 3 || cloth.influences.empty() ||
      cloth.influences.size() * 3 != cloth.positions.size() || !is_finite_vec(swings.from) ||
      !is_finite_vec(held) || !std::isfinite(swings.length) || swings.length <= 1e-4f) {
    return {};
  }
  const std::vector<float>& places = as_made(cloth, made).positions;
  if (places.size() < 3) {
    return {};
  }
  const std::size_t holder = nearest_to(held, places);
  const refit::Influence& influence = cloth.influences[holder];
  const auto heaviest = std::max_element(influence.weights.begin(), influence.weights.end());
  const std::size_t joint = influence.joints[std::size_t(heaviest - influence.weights.begin())];
  if (joint >= cloth.joints.size()) {
    return {};
  }
  const refit::Matrix34& bind = cloth.joints[joint].bind;
  if (!is_finite_matrix(bind)) {
    return {};
  }
  const auto own = [&](const Vector3& way) { return along_joint(bind, way); };
  const Vector3 out = outward(cloth, nearest_to(swings.from, places));
  const Vector3 cloth_holder = place_at(cloth.positions, holder);
  const Vector3 made_holder = place_at(places, holder);
  if (!is_finite_vec(out) || !is_finite_vec(cloth_holder) || !is_finite_vec(made_holder)) {
    return {};
  }
  const Vector3 shift = minus(cloth_holder, made_holder);
  const Vector3 from = moved(swings.from, shift, 1.0f);
  Hinge hinge{cloth.joints[joint].name, in_joint(bind, from), own(out),
              own(cross(out, kDown)),   own(kDown),           {}};
  if (!is_finite_vec(hinge.place) || !is_finite_vec(hinge.out) || !is_finite_vec(hinge.side) ||
      !is_finite_vec(hinge.down)) {
    return {};
  }
  for (const float share : kUnder) {
    const std::size_t under = nearest_to(moved(swings.from, kDown, share * swings.length), places);
    const Vector3 place = place_at(cloth.positions, under);
    if (!is_finite_vec(place)) {
      continue;
    }
    const Vector3 way = minus(place, from);
    const float at_rest = angle_of(way, out, kDown);
    if (-way[2] < kShallowest || !std::isfinite(at_rest)) {
      continue;
    }
    Hinge::Under cloth_there{{}, at_rest};
    for (std::size_t part = 0; part < 4; ++part) {
      const float weight = cloth.influences[under].weights[part];
      const std::size_t carrier = cloth.influences[under].joints[part];
      if (std::isfinite(weight) && weight > 0.0f && carrier < cloth.joints.size() &&
          is_finite_matrix(cloth.joints[carrier].bind)) {
        const Vector3 local = in_joint(cloth.joints[carrier].bind, place);
        if (is_finite_vec(local)) {
          cloth_there.held.push_back({cloth.joints[carrier].name, local, weight});
        }
      }
    }
    hinge.under.push_back(std::move(cloth_there));
  }
  return hinge;
}

std::vector<Vector3> cloth_under(const Swings& swings, const refit::SkinFile& cloth,
                                 const refit::SkinFile& made) {
  const std::vector<float>& places = as_made(cloth, made).positions;
  if (places.size() < 3 || cloth.positions.size() < 3 || !is_finite_vec(swings.from) ||
      !std::isfinite(swings.length) || swings.length <= 1e-4f) {
    return {};
  }
  std::vector<Vector3> under{place_at(cloth.positions, nearest_to(swings.from, places))};
  for (const float share : kUnder) {
    const Vector3 place = moved(swings.from, kDown, share * swings.length);
    under.push_back(place_at(cloth.positions, nearest_to(place, places)));
  }
  return under;
}

std::array<cut::Shape, kSwingShapes> swing_shapes(const Swings& swings,
                                                  const refit::SkinFile& cloth,
                                                  const std::vector<float>& positions) {
  std::array<cut::Shape, kSwingShapes> shapes;
  if (cloth.positions.size() < 3 || positions.size() < 3 || !valid_swings(swings)) {
    return shapes;
  }
  const Vector3 out = outward(cloth, nearest_to(swings.from, cloth.positions));
  const Vector3 side = cross(out, kDown);
  const std::array<Vector3, kSwingShapes> ways{out, side, scaled(side, -1.0f)};
  const float most = swings.angle * kRadians;
  for (std::size_t vertex = 0; vertex < positions.size() / 3; ++vertex) {
    const Vector3 pos = place_at(positions, vertex);
    if (!is_finite_vec(pos)) {
      continue;
    }
    const Vector3 place = minus(pos, swings.from);
    const float deep = -place[2];
    if (deep <= 0.0f) {
      continue;
    }
    const float share = std::min(deep / kStrap, 1.0f);
    for (std::size_t number = 0; number < kSwingShapes; ++number) {
      const float beside = dot(place, ways[number]);
      const float aside = share * (deep * std::sin(most) - beside * (1.0f - std::cos(most)));
      const float up = share * (deep * (1.0f - std::cos(most)) + beside * std::sin(most));
      const Vector3 move = moved(scaled(ways[number], aside), kDown, -up);
      if (is_finite_vec(move) && length_of(move) >= kSmallest) {
        shapes[number].vertices.push_back(std::uint32_t(vertex));
        shapes[number].moves.push_back(move);
      }
    }
  }
  return shapes;
}

void Pendulum::reset() {
  known_ = false;
  from_ = {};
  weight_ = {};
  speed_ = {};
}

SwingWeights Pendulum::step(const Swings& swings, const Hinge& hinge, const PoseOf& pose_of,
                            double seconds) {
  if (!valid_swings(swings) || !is_finite_vec(hinge.place) || !is_finite_vec(hinge.out) ||
      !is_finite_vec(hinge.side) || !is_finite_vec(hinge.down)) {
    reset();
    return {};
  }
  const std::optional<JointPose> held = pose_of(hinge.joint);
  if (!held || !is_finite_vec(held->place) || !is_finite_quat(held->turn)) {
    reset();
    return {};
  }
  const JointPose& joint = *held;
  const Hung hung{moved(turned(joint.turn, hinge.place), joint.place, 1.0f),
                  turned(joint.turn, hinge.out), turned(joint.turn, hinge.side),
                  turned(joint.turn, hinge.down)};
  if (!is_finite_vec(hung.from) || !is_finite_vec(hung.out) || !is_finite_vec(hung.side) ||
      !is_finite_vec(hung.down)) {
    reset();
    return {};
  }
  const float most = swings.angle * kRadians;
  const float least = std::min(pushed_out(hinge, hung, pose_of), most);
  SwingWeights weights{};
  const bool state_ok = is_finite_vec(from_) && is_finite_vec(weight_) && is_finite_vec(speed_);
  if (!known_ || !state_ok || !(seconds >= 0.0 && seconds <= kPause) ||
      !(length_of(minus(hung.from, from_)) <= kJump)) {
    known_ = true;
    from_ = hung.from;
    weight_ = moved(from_, kept(hung, kDown, least, most, weights), swings.length);
    speed_ = {};
    return weights;
  }
  const int steps = std::max(1, int(std::ceil(seconds / kStep)));
  const auto time = float(seconds / steps);
  const Vector3 way = scaled(minus(hung.from, from_), 1.0f / float(steps));
  for (int number = 0; number < steps; ++number) {
    from_ = moved(from_, way, 1.0f);
    if (time > 0.0f) {
      // Against the cloth and not the air: a steady walk does not hold it back.
      const Vector3 slip = minus(speed_, scaled(way, 1.0f / time));
      const Vector3 back = minus(moved(from_, hung.down, swings.length), moved(weight_, way, 1.0f));
      speed_ = moved(speed_, kDown, kGravity * time);
      speed_ = moved(speed_, back, swings.stiffness * time);
      speed_ = moved(speed_, slip, -std::min(swings.damping * time, 1.0f));
    }
    const Vector3 before = weight_;
    const Vector3 free = moved(weight_, speed_, time);
    weight_ = moved(from_, kept(hung, unit(minus(free, from_), hung.down), least, most, weights),
                    swings.length);
    if (time > 0.0f) {
      speed_ = scaled(minus(weight_, before), 1.0f / time);
    }
  }
  if (!is_finite_vec(from_) || !is_finite_vec(weight_) || !is_finite_vec(speed_)) {
    reset();
    return {};
  }
  for (float& weight : weights) {
    weight = clamp01(weight);
  }
  return weights;
}

}  // namespace kcds::runtime::appearance::things
