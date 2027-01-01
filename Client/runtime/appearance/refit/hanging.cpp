#include "hanging.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <string>

namespace kcds::runtime::appearance::refit {
namespace {

using Vec3 = std::array<float, 3>;

// The joints a belt is held by.
constexpr const char* kHolders[] = {"Hips", "Spine", "Spine1", "Spine2"};
// The joints of simulated cloth, its root too: the simulation moves them (piece_fit.hpp).
constexpr const char* kClothJoint = "vcloth_";
// A vertex is of the thing itself, not of a loop that joins it to the belt, from this share on.
constexpr float kItself = 0.9f;
// The skirt's room is there whole from this far below the joint on (metres).
constexpr float kRoomOver = 0.15f;
// The side that lies against the body tells how far off the thing is to be (metres).
constexpr float kAgainst = 0.02f;
// It never leans out more than this for each metre down: a few vertices at much the same height
// would tell a lean without meaning.
constexpr float kMostLean = 0.5f;
// An axis that points down less than this is not the one the thing hangs along.
constexpr float kFarthest = 0.5f;
constexpr int kRounds = 3;
// Then the whole thing goes out until none of it lies nearer to her skin than this, or than it lay
// to his, but no farther than `kMostOut` (metres). Only skin that faces the way out counts.
constexpr float kOffSkin = 0.008f;
constexpr float kMostOut = 0.03f;
constexpr float kFaces = 0.5f;
constexpr std::size_t kFewest = 3;

// How far a thing goes out: `off` at its joint and `lean` more for each metre below it.
struct Way {
  Vec3 shift{};
  Vec3 out{};
  float joint = 0.0f;
  float off = 0.0f;
  float lean = 0.0f;

  float below(const Vec3& point) const {
    return std::max(joint - point[2], 0.0f);
  }

  Vec3 of(const Vec3& point) const {
    const float by = off + lean * below(point);
    return {shift[0] + out[0] * by, shift[1] + out[1] * by, shift[2] + out[2] * by};
  }
};

Vec3 moved(const Vec3& point, const Vec3& by) {
  return {point[0] + by[0], point[1] + by[1], point[2] + by[2]};
}

Vec3 point_of(const std::vector<float>& positions, std::size_t vertex) {
  return {positions[vertex * 3], positions[vertex * 3 + 1], positions[vertex * 3 + 2]};
}

// The first joint of the thing each joint is of, itself or one above it; none for the others.
std::vector<std::optional<std::size_t>> things_of(const std::vector<Joint>& joints,
                                                  const Carried& carried) {
  std::vector<std::optional<std::size_t>> things(joints.size());
  // Parents come before their children in the file.
  for (std::size_t index = 0; index < joints.size(); ++index) {
    const int parent = joints[index].parent;
    if (carried.hers[index] || parent < 0 || std::size_t(parent) >= index ||
        joints[index].name.starts_with(kClothJoint)) {
      continue;
    }
    const std::string& holder = joints[std::size_t(parent)].name;
    if (std::find(std::begin(kHolders), std::end(kHolders), holder) != std::end(kHolders)) {
      things[index] = index;
    } else {
      things[index] = things[std::size_t(parent)];
    }
  }
  return things;
}

// The game looks joints up without regard to the case of their names.
bool same_name(const std::string& one, const std::string& other) {
  return std::equal(
      one.begin(), one.end(), other.begin(), other.end(),
      [](unsigned char a, unsigned char b) { return std::tolower(a) == std::tolower(b); });
}

// The least turn that brings the axis a joint swings by to the vertical.
std::array<float, 9> upright(const Joint& joint, const std::vector<Swing>& swings) {
  const auto swing = std::find_if(swings.begin(), swings.end(), [&](const Swing& one) {
    return same_name(one.joint, joint.name);
  });
  if (swing == swings.end()) {
    return JointMove{}.turn;
  }
  Vec3 axis{};
  for (std::size_t k = 0; k < 9; ++k) {
    axis[k / 3] += joint.bind[k / 3 * 4 + k % 3] * swing->axis[k % 3];
  }
  // The turn is made of the axis's direction alone: one of another length, or none, would give
  // something that is no turn.
  const float size = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  if (!(size > 1e-6f) || !std::isfinite(size)) {
    return JointMove{}.turn;
  }
  for (float& part : axis) {
    part /= size;
  }
  const float cosine = std::clamp(-axis[2], -1.0f, 1.0f);
  if (cosine <= kFarthest) {
    return JointMove{}.turn;
  }
  // About the horizontal line across the axis (Rodrigues).
  const float x = -axis[1];
  const float y = axis[0];
  const float k = 1.0f / (1.0f + cosine);
  return {cosine + x * x * k, x * y * k, y, x * y * k, cosine + y * y * k, -x, -y, x, cosine};
}

// How much of a vertex hangs on the thing, 0 to 1.
float share_of(const Influence& influence, const std::vector<std::optional<std::size_t>>& things,
               std::size_t thing) {
  float share = 0.0f;
  float whole = 0.0f;
  for (std::size_t k = 0; k < influence.joints.size(); ++k) {
    const std::size_t joint = influence.joints[k];
    if (joint < things.size()) {
      whole += influence.weights[k];
      share += things[joint] == thing ? influence.weights[k] : 0.0f;
    }
  }
  return whole > 0.0f ? share / whole : 0.0f;
}

// Sums for the line that goes best through how far out the vertices are to be.
struct Line {
  float weight = 0.0f;
  float below = 0.0f;
  float out = 0.0f;
  float below_below = 0.0f;
  float below_out = 0.0f;

  void add(float at, float wanted, float by) {
    weight += by;
    below += by * at;
    out += by * wanted;
    below_below += by * at * at;
    below_out += by * at * wanted;
  }

  // Never towards her, neither at the joint nor below it.
  void solve(Way& way) const {
    const float spread = weight * below_below - below * below;
    way.lean = spread > 1e-9f ? (weight * below_out - below * out) / spread : 0.0f;
    way.lean = std::min(way.lean, kMostLean);
    way.off = (out - way.lean * below) / weight;
    if (way.lean < 0.0f) {
      way.lean = 0.0f;
      way.off = std::max(out / weight, 0.0f);
    } else if (way.off < 0.0f) {
      way.off = 0.0f;
      way.lean = below_below > 0.0f ? std::clamp(below_out / below_below, 0.0f, kMostLean) : 0.0f;
    }
  }
};

// Leans the thing out until it lies off her as the skirt under it does, and the room of the skirt.
void lean_out(const std::vector<Vec3>& points, const BodyField& field, float room, Way& way) {
  for (int round = 0; round < kRounds; ++round) {
    Line line;
    Vec3 out{};
    std::size_t near = 0;
    for (const Vec3& point : points) {
      float off_him = 0.0f;
      float off_her = 0.0f;
      Vec3 normal{};
      if (!field.off_him(point, kNoFinger, off_him, normal) ||
          !field.off_her(moved(point, way.of(point)), kNoFinger, off_her, normal)) {
        continue;
      }
      const float below = way.below(point);
      const float part = std::min(below / kRoomOver, 1.0f);
      const float wanted =
          field.skirt_off(point, off_him) + room * part * part * (3.0f - 2.0f * part);
      const float by = std::exp(-std::max(off_him, 0.0f) / kAgainst);
      line.add(below, way.off + way.lean * below + wanted - off_her, by);
      out[0] += normal[0] * by;
      out[1] += normal[1] * by;
      ++near;
    }
    const float size = std::hypot(out[0], out[1]);
    if (near < kFewest || size <= 0.0f) {
      return;
    }
    if (round == 0) {
      way.out = {out[0] / size, out[1] / size, 0.0f};
    }
    line.solve(way);
  }
}

// Brings a thing that came to lie in her skin out of it, whole.
void keep_out(const std::vector<Vec3>& points, const BodyField& field, Way& way) {
  float most = 0.0f;
  for (const Vec3& point : points) {
    float off_him = 0.0f;
    float off_her = 0.0f;
    Vec3 normal{};
    const float wanted =
        field.off_him(point, kNoFinger, off_him, normal) ? std::min(off_him, kOffSkin) : kOffSkin;
    if (!field.off_her(moved(point, way.of(point)), kNoFinger, off_her, normal)) {
      continue;
    }
    const float faces = normal[0] * way.out[0] + normal[1] * way.out[1];
    if (faces > kFaces) {
      most = std::max(most, (wanted - off_her) / faces);
    }
  }
  way.off += std::min(most, kMostOut);
}

}  // namespace

std::vector<bool> joints_of_belt(const std::vector<Joint>& joints, const Carried& carried) {
  std::vector<bool> all;
  for (const std::optional<std::size_t>& thing : things_of(joints, carried)) {
    all.push_back(thing.has_value());
  }
  return all;
}

std::optional<Vec3> turned_axis(const Vec3& axis, const std::array<float, 4>& rotation) {
  const auto cross = [](const Vec3& a, const Vec3& b) {
    return Vec3{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
  };
  const Vec3 about = {rotation[0], rotation[1], rotation[2]};
  const Vec3 once = cross(about, axis);
  const Vec3 twice = cross(about, once);
  Vec3 turned{};
  for (std::size_t k = 0; k < 3; ++k) {
    turned[k] = axis[k] + 2.0f * (rotation[3] * once[k] + twice[k]);
  }
  const float size = std::hypot(turned[0], turned[1], turned[2]);
  if (!std::isfinite(size) || size < 1e-4f) {
    return std::nullopt;
  }
  return Vec3{turned[0] / size, turned[1] / size, turned[2] / size};
}

std::vector<std::optional<JointMove>> hang(const SkinFile& piece, const Carried& carried,
                                           const BodyField& field, float room,
                                           const std::vector<Swing>& swings,
                                           std::vector<float>& places) {
  std::vector<std::optional<JointMove>> moves(piece.joints.size());
  const std::vector<std::optional<std::size_t>> things = things_of(piece.joints, carried);
  const std::size_t count = places.size() / 3;
  // A vertex two things share goes with each of them by its share.
  const std::vector<float> fitted = places;
  for (std::size_t thing = 0; thing < things.size(); ++thing) {
    if (things[thing] != thing) {
      continue;
    }
    std::vector<float> shares(count);
    std::vector<Vec3> points;
    Way way;
    for (std::size_t vertex = 0; vertex < count; ++vertex) {
      shares[vertex] = share_of(piece.influences[vertex], things, thing);
      if (shares[vertex] >= kItself) {
        const Vec3 point = point_of(piece.positions, vertex);
        points.push_back(point);
        for (std::size_t axis = 0; axis < 3; ++axis) {
          way.shift[axis] += fitted[vertex * 3 + axis] - point[axis];
        }
      }
    }
    if (points.empty()) {
      continue;
    }
    for (float& axis : way.shift) {
      axis /= float(points.size());
    }
    way.joint = piece.joints[thing].bind[11];
    lean_out(points, field, room, way);
    keep_out(points, field, way);
    for (std::size_t vertex = 0; vertex < count; ++vertex) {
      if (shares[vertex] <= 0.0f) {
        continue;
      }
      const Vec3 point = point_of(piece.positions, vertex);
      const Vec3 place = moved(point, way.of(point));
      for (std::size_t axis = 0; axis < 3; ++axis) {
        const std::size_t at = vertex * 3 + axis;
        places[at] += (place[axis] - fitted[at]) * shares[vertex];
      }
    }
    for (std::size_t joint = 0; joint < things.size(); ++joint) {
      if (things[joint] == thing) {
        const Matrix34& bind = piece.joints[joint].bind;
        moves[joint] = {way.of({bind[3], bind[7], bind[11]}), upright(piece.joints[joint], swings)};
      }
    }
  }
  return moves;
}

}  // namespace kcds::runtime::appearance::refit
