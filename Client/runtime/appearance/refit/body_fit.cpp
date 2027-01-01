#include "body_fit.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace kcds::runtime::appearance::refit {
namespace {

using Vec3 = std::array<float, 3>;

constexpr Matrix34 kIdentity = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};

Matrix34 multiply(const Matrix34& a, const Matrix34& b) {
  Matrix34 out{};
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 4; ++column) {
      float value = 0.0f;
      for (int k = 0; k < 3; ++k) {
        value += a[row * 4 + k] * b[k * 4 + column];
      }
      if (column == 3) {
        value += a[row * 4 + 3];
      }
      out[row * 4 + column] = value;
    }
  }
  return out;
}

// The 3x3 part's inverse; false when it has none.
bool invert_linear(const Matrix34& m, std::array<float, 9>& out) {
  const float a = m[0], b = m[1], c = m[2];
  const float d = m[4], e = m[5], f = m[6];
  const float g = m[8], h = m[9], i = m[10];
  const float det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  if (std::fabs(det) < 1e-12f) {
    return false;
  }
  const float s = 1.0f / det;
  out = {(e * i - f * h) * s, (c * h - b * i) * s, (b * f - c * e) * s,
         (f * g - d * i) * s, (a * i - c * g) * s, (c * d - a * f) * s,
         (d * h - e * g) * s, (b * g - a * h) * s, (a * e - b * d) * s};
  return true;
}

Matrix34 inverse(const Matrix34& m) {
  std::array<float, 9> linear{};
  if (!invert_linear(m, linear)) {
    return kIdentity;
  }
  Matrix34 out{};
  for (int row = 0; row < 3; ++row) {
    for (int k = 0; k < 3; ++k) {
      out[row * 4 + k] = linear[row * 3 + k];
    }
    out[row * 4 + 3] =
        -(linear[row * 3] * m[3] + linear[row * 3 + 1] * m[7] + linear[row * 3 + 2] * m[11]);
  }
  return out;
}

Vec3 apply(const Matrix34& m, const float* p) {
  return {m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
          m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
          m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]};
}

Vec3 apply_linear(const Matrix34& m, const float* v) {
  return {m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[4] * v[0] + m[5] * v[1] + m[6] * v[2],
          m[8] * v[0] + m[9] * v[1] + m[10] * v[2]};
}

float dot(const Vec3& a, const Vec3& b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

float length(const Vec3& v) {
  return std::sqrt(dot(v, v));
}

Vec3 minus(const Vec3& a, const Vec3& b) {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

Vec3 plus(const Vec3& a, const Vec3& b, float share) {
  return {a[0] + b[0] * share, a[1] + b[1] * share, a[2] + b[2] * share};
}

// The cells a body's skin is looked up in, and so how far off it still is found (metres).
constexpr float kSkinCell = 0.08f;
// The cubes his body is thinned to for the way of its surface (metres).
constexpr float kCube = 0.02f;
// How far what her joints hold is felt in what hangs beside it.
constexpr float kJoinReach = 0.10f;
// The patch of skin a vertex's distance from it is measured to (metres).
constexpr float kSkinPatch = 0.006f;
// Bringing a vertex out of her skin: the most rounds and the most it moves.
constexpr int kOutRounds = 3;
constexpr float kMostOut = 0.05f;
// A foot is at least this large each way, or the body has none.
constexpr float kLeastFoot = 0.02f;
// The same for a head and each part of it.
constexpr float kLeastHead = 0.05f;
// The shares of a head's height up to which it is face and ears, and from which it is skull.
constexpr float kFaceEnds = 0.6f;
constexpr float kSkullBegins = 0.7f;
// From here on a piece goes with the skull alone.
constexpr float kAllSkull = 0.9f;
// Round a neck the skin is looked for in this many directions, up to so far off its middle and so
// far up and down (metres).
constexpr std::size_t kNeckSides = 12;
constexpr float kWidestNeck = 0.16f;
constexpr float kNeckSlice = 0.0075f;
constexpr float kNeckStep = 0.0025f;
// A neck is looked for over at most so many steps (a metre): a longer one is no neck.
constexpr int kMostNeckSteps = 400;
// Below the narrowest place of a neck: how far its size counts whole, from where on it does not
// count at all, and from where on a piece does not go with the neck any more (metres).
constexpr float kNeckWhole = 0.06f;
constexpr float kNeckEnds = 0.12f;
constexpr float kNeckLeft = 0.18f;
// The same to the sides, in radii of the neck.
constexpr float kRoundNeck = 1.4f;
constexpr float kOffNeck = 2.3f;
// Both for a hood: how far a lowered one stands off the neck, and it ends higher up.
constexpr float kRoundHood = 3.0f;
constexpr float kOffHood = 4.5f;
constexpr float kHoodWhole = 0.05f;
constexpr float kHoodLeft = 0.13f;
// The rings of an outline: how far apart, how far along the skin of one is looked for, and over how
// many rings on each side they are evened out. Cloth does not follow every hollow either.
constexpr float kOutlineStep = 0.01f;
constexpr float kOutlineSlice = 0.015f;
constexpr int kOutlineEven = 4;
// An outline has at most so many rings (four metres): a longer part is no part of a body.
constexpr std::size_t kMostRings = 400;
constexpr float kWholeTurn = 6.2831853f;
// Clothes go with the trunk whole up to this share of the way from the chest to the shoulders.
constexpr float kUnderArms = 0.4f;
// The waist lies this share of the way from the hips to the chest.
constexpr float kWaistUp = 0.5f;
// A skirt is as loose as it was from this share of the thigh down.
constexpr float kThighDown = 0.35f;
// How far from the shoulder a sleeve goes with the arm whole, and how far before the hand it stops
// to; and how far off the arm its skin lies at most (metres).
constexpr float kShoulderEnds = 0.06f;
constexpr float kWristBegins = 0.10f;
constexpr float kWidestArm = 0.10f;
// The same for a leg. At its top the skin is that of the trunk.
constexpr float kHipBegins = 0.08f;
constexpr float kHipEnds = 0.18f;
constexpr float kAnkleBegins = 0.05f;
constexpr float kWidestLeg = 0.16f;

// The place of a joint; false when there is none of that name.
bool place_of(const std::vector<Joint>& joints, const char* name, Vec3& place) {
  for (const Joint& joint : joints) {
    if (joint.name == name) {
      place = {joint.bind[3], joint.bind[7], joint.bind[11]};
      return true;
    }
  }
  return false;
}

template <class Cell>
Cell skin_cell(const Vec3& point) {
  return {int(std::floor(point[0] / kSkinCell)), int(std::floor(point[1] / kSkinCell)),
          int(std::floor(point[2] / kSkinCell))};
}

// The mean of `values` around a point: those at the points near the nearest one count most, over a
// patch 2 cm wide that widens with the distance. `distance`: to the nearest point.
Vec3 patch_mean(const std::vector<Vec3>& points, const std::vector<Vec3>& values, const Vec3& point,
                float& distance) {
  float nearest = std::numeric_limits<float>::max();
  for (const Vec3& other : points) {
    const Vec3 away = minus(other, point);
    nearest = std::min(nearest, dot(away, away));
  }
  distance = std::sqrt(nearest);
  const float width = 0.02f + 0.5f * distance;
  const float reach = distance + width * 5.0f;
  Vec3 sum{};
  float total = 0.0f;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const Vec3 away = minus(points[index], point);
    const float squared = dot(away, away);
    if (squared > reach * reach) {
      continue;
    }
    const float weight = std::exp((distance - std::sqrt(squared)) / width);
    sum = plus(sum, values[index], weight);
    total += weight;
  }
  if (total <= 0.0f) {
    return {};
  }
  return {sum[0] / total, sum[1] / total, sum[2] / total};
}

// A vertex's joints blended by its weights (the weights made to sum to 1); the identity for a
// vertex without weights.
Matrix34 blended(const Influence& influence, const std::vector<Matrix34>& carried) {
  Matrix34 out{};
  float total = 0.0f;
  for (std::size_t k = 0; k < 4; ++k) {
    const float weight = influence.weights[k];
    if (weight <= 0.0f || influence.joints[k] >= carried.size()) {
      continue;
    }
    const Matrix34& joint = carried[influence.joints[k]];
    for (std::size_t n = 0; n < 12; ++n) {
      out[n] += weight * joint[n];
    }
    total += weight;
  }
  if (total <= 0.0f) {
    return kIdentity;
  }
  for (float& value : out) {
    value /= total;
  }
  return out;
}

constexpr const char* kHands[] = {"LeftHand", "RightHand"};
constexpr const char* kShoulders[] = {"LeftArm", "RightArm"};
constexpr const char* kHips[] = {"LeftUpLeg", "RightUpLeg"};
constexpr const char* kKnee = "LeftLeg";
// Leave the scabbard out when taking in the waist of a piece.
constexpr const char* kSheath = "WeaponSheath";
constexpr const char* kFeet[] = {"LeftFoot", "RightFoot"};
constexpr const char* kToes[] = {"LeftToeBase", "RightToeBase"};
constexpr const char* kHead = "Head";
// The outlines of a body in their order: the trunk, two arms and two legs.
constexpr std::size_t kTrunk = 0;
constexpr std::size_t kFirstArm = 1;
constexpr std::size_t kFirstLeg = 3;
constexpr const char* kFingers[] = {"Thumb", "Index", "Middle", "Ring", "Pinky"};

// What a vertex held by this joint alone is held by.
Hold hold_of(const std::string& joint) {
  int number = kNoFinger;
  for (const std::string name : kHands) {
    for (const char* finger : kFingers) {
      ++number;
      if (joint.rfind(name + finger, 0) == 0) {
        return {number, 1.0f};
      }
    }
  }
  for (const int side : {0, 1}) {
    if (joint.rfind(kFeet[side], 0) == 0 || joint.rfind(kToes[side], 0) == 0) {
      return {kNoFinger, 0.0f, side, 1.0f};
    }
  }
  return {};
}

// Whether cloth on one finger may follow the skin of the other; the palm goes with all of them.
bool together(int one, int other) {
  return one == other || one == kNoFinger || other == kNoFinger;
}

}  // namespace

namespace {

// Whether each joint is the one named or hangs on it.
std::vector<bool> joints_on(const std::vector<Joint>& joints, const std::string& name) {
  std::vector<bool> all(joints.size(), false);
  // Parents come before their children in the file.
  for (std::size_t index = 0; index < joints.size(); ++index) {
    const int parent = joints[index].parent;
    all[index] = joints[index].name == name ||
                 (parent >= 0 && std::size_t(parent) < index && all[std::size_t(parent)]);
  }
  return all;
}

}  // namespace

float fading(float at, float none, float whole) {
  if (whole == none) {
    return at >= whole ? 1.0f : 0.0f;
  }
  const float part = std::clamp((at - none) / (whole - none), 0.0f, 1.0f);
  return part * part * (3.0f - 2.0f * part);
}

float size_share(float his_size, float her_size) {
  if (!(his_size > 0.0f)) {
    return 1.0f;
  }
  return std::min(her_size / his_size, 1.0f);
}

std::vector<bool> joints_of_head(const std::vector<Joint>& joints) {
  return joints_on(joints, kHead);
}

std::vector<Hold> holds_of(const SkinFile& skin) {
  std::vector<Hold> joints;
  for (const Joint& joint : skin.joints) {
    joints.push_back(hold_of(joint.name));
  }
  const std::vector<bool> on_head = joints_of_head(skin.joints);
  std::array<std::vector<bool>, 2> on_hand;
  std::array<std::vector<bool>, 2> on_arm;
  std::array<std::vector<bool>, 2> on_leg;
  for (const std::size_t side : {0, 1}) {
    on_hand[side] = joints_on(skin.joints, kHands[side]);
    on_arm[side] = joints_on(skin.joints, kShoulders[side]);
    on_leg[side] = joints_on(skin.joints, kHips[side]);
  }
  for (std::size_t index = 0; index < joints.size(); ++index) {
    joints[index].head = on_head[index] ? 1.0f : 0.0f;
    joints[index].hand = on_hand[0][index] || on_hand[1][index] ? 1.0f : 0.0f;
    for (const std::size_t side : {0, 1}) {
      joints[index].arm[side] = on_arm[side][index] ? 1.0f : 0.0f;
      joints[index].leg[side] = on_leg[side][index] ? 1.0f : 0.0f;
    }
    joints[index].sheath = skin.joints[index].name.find(kSheath) != std::string::npos ? 1.0f : 0.0f;
  }
  std::vector<Hold> holds(skin.positions.size() / 3);
  for (std::size_t vertex = 0; vertex < std::min(holds.size(), skin.influences.size()); ++vertex) {
    const Influence& influence = skin.influences[vertex];
    float heaviest = 0.0f;
    float heaviest_foot = 0.0f;
    float total = 0.0f;
    for (std::size_t k = 0; k < influence.joints.size(); ++k) {
      const float weight = influence.weights[k];
      if (weight <= 0.0f || influence.joints[k] >= joints.size()) {
        continue;
      }
      const Hold& joint = joints[influence.joints[k]];
      total += weight;
      holds[vertex].hand += weight * joint.hand;
      holds[vertex].foot += weight * joint.foot;
      holds[vertex].head += weight * joint.head;
      for (const std::size_t side : {0, 1}) {
        holds[vertex].arm[side] += weight * joint.arm[side];
        holds[vertex].leg[side] += weight * joint.leg[side];
      }
      holds[vertex].sheath += weight * joint.sheath;
      if (weight > heaviest) {
        heaviest = weight;
        holds[vertex].finger = joint.finger;
      }
      // The foot a vertex goes with is that of its heaviest foot joint: at the ankle the leg's
      // joints, which name no foot, may weigh more.
      if (joint.foot > 0.0f && weight > heaviest_foot) {
        heaviest_foot = weight;
        holds[vertex].side = joint.side;
      }
    }
    if (total > 0.0f) {
      holds[vertex].hand /= total;
      holds[vertex].foot /= total;
      holds[vertex].head /= total;
      for (const std::size_t side : {0, 1}) {
        holds[vertex].arm[side] /= total;
        holds[vertex].leg[side] /= total;
      }
      holds[vertex].sheath /= total;
    }
  }
  return holds;
}

Carried carry(const std::vector<Joint>& piece_joints, const std::vector<Joint>& her_joints) {
  std::unordered_map<std::string, const Joint*> hers;
  for (const Joint& joint : her_joints) {
    hers.emplace(joint.name, &joint);
  }
  Carried out;
  out.moves.assign(piece_joints.size(), kIdentity);
  out.hers.assign(piece_joints.size(), false);
  std::vector<bool> done(piece_joints.size(), false);
  // Parents come before their children in the file, so an ancestor is ready when a child asks.
  for (std::size_t index = 0; index < piece_joints.size(); ++index) {
    const Joint& joint = piece_joints[index];
    const auto found = hers.find(joint.name);
    if (found != hers.end()) {
      out.hers[index] = true;
      out.moves[index] = multiply(found->second->bind, inverse(joint.bind));
    } else if (joint.parent >= 0 && std::size_t(joint.parent) < index && done[joint.parent]) {
      out.moves[index] = out.moves[joint.parent];
    }
    done[index] = true;
  }
  return out;
}

std::size_t BodyField::CellHash::operator()(const Cell& cell) const {
  return std::size_t(cell.x) * 73856093u ^ std::size_t(cell.y) * 19349663u ^
         std::size_t(cell.z) * 83492791u;
}

BodyField::Cell BodyField::cell_of(const Vec3& point) const {
  return {int(std::floor(point[0] / cell_size_)), int(std::floor(point[1] / cell_size_)),
          int(std::floor(point[2] / cell_size_))};
}

bool BodyField::build(const SkinFile& male_body, const std::vector<Joint>& her_joints,
                      const SkinFile& her_body, const FieldSettings& settings) {
  settings_ = settings;
  points_.clear();
  moves_.clear();
  grid_.clear();
  const std::size_t count = male_body.positions.size() / 3;
  if (count == 0 || male_body.normals.size() != male_body.positions.size() ||
      male_body.influences.size() != count || her_body.positions.size() < 3) {
    return false;
  }
  const std::vector<Matrix34> carried = carry(male_body.joints, her_joints).moves;
  std::vector<Vec3> normals(count);
  points_.resize(count);
  carried_.resize(count);
  his_joints_ = male_body.joints;
  her_joints_ = her_joints;
  his_.take(male_body);
  hers_.take(her_body);
  for (const int side : {0, 1}) {
    his_feet_[std::size_t(side)] = foot_of(his_, male_body.joints, side);
    her_feet_[std::size_t(side)] = foot_of(hers_, her_joints, side);
  }
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    const Matrix34 joint = blended(male_body.influences[vertex], carried);
    points_[vertex] = apply(joint, &male_body.positions[vertex * 3]);
    carried_[vertex] = minus(points_[vertex], his_.points[vertex]);
    Vec3 normal = apply_linear(joint, &male_body.normals[vertex * 3]);
    const float size = length(normal);
    normals[vertex] = size > 0.0f ? Vec3{normal[0] / size, normal[1] / size, normal[2] / size}
                                  : Vec3{0.0f, 0.0f, 0.0f};
  }

  // For the way of the surface one point stands for the vertices in each small cube.
  std::unordered_map<Cell, std::pair<std::size_t, float>, CellHash> cubes;
  patch_points_.clear();
  patch_moves_.clear();
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    const Vec3& p = his_.points[vertex];
    const Cell cube{int(std::floor(p[0] / kCube)), int(std::floor(p[1] / kCube)),
                    int(std::floor(p[2] / kCube))};
    const auto [found, added] = cubes.try_emplace(cube, patch_points_.size(), 0.0f);
    if (added) {
      patch_points_.push_back(Vec3{});
      patch_moves_.push_back(Vec3{});
    }
    auto& [index, members] = found->second;
    members += 1.0f;
    patch_points_[index] =
        plus(patch_points_[index], minus(p, patch_points_[index]), 1.0f / members);
    patch_moves_[index] =
        plus(patch_moves_[index], minus(carried_[vertex], patch_moves_[index]), 1.0f / members);
  }

  // Her body in cells as wide as the tube.
  const float her_cell = settings.tube_radius;
  std::unordered_map<Cell, std::vector<std::size_t>, CellHash> her_grid;
  const std::vector<Vec3>& hers = hers_.points;
  auto her_cell_of = [her_cell](const Vec3& p) {
    return Cell{int(std::floor(p[0] / her_cell)), int(std::floor(p[1] / her_cell)),
                int(std::floor(p[2] / her_cell))};
  };
  for (std::size_t vertex = 0; vertex < hers.size(); ++vertex) {
    her_grid[her_cell_of(hers[vertex])].push_back(vertex);
  }

  // Each carried male vertex: the move along its normal onto her nearest surface in the tube.
  moves_.assign(count, Vec3{0.0f, 0.0f, 0.0f});
  std::vector<bool> found(count, false);
  const int steps = int(std::ceil(settings.reach / her_cell));
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    const Vec3& origin = points_[vertex];
    const Vec3& normal = normals[vertex];
    if (normal[0] == 0.0f && normal[1] == 0.0f && normal[2] == 0.0f) {
      continue;
    }
    float best_score = std::numeric_limits<float>::max();
    float best_along = 0.0f;
    std::vector<std::size_t> seen;
    for (int step = -steps; step <= steps; ++step) {
      const float t = float(step) * her_cell;
      const Vec3 at{origin[0] + normal[0] * t, origin[1] + normal[1] * t,
                    origin[2] + normal[2] * t};
      const Cell centre = her_cell_of(at);
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dz = -1; dz <= 1; ++dz) {
            const auto cell = her_grid.find({centre.x + dx, centre.y + dy, centre.z + dz});
            if (cell == her_grid.end()) {
              continue;
            }
            for (std::size_t her : cell->second) {
              if (!together(hers_.holds[her].finger, his_.holds[vertex].finger)) {
                continue;
              }
              const Vec3 offset = minus(hers[her], origin);
              const float along = dot(offset, normal);
              const Vec3 side{offset[0] - along * normal[0], offset[1] - along * normal[1],
                              offset[2] - along * normal[2]};
              const float aside = length(side);
              if (aside >= settings.tube_radius || std::fabs(along) >= settings.reach) {
                continue;
              }
              const float score = std::fabs(along) + aside;
              if (score < best_score) {
                best_score = score;
                best_along = along;
              }
            }
          }
        }
      }
    }
    if (best_score < std::numeric_limits<float>::max()) {
      moves_[vertex] = {normal[0] * best_along, normal[1] * best_along, normal[2] * best_along};
      found[vertex] = true;
    }
  }
  his_outlines_ = outlines_of(his_, his_joints_);
  her_outlines_ = outlines_of(hers_, her_joints_);
  reaches_ = {};
  const auto whole_of = [&](std::size_t part) {
    return kOutlineStep * float(his_outlines_[part].rings.size());
  };
  Vec3 hips;
  Vec3 chest;
  Vec3 knee;
  Vec3 ankle;
  if (place_of(his_joints_, "Hips", hips) && place_of(his_joints_, "Spine3", chest) &&
      place_of(his_joints_, kKnee, knee) && place_of(his_joints_, kFeet[0], ankle)) {
    const float under_arms = chest[2] - ankle[2];
    reaches_[kTrunk] = {(knee[2] - ankle[2]) / 2, (hips[2] + knee[2]) / 2 - ankle[2],
                        under_arms + (whole_of(kTrunk) - under_arms) * kUnderArms,
                        whole_of(kTrunk)};
    skirt_loose_ = std::lerp(hips[2], knee[2], kThighDown) - ankle[2];
    waist_ = std::lerp(hips[2], chest[2], kWaistUp) - ankle[2];
  }
  for (const std::size_t side : {0, 1}) {
    const float arm = whole_of(kFirstArm + side);
    const float leg = whole_of(kFirstLeg + side);
    reaches_[kFirstArm + side] = {0.0f, kShoulderEnds, arm - kWristBegins, arm};
    reaches_[kFirstLeg + side] = {kHipBegins, kHipEnds, leg - kAnkleBegins, leg};
  }
  if (std::none_of(found.begin(), found.end(), [](bool value) { return value; })) {
    points_.clear();
    moves_.clear();
    return false;
  }

  // The carried male body in cells for the smoothing and the queries.
  cell_size_ = std::max(settings.smooth_radius, 0.01f);
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    grid_[cell_of(points_[vertex])].push_back(vertex);
  }
  // Smoothing: each move becomes the mean of the moves found around it; a vertex that found no
  // surface takes its neighbours' mean and counts as found from then on.
  for (int round = 0; round < settings.smooth_rounds; ++round) {
    std::vector<Vec3> next = moves_;
    std::vector<bool> next_found = found;
    for (std::size_t vertex = 0; vertex < count; ++vertex) {
      const Cell centre = cell_of(points_[vertex]);
      Vec3 sum{0.0f, 0.0f, 0.0f};
      float total = 0.0f;
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dz = -1; dz <= 1; ++dz) {
            const auto cell = grid_.find({centre.x + dx, centre.y + dy, centre.z + dz});
            if (cell == grid_.end()) {
              continue;
            }
            for (std::size_t other : cell->second) {
              if (!found[other] || !together(his_.holds[other].finger, his_.holds[vertex].finger) ||
                  length(minus(points_[other], points_[vertex])) > settings.smooth_radius) {
                continue;
              }
              for (int k = 0; k < 3; ++k) {
                sum[k] += moves_[other][k];
              }
              total += 1.0f;
            }
          }
        }
      }
      if (total > 0.0f) {
        next[vertex] = {sum[0] / total, sum[1] / total, sum[2] / total};
        next_found[vertex] = true;
      }
    }
    moves_ = std::move(next);
    found = std::move(next_found);
  }
  return true;
}

std::array<float, 3> BodyField::move_at(const std::array<float, 3>& point, int finger) const {
  if (points_.empty()) {
    return {0.0f, 0.0f, 0.0f};
  }
  const Cell centre = cell_of(point);
  const int most_rings = int(std::ceil(settings_.fade / cell_size_)) + 1;
  std::vector<std::pair<float, std::size_t>> near;
  for (int ring = 0; ring <= most_rings; ++ring) {
    for (int dx = -ring; dx <= ring; ++dx) {
      for (int dy = -ring; dy <= ring; ++dy) {
        for (int dz = -ring; dz <= ring; ++dz) {
          if (std::max({std::abs(dx), std::abs(dy), std::abs(dz)}) != ring) {
            continue;
          }
          const auto cell = grid_.find({centre.x + dx, centre.y + dy, centre.z + dz});
          if (cell == grid_.end()) {
            continue;
          }
          for (std::size_t vertex : cell->second) {
            if (together(his_.holds[vertex].finger, finger)) {
              near.emplace_back(length(minus(points_[vertex], point)), vertex);
            }
          }
        }
      }
    }
    // Every point closer than `ring` cells has been seen now.
    if (near.size() >= settings_.nearest) {
      std::nth_element(near.begin(), near.begin() + (settings_.nearest - 1), near.end());
      if (near[settings_.nearest - 1].first <= float(ring) * cell_size_) {
        break;
      }
    }
  }
  if (near.empty()) {
    return {0.0f, 0.0f, 0.0f};
  }
  std::sort(near.begin(), near.end());
  if (near.size() > settings_.nearest) {
    near.resize(settings_.nearest);
  }
  const float keep = std::clamp(1.0f - near.front().first / settings_.fade, 0.0f, 1.0f);
  if (keep <= 0.0f) {
    return {0.0f, 0.0f, 0.0f};
  }
  Vec3 sum{0.0f, 0.0f, 0.0f};
  float total = 0.0f;
  for (const auto& [distance, vertex] : near) {
    const float weight = 1.0f / (distance * distance + 1e-6f);
    for (int k = 0; k < 3; ++k) {
      sum[k] += moves_[vertex][k] * weight;
    }
    total += weight;
  }
  return {sum[0] / total * keep, sum[1] / total * keep, sum[2] / total * keep};
}

void BodyField::Skin::take(const SkinFile& body) {
  const std::vector<float>& positions = body.positions;
  const std::vector<float>& directions = body.normals;
  holds = holds_of(body);
  points.clear();
  normals.clear();
  grid.clear();
  for (std::size_t at = 0; at + 2 < positions.size(); at += 3) {
    points.push_back({positions[at], positions[at + 1], positions[at + 2]});
  }
  if (directions.size() != positions.size()) {
    return;
  }
  for (std::size_t vertex = 0; vertex < points.size(); ++vertex) {
    normals.push_back(
        {directions[vertex * 3], directions[vertex * 3 + 1], directions[vertex * 3 + 2]});
    grid[skin_cell<Cell>(points[vertex])].push_back(vertex);
  }
}

bool BodyField::Skin::off(const Vec3& point, int finger, float& distance, Vec3& normal) const {
  if (normals.empty()) {
    return false;
  }
  const Cell centre = skin_cell<Cell>(point);
  std::vector<std::pair<float, std::size_t>> near;
  float nearest = kSkinCell;
  Vec3 facing{};
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        const auto cell = grid.find({centre.x + dx, centre.y + dy, centre.z + dz});
        if (cell == grid.end()) {
          continue;
        }
        for (const std::size_t vertex : cell->second) {
          if (!together(holds[vertex].finger, finger)) {
            continue;
          }
          const float away = length(minus(points[vertex], point));
          if (away < nearest) {
            nearest = away;
            facing = normals[vertex];
          }
          near.emplace_back(away, vertex);
        }
      }
    }
  }
  // The skin's plane there is the mean of the vertices' planes, the nearest ones first, so it turns
  // evenly as the point goes along. The other side of a thin limb is near too, but faces away.
  Vec3 sum{};
  float off = 0.0f;
  float total = 0.0f;
  for (const auto& [away, vertex] : near) {
    const float faces = std::max(dot(normals[vertex], facing), 0.0f);
    const float weight = std::exp((nearest - away) / kSkinPatch) * faces * faces;
    if (away >= kSkinCell || weight < 0.01f) {
      continue;
    }
    sum = plus(sum, normals[vertex], weight);
    off += weight * dot(minus(point, points[vertex]), normals[vertex]);
    total += weight;
  }
  const float size = length(sum);
  if (total <= 0.0f || size < 0.3f * total) {
    return false;
  }
  normal = {sum[0] / size, sum[1] / size, sum[2] / size};
  distance = off / total;
  return true;
}

BodyField::Foot BodyField::foot_of(const Skin& body, const std::vector<Joint>& joints, int side) {
  Foot foot;
  const auto ankle = std::find_if(joints.begin(), joints.end(),
                                  [side](const Joint& joint) { return joint.name == kFeet[side]; });
  if (ankle == joints.end()) {
    return foot;
  }
  const float ankle_height = ankle->bind[11];
  constexpr float kFar = std::numeric_limits<float>::max();
  foot.low = {kFar, kFar, kFar};
  foot.high = {-kFar, -kFar, -kFar};
  for (std::size_t vertex = 0; vertex < body.points.size(); ++vertex) {
    const Hold& hold = body.holds[vertex];
    const Vec3& point = body.points[vertex];
    if (hold.side != side || hold.foot < 0.5f || point[2] > ankle_height) {
      continue;
    }
    for (std::size_t axis = 0; axis < 3; ++axis) {
      foot.low[axis] = std::min(foot.low[axis], point[axis]);
      foot.high[axis] = std::max(foot.high[axis], point[axis]);
    }
  }
  foot.high[2] = ankle_height;
  foot.found = true;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    foot.found = foot.found && foot.high[axis] - foot.low[axis] > kLeastFoot;
  }
  return foot;
}

bool BodyField::on_her_foot(const Vec3& point, int side, Vec3& place) const {
  const Foot& his = his_feet_[std::size_t(side)];
  const Foot& hers = her_feet_[std::size_t(side)];
  if (!his.found || !hers.found) {
    return false;
  }
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const float size = (hers.high[axis] - hers.low[axis]) / (his.high[axis] - his.low[axis]);
    place[axis] = hers.low[axis] + (point[axis] - his.low[axis]) * size;
  }
  return true;
}

namespace {

// The height of a head's eyes: of the joints in the middle of its eyeballs, which are named after
// the head ("f000_eye_left_ext"). Zero when it has none.
float eye_height(const std::vector<Joint>& joints) {
  constexpr const char* kEyes[] = {"eye_left_ext", "eye_right_ext"};
  float height = 0.0f;
  int found = 0;
  for (const Joint& joint : joints) {
    for (const char* eye : kEyes) {
      if (joint.name.find(eye) != std::string::npos) {
        height += joint.bind[11];
        ++found;
      }
    }
  }
  return found > 0 ? height / float(found) : 0.0f;
}

}  // namespace

BodyField::Head BodyField::head_of(const Skin& head) {
  Head box;
  constexpr float kFar = std::numeric_limits<float>::max();
  box.bottom = kFar;
  box.top = -kFar;
  box.face = {{kFar, kFar}, {-kFar, -kFar}};
  box.skull = box.face;
  // The neck is in the same skin.
  const auto held = [&](std::size_t vertex) { return head.holds[vertex].head >= 0.5f; };
  for (std::size_t vertex = 0; vertex < head.points.size(); ++vertex) {
    if (held(vertex)) {
      box.bottom = std::min(box.bottom, head.points[vertex][2]);
      box.top = std::max(box.top, head.points[vertex][2]);
    }
  }
  const float height = box.top - box.bottom;
  if (!(height > kLeastHead)) {
    return box;
  }
  for (std::size_t vertex = 0; vertex < head.points.size(); ++vertex) {
    const Vec3& point = head.points[vertex];
    const float up = (point[2] - box.bottom) / height;
    if (!held(vertex) || (up > kFaceEnds && up < kSkullBegins)) {
      continue;
    }
    Head::Outline& part = up <= kFaceEnds ? box.face : box.skull;
    for (std::size_t axis = 0; axis < 2; ++axis) {
      part.low[axis] = std::min(part.low[axis], point[axis]);
      part.high[axis] = std::max(part.high[axis], point[axis]);
    }
  }
  box.found = true;
  for (const Head::Outline* part : {&box.face, &box.skull}) {
    for (std::size_t axis = 0; axis < 2; ++axis) {
      box.found = box.found && part->high[axis] - part->low[axis] > kLeastHead;
    }
  }
  return box;
}

bool BodyField::add_heads(const SkinFile& his_head, const SkinFile& her_head) {
  his_head_.take(his_head);
  her_head_.take(her_head);
  his_head_box_ = head_of(his_head_);
  her_head_box_ = head_of(her_head_);
  his_head_box_.eyes = eye_height(his_head.joints);
  her_head_box_.eyes = eye_height(her_head.joints);
  his_neck_ = neck_of(his_, his_head_, his_joints_);
  her_neck_ = neck_of(hers_, her_head_, her_joints_);
  return has_heads();
}

BodyField::Neck BodyField::neck_of(const Skin& body, const Skin& head,
                                   const std::vector<Joint>& joints) {
  const auto joint_named = [&](const char* name) {
    return std::find_if(joints.begin(), joints.end(),
                        [name](const Joint& joint) { return joint.name == name; });
  };
  const auto lower = joint_named("Neck");
  const auto upper = joint_named(kHead);
  Neck neck;
  if (lower == joints.end() || upper == joints.end()) {
    return neck;
  }
  std::vector<Vec3> skin;
  for (const Skin* part : {&body, &head}) {
    for (const Vec3& point : part->points) {
      if (point[2] > lower->bind[11] - kNeckSlice && point[2] < upper->bind[11] + kNeckSlice) {
        skin.push_back(point);
      }
    }
  }
  // Counted in whole steps, so that a long or far neck cannot keep the count from ending.
  const float span = upper->bind[11] - lower->bind[11];
  if (!(span > 0.0f) || span > kNeckStep * float(kMostNeckSteps)) {
    return neck;
  }
  const int steps = int(std::ceil(span / kNeckStep));
  for (int step = 0; step < steps; ++step) {
    const float height = lower->bind[11] + kNeckStep * float(step);
    Vec3 middle = {upper->bind[3], (lower->bind[7] + upper->bind[7]) / 2, height};
    float radius = 0.0f;
    bool whole = false;
    // The middle is that of the skin round it, which is looked for from the middle.
    constexpr int kRounds = 6;
    for (int round = 0; round < kRounds; ++round) {
      std::array<float, kNeckSides> off{};
      for (const Vec3& point : skin) {
        const float x = point[0] - middle[0];
        const float y = point[1] - middle[1];
        const float distance = std::hypot(x, y);
        if (std::fabs(point[2] - height) < kNeckSlice && distance < kWidestNeck) {
          const float turn = std::atan2(x, y) / kWholeTurn + 1.0f;
          const auto side = std::size_t(turn * float(kNeckSides) + 0.5f) % kNeckSides;
          off[side] = std::max(off[side], distance);
        }
      }
      std::array<float, kNeckSides> sorted = off;
      std::sort(sorted.begin(), sorted.end());
      whole = sorted.front() > 0.0f;
      if (!whole) {
        break;
      }
      // The chin and the shoulders do not pull the middle to them.
      const float most = sorted[kNeckSides / 2] * 1.25f;
      radius = 0.0f;
      for (std::size_t side = 0; side < kNeckSides; ++side) {
        const float turn = kWholeTurn * float(side) / float(kNeckSides);
        const float pull = 2.0f * std::min(off[side], most) / float(kNeckSides);
        radius += off[side] / float(kNeckSides);
        middle[0] += std::sin(turn) * pull;
        middle[1] += std::cos(turn) * pull;
      }
    }
    if (whole && (!neck.found || radius < neck.radius)) {
      neck = {middle, radius, true};
    }
  }
  return neck;
}

bool BodyField::on_her_neck(const Vec3& point, bool over_clothes, Vec3& place, float& share) const {
  if (!his_neck_.found || !her_neck_.found) {
    return false;
  }
  const Vec3 from = minus(point, his_neck_.middle);
  const float below = -from[2];
  const float aside = std::hypot(from[0], from[1]) / his_neck_.radius;
  share = over_clothes ? fading(below, kHoodLeft, kHoodWhole) * fading(aside, kOffHood, kRoundHood)
                       : fading(below, kNeckLeft, kNeckWhole) * fading(aside, kOffNeck, kRoundNeck);
  if (share <= 0.0f) {
    return false;
  }
  const float size = her_neck_.radius / his_neck_.radius;
  const float by =
      over_clothes ? size : 1.0f - (1.0f - size) * fading(below, kNeckEnds, kNeckWhole);
  place = plus(her_neck_.middle, from, by);
  return true;
}

std::array<BodyField::Outline, BodyField::kParts> BodyField::outlines_of(
    const Skin& body, const std::vector<Joint>& joints) {
  std::array<Outline, kParts> outlines;
  Vec3 ankle;
  Vec3 shoulder;
  if (place_of(joints, kFeet[0], ankle) && place_of(joints, kShoulders[0], shoulder)) {
    std::vector<Vec3> skin;
    for (std::size_t vertex = 0; vertex < body.points.size(); ++vertex) {
      if (body.holds[vertex].arm[0] + body.holds[vertex].arm[1] < 0.5f) {
        skin.push_back(body.points[vertex]);
      }
    }
    outlines[kTrunk] = Outline::of(skin, {0.0f, 0.0f, ankle[2]}, {0.0f, 0.0f, shoulder[2]});
  }
  // A limb's skin lies within so far of the line from its first joint to its last.
  const auto limb = [&](const char* first, const char* last, std::size_t side,
                        std::array<float, 2> Hold::* held, float widest) {
    Vec3 start;
    Vec3 end;
    std::vector<Vec3> skin;
    if (!place_of(joints, first, start) || !place_of(joints, last, end)) {
      return Outline{};
    }
    for (std::size_t vertex = 0; vertex < body.points.size(); ++vertex) {
      const Vec3& point = body.points[vertex];
      if ((body.holds[vertex].*held)[side] >= 0.5f &&
          length(minus(point, start)) + length(minus(point, end)) <
              length(minus(end, start)) + 2.0f * widest) {
        skin.push_back(point);
      }
    }
    return Outline::of(skin, start, end);
  };
  for (const std::size_t side : {0, 1}) {
    outlines[kFirstArm + side] = limb(kShoulders[side], kHands[side], side, &Hold::arm, kWidestArm);
    outlines[kFirstLeg + side] = limb(kHips[side], kFeet[side], side, &Hold::leg, kWidestLeg);
  }
  return outlines;
}

namespace {

using Vec2 = std::array<float, 2>;

float across(const Vec2& from, const Vec2& one, const Vec2& other) {
  return (one[0] - from[0]) * (other[1] - from[1]) - (one[1] - from[1]) * (other[0] - from[0]);
}

// The corners of a string pulled tight round the points, counterclockwise.
std::vector<Vec2> string_round(std::vector<Vec2> points) {
  std::sort(points.begin(), points.end());
  points.erase(std::unique(points.begin(), points.end()), points.end());
  if (points.size() < 3) {
    return points;
  }
  std::vector<Vec2> corners;
  const auto add = [&](const Vec2& point, std::size_t kept) {
    while (corners.size() > kept &&
           across(corners[corners.size() - 2], corners.back(), point) <= 0) {
      corners.pop_back();
    }
    corners.push_back(point);
  };
  for (const Vec2& point : points) {
    add(point, 1);
  }
  const std::size_t lower = corners.size();
  for (auto point = points.rbegin() + 1; point != points.rend(); ++point) {
    add(*point, lower);
  }
  corners.pop_back();
  return corners;
}

// How far from a middle inside it the string lies in a direction.
float string_off(const std::vector<Vec2>& corners, const Vec2& middle, const Vec2& way) {
  float off = 0.0f;
  for (std::size_t index = 0; index < corners.size(); ++index) {
    const Vec2& one = corners[index];
    const Vec2& next = corners[(index + 1) % corners.size()];
    const Vec2 along = {next[0] - one[0], next[1] - one[1]};
    const Vec2 from = {one[0] - middle[0], one[1] - middle[1]};
    const float turned = way[0] * along[1] - way[1] * along[0];
    if (std::fabs(turned) < 1e-9f) {
      continue;
    }
    const float at = (from[0] * along[1] - from[1] * along[0]) / turned;
    const float share = (from[0] * way[1] - from[1] * way[0]) / turned;
    if (at > 0.0f && share >= -1e-4f && share <= 1.0001f) {
      off = std::max(off, at);
    }
  }
  return off;
}

}  // namespace

BodyField::Outline BodyField::Outline::of(const std::vector<Vec3>& skin, const Vec3& start,
                                          const Vec3& end) {
  Outline outline;
  const float whole = length(minus(end, start));
  if (skin.empty() || !(whole >= kOutlineStep) || whole > kOutlineStep * float(kMostRings - 1)) {
    return outline;
  }
  // Along the line, to the front across it, and to the third side.
  const Vec3 along = plus({}, minus(end, start), 1.0f / whole);
  Vec3 front = plus({0.0f, 1.0f, 0.0f}, along, -along[1]);
  const float slant = length(front);
  if (slant < 0.1f) {
    return outline;
  }
  front = plus({}, front, 1.0f / slant);
  const Vec3 aside = {front[1] * along[2] - front[2] * along[1],
                      front[2] * along[0] - front[0] * along[2],
                      front[0] * along[1] - front[1] * along[0]};
  outline.start = start;
  outline.ways = {aside, front, along};

  std::vector<Ring> rings(std::size_t(whole / kOutlineStep) + 1);
  std::vector<bool> found(rings.size(), false);
  std::vector<Vec3> places;
  for (const Vec3& point : skin) {
    places.push_back(outline.seen(point));
  }
  for (std::size_t index = 0; index < rings.size(); ++index) {
    const float at = kOutlineStep * float(index);
    std::vector<Vec2> slice;
    for (const Vec3& place : places) {
      if (std::fabs(place[2] - at) < kOutlineSlice) {
        slice.push_back({place[0], place[1]});
      }
    }
    const std::vector<Vec2> corners = string_round(std::move(slice));
    if (corners.size() < 3) {
      continue;
    }
    found[index] = true;
    Ring& ring = rings[index];
    for (std::size_t axis = 0; axis < 2; ++axis) {
      const auto [low, high] =
          std::minmax_element(corners.begin(), corners.end(),
                              [axis](const Vec2& a, const Vec2& b) { return a[axis] < b[axis]; });
      ring.middle[axis] = ((*low)[axis] + (*high)[axis]) / 2;
    }
    for (std::size_t side = 0; side < kSides; ++side) {
      const float turn = kWholeTurn * float(side) / float(kSides);
      ring.radii[side] = string_off(corners, ring.middle, {std::sin(turn), std::cos(turn)});
    }
  }
  outline.rings.resize(rings.size());
  for (int index = 0; index < int(rings.size()); ++index) {
    Ring even;
    float total = 0.0f;
    for (int near = std::max(index - kOutlineEven, 0);
         near <= std::min(index + kOutlineEven, int(rings.size()) - 1); ++near) {
      if (!found[std::size_t(near)]) {
        continue;
      }
      const Ring& ring = rings[std::size_t(near)];
      total += 1.0f;
      even.middle[0] += ring.middle[0];
      even.middle[1] += ring.middle[1];
      for (std::size_t side = 0; side < kSides; ++side) {
        const float beside =
            ring.radii[(side + 1) % kSides] + ring.radii[(side + kSides - 1) % kSides];
        even.radii[side] += ring.radii[side] / 2 + beside / 4;
      }
    }
    if (total <= 0.0f) {
      return {};
    }
    even.middle[0] /= total;
    even.middle[1] /= total;
    for (float& radius : even.radii) {
      radius /= total;
    }
    outline.rings[std::size_t(index)] = even;
  }
  return outline;
}

Vec3 BodyField::Outline::seen(const Vec3& point) const {
  const Vec3 from = minus(point, start);
  return {dot(from, ways[0]), dot(from, ways[1]), dot(from, ways[2])};
}

BodyField::Outline::Ring BodyField::Outline::at(float along) const {
  if (rings.empty()) {
    return {};
  }
  // A place that is no number is taken for the first ring, as it cannot be a number of one.
  const float wanted = std::isfinite(along) ? along / kOutlineStep : 0.0f;
  const float place = std::clamp(wanted, 0.0f, float(rings.size() - 1));
  const std::size_t under = std::size_t(place);
  const Ring& one = rings[under];
  const Ring& other = rings[std::min(under + 1, rings.size() - 1)];
  const float share = place - float(under);
  Ring ring;
  for (std::size_t axis = 0; axis < 2; ++axis) {
    ring.middle[axis] = one.middle[axis] + (other.middle[axis] - one.middle[axis]) * share;
  }
  for (std::size_t side = 0; side < kSides; ++side) {
    ring.radii[side] = one.radii[side] + (other.radii[side] - one.radii[side]) * share;
  }
  return ring;
}

float BodyField::Outline::radius(const Ring& ring, float x, float y) {
  const float turn = (std::atan2(x, y) / kWholeTurn + 1.0f) * float(kSides);
  const float share = turn - std::floor(turn);
  const std::size_t side = std::size_t(turn);
  return ring.radii[side % kSides] * (1.0f - share) + ring.radii[(side + 1) % kSides] * share;
}

float BodyField::Outline::size(const Ring& ring) {
  float sum = 0.0f;
  for (const float radius : ring.radii) {
    sum += radius;
  }
  return sum / float(kSides);
}

float BodyField::Reach::share(float along) const {
  return fading(along, begins, whole) * fading(along, ends, whole_to);
}

void BodyField::take_in(const Vec3& point, const Hold& hold, Worn worn, Vec3& place) const {
  const bool each_leg = worn == Worn::Hose || worn == Worn::Shoe;
  const Cut cut = {worn == Worn::Hose ? settings_.hose_close : settings_.close, settings_.loose};
  const Vec3 before = place;
  const std::array<float, 2>& arm = hold.arm;
  const std::array<float, 2> leg = each_leg ? hold.leg : std::array<float, 2>{};
  const float trunk = 1.0f - arm[0] - arm[1] - leg[0] - leg[1] - hold.sheath;
  const std::array<float, kParts> parts = {trunk, arm[0], arm[1], leg[0], leg[1]};
  for (std::size_t part = 0; part < kParts; ++part) {
    if (parts[part] <= 0.0f || his_outlines_[part].rings.empty() ||
        her_outlines_[part].rings.empty()) {
      continue;
    }
    const float along = his_outlines_[part].seen(point)[2];
    const float share = parts[part] * reaches_[part].share(along);
    if (share > 0.0f) {
      Vec3 taken = before;
      take_in(part, point, share, part == kTrunk && !each_leg ? skirt_cut(along) : cut, taken);
      place = plus(place, minus(taken, before), 1.0f);
    }
  }
}

void BodyField::take_in(std::size_t part, const Vec3& point, float share, const Cut& cut,
                        Vec3& place) const {
  const Outline& his = his_outlines_[part];
  const Outline& hers = her_outlines_[part];
  const Vec3 on_him = his.seen(point);
  const Vec3 on_her = hers.seen(place);
  const Outline::Ring his_ring = his.at(on_him[2]);
  const Outline::Ring her_ring = hers.at(on_her[2]);
  const float his_x = on_him[0] - his_ring.middle[0];
  const float his_y = on_him[1] - his_ring.middle[1];
  const float x = on_her[0] - her_ring.middle[0];
  const float y = on_her[1] - her_ring.middle[1];
  const float off = std::hypot(his_x, his_y) - Outline::radius(his_ring, his_x, his_y);
  const float now = std::hypot(x, y);
  const float wanted = Outline::radius(her_ring, x, y) +
                       drawn_in(off, cut, Outline::size(his_ring), Outline::size(her_ring));
  if (now <= wanted) {
    return;
  }
  const float by = (wanted / now - 1.0f) * share;
  place = plus(plus(place, hers.ways[0], x * by), hers.ways[1], y * by);
}

BodyField::Cut BodyField::skirt_cut(float along) const {
  const float drawn = fading(along, skirt_loose_, waist_);
  return {settings_.close, std::lerp(1.0f, settings_.loose, drawn)};
}

float BodyField::drawn_in(float off, const Cut& cut, float his_size, float her_size) const {
  const float over = std::max(off - cut.close, 0.0f);
  const float kept = std::clamp(off, 0.0f, cut.close) + over * cut.loose;
  return std::max(kept * size_share(his_size, her_size), off - settings_.most_in);
}

float BodyField::skirt_off(const Vec3& point, float off) const {
  const Outline& his = his_outlines_[kTrunk];
  const Outline& hers = her_outlines_[kTrunk];
  if (off <= 0.0f || his.rings.empty() || hers.rings.empty()) {
    return off;
  }
  const float along = his.seen(point)[2];
  // Her ring at the same share of the height.
  const float hers_along = along * float(hers.rings.size()) / float(his.rings.size());
  const float wanted = drawn_in(off, skirt_cut(along), Outline::size(his.at(along)),
                                Outline::size(hers.at(hers_along)));
  return off + (wanted - off) * reaches_[kTrunk].share(along);
}

bool BodyField::on_her_head(const Vec3& point, Vec3& place) const {
  const Head& his = his_head_box_;
  const Head& hers = her_head_box_;
  if (!has_heads()) {
    return false;
  }
  const float up = (point[2] - his.bottom) / (his.top - his.bottom);
  const float upper = std::clamp((up - kFaceEnds) / (kAllSkull - kFaceEnds), 0.0f, 1.0f);
  const float skull = upper * upper * (3.0f - 2.0f * upper);
  const auto stretched = [&](const Head::Outline& from, const Head::Outline& to, std::size_t axis) {
    const float size = (to.high[axis] - to.low[axis]) / (from.high[axis] - from.low[axis]);
    return to.low[axis] + (point[axis] - from.low[axis]) * size;
  };
  for (std::size_t axis = 0; axis < 2; ++axis) {
    place[axis] = stretched(his.face, hers.face, axis) * (1.0f - skull) +
                  stretched(his.skull, hers.skull, axis) * skull;
  }
  if (!his.has_eyes() || !hers.has_eyes()) {
    place[2] = hers.bottom + up * (hers.top - hers.bottom);
  } else if (point[2] > his.eyes) {
    place[2] = hers.eyes + (point[2] - his.eyes) * (hers.top - hers.eyes) / (his.top - his.eyes);
  } else {
    place[2] =
        hers.eyes + (point[2] - his.eyes) * (hers.eyes - hers.bottom) / (his.eyes - his.bottom);
  }
  return true;
}

bool BodyField::off_his_head(const Vec3& point, float& off, Vec3& normal) const {
  return his_head_.off(point, kNoFinger, off, normal);
}

bool BodyField::off_her_head(const Vec3& point, float& off, Vec3& normal) const {
  return her_head_.off(point, kNoFinger, off, normal);
}

bool BodyField::off_him(const Vec3& point, int finger, float& off, Vec3& normal) const {
  return his_.off(point, finger, off, normal);
}

bool BodyField::off_her(const Vec3& point, int finger, float& off, Vec3& normal) const {
  return hers_.off(point, finger, off, normal);
}

Vec3 BodyField::surface_move_at(const Vec3& point, float& distance) const {
  return patch_mean(patch_points_, patch_moves_, point, distance);
}

namespace {

// Every vertex's way with her joints where she has them all; the rest goes as the body's surface
// beside it goes, corrected by how the vertices of the piece near it differ from that, so the two
// join.
std::vector<Vec3> carried_moves(const std::vector<Vec3>& points, const SkinFile& piece,
                                const Carried& carried, const BodyField& field,
                                const std::vector<float>& fixed) {
  std::vector<Vec3> moves(points.size());
  std::vector<float> shares(points.size(), 1.0f);
  std::vector<Vec3> held_points;
  std::vector<Vec3> held_differences;
  bool loose = false;
  for (std::size_t vertex = 0; vertex < points.size(); ++vertex) {
    Influence hers = piece.influences[vertex];
    float total = 0.0f;
    float held = 0.0f;
    for (std::size_t k = 0; k < hers.joints.size(); ++k) {
      if (hers.weights[k] <= 0.0f || hers.joints[k] >= carried.hers.size()) {
        continue;
      }
      total += hers.weights[k];
      if (carried.hers[hers.joints[k]]) {
        held += hers.weights[k];
      } else {
        hers.weights[k] = 0.0f;
      }
    }
    const Matrix34 joint = blended(hers, carried.moves);
    moves[vertex] = minus(apply(joint, points[vertex].data()), points[vertex]);
    shares[vertex] = total > 0.0f ? held / total : 1.0f;
    loose = loose || shares[vertex] < 1.0f;
  }
  if (!loose) {
    return moves;
  }
  float distance = 0.0f;
  for (std::size_t vertex = 0; vertex < points.size(); ++vertex) {
    if (shares[vertex] >= 1.0f && (fixed.empty() || fixed[vertex] < 1.0f)) {
      held_points.push_back(points[vertex]);
      held_differences.push_back(
          minus(moves[vertex], field.surface_move_at(points[vertex], distance)));
    }
  }
  for (std::size_t vertex = 0; vertex < points.size(); ++vertex) {
    if (shares[vertex] >= 1.0f) {
      continue;
    }
    Vec3 surface = field.surface_move_at(points[vertex], distance);
    if (!held_points.empty()) {
      const Vec3 difference = patch_mean(held_points, held_differences, points[vertex], distance);
      surface = plus(surface, difference, std::exp(-distance / kJoinReach));
    }
    for (std::size_t axis = 0; axis < 3; ++axis) {
      moves[vertex][axis] =
          moves[vertex][axis] * shares[vertex] + surface[axis] * (1.0f - shares[vertex]);
    }
  }
  return moves;
}

// How far off her skin a vertex is to lie at least that lay `off` his: more for one that lay
// further out, so layers keep their order. A glove keeps what it had, or the fingers would swell.
float least_off(float off, float hand, const FieldSettings& settings) {
  const float share = (off + settings.sunk) / (settings.clearance + settings.sunk);
  const float least =
      settings.least + (settings.clearance - settings.least) * std::clamp(share, 0.0f, 1.0f);
  return least + (std::clamp(off, settings.glove, least) - least) * hand;
}

// A vertex that lies too near to her skin or inside it is brought out along the skin's normal; the
// deeper it lay inside him, past `sunk`, the less, down to nothing (the inside of a thick piece).
// A glove comes out on the side it lay on: in a thin hand the skin of the other side can be the
// nearer one, and vertices side by side would part. All that depends on nothing but its place, so
// vertices two pieces share stay together. What is worn over other clothes keeps a little farther
// off her than it lay off him, or they would come through it. Round the neck they and it took the
// size of hers together, so nothing is added there.
void bring_out(const Vec3& point, const Hold& hold, const BodyField& field, Worn worn,
               Vec3& place) {
  const FieldSettings& settings = field.settings();
  float off = 0.0f;
  Vec3 on_him;
  if (!field.off_him(point, hold.finger, off, on_him)) {
    return;
  }
  float wanted = least_off(off, hold.hand, settings);
  if (worn == Worn::Hood) {
    Vec3 on_neck;
    float with_neck = 0.0f;
    field.on_her_neck(plus(point, on_him, -off), false, on_neck, with_neck);
    const float over = std::min(off, settings.over) + settings.apart;
    wanted = std::max(wanted, over * (1.0f - with_neck));
  }
  const float whole = std::clamp(2.0f + off / settings.sunk, 0.0f, 1.0f);
  Vec3 out = place;
  float left = kMostOut;
  Vec3 normal;
  for (int round = 0; round < kOutRounds && left > 0.0f; ++round) {
    if (!field.off_her(out, hold.finger, off, normal) || off >= wanted) {
      break;
    }
    const float same_side =
        worn == Worn::Glove ? std::clamp(2.0f * dot(normal, on_him), 0.0f, 1.0f) : 1.0f;
    const float push = std::min(wanted - off, left) * same_side;
    out = plus(out, normal, push);
    left -= push;
  }
  place = plus(place, minus(out, place), whole);
}

// The same for what her head holds. It has the size of her head already, and a helmet with a dent
// for every feature of a face would be no helmet: only what would touch her is brought out.
void bring_off_head(const Vec3& point, const BodyField& field, Vec3& place) {
  const FieldSettings& settings = field.settings();
  float off = 0.0f;
  Vec3 normal;
  if (!field.off_his_head(point, off, normal)) {
    return;
  }
  const float wanted = least_off(off, 0.0f, settings);
  const float whole = std::clamp(2.0f + off / settings.sunk, 0.0f, 1.0f);
  Vec3 out = place;
  for (int round = 0; round < kOutRounds; ++round) {
    if (!field.off_her_head(out, off, normal) || off >= wanted) {
      break;
    }
    out = plus(out, normal, std::min(wanted - off, kMostOut / float(kOutRounds)));
  }
  place = plus(place, minus(out, place), whole);
}

}  // namespace

std::vector<float> fit(const SkinFile& piece, const Carried& carried, const BodyField& field,
                       Worn worn, const std::vector<float>& fixed) {
  const std::size_t count = piece.positions.size() / 3;
  if (count == 0 || piece.influences.size() != count || (!fixed.empty() && fixed.size() != count)) {
    return {};
  }
  std::vector<Vec3> points(count);
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    std::copy_n(&piece.positions[vertex * 3], 3, points[vertex].begin());
  }
  std::vector<Vec3> places = carried_moves(points, piece, carried, field, fixed);
  const FieldSettings& settings = field.settings();
  const std::vector<Hold> holds = holds_of(piece);
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    if (!fixed.empty() && fixed[vertex] >= 1.0f) {
      places[vertex] = points[vertex];
      continue;
    }
    Vec3 way = places[vertex];
    if (worn == Worn::Hood) {
      float distance = 0.0f;
      const Vec3 surface = field.surface_move_at(points[vertex], distance);
      const float own =
          std::clamp((distance - settings.lying) / (settings.hanging - settings.lying), 0.0f, 1.0f);
      way = plus(surface, minus(way, surface), own * own * (3.0f - 2.0f * own));
    }
    const Vec3 on_her = plus(points[vertex], way, 1.0f);
    places[vertex] = plus(on_her, field.move_at(on_her, holds[vertex].finger), 1.0f);
    field.take_in(points[vertex], holds[vertex], worn, places[vertex]);
    Vec3 on_neck;
    float share = 0.0f;
    const bool at_neck = field.on_her_neck(points[vertex], worn == Worn::Hood, on_neck, share);
    if (at_neck) {
      places[vertex] = plus(places[vertex], minus(on_neck, places[vertex]), share);
    }
    bring_out(points[vertex], holds[vertex], field, worn, places[vertex]);
    if (at_neck) {
      // From the chin down the neck is of the head's skin.
      bring_off_head(points[vertex], field, places[vertex]);
    }
    Vec3 on_foot;
    if (worn == Worn::Shoe && holds[vertex].foot > 0.0f &&
        field.on_her_foot(points[vertex], holds[vertex].side, on_foot)) {
      places[vertex] = plus(places[vertex], minus(on_foot, places[vertex]), holds[vertex].foot);
    }
    Vec3 on_head;
    if (worn == Worn::Hood && holds[vertex].head > 0.0f &&
        field.on_her_head(points[vertex], on_head)) {
      bring_off_head(points[vertex], field, on_head);
      places[vertex] = plus(places[vertex], minus(on_head, places[vertex]), holds[vertex].head);
    }
  }
  std::vector<float> out;
  out.reserve(count * 3);
  for (const Vec3& place : places) {
    out.insert(out.end(), place.begin(), place.end());
  }
  return out;
}

void keep_off_skin(const SkinFile& piece, const std::vector<float>& shares, const BodyField& field,
                   std::vector<float>& places) {
  const std::vector<Hold> holds = holds_of(piece);
  for (std::size_t vertex = 0; vertex < shares.size(); ++vertex) {
    if (shares[vertex] <= 0.0f) {
      continue;
    }
    Vec3 point;
    Vec3 place;
    std::copy_n(&piece.positions[vertex * 3], 3, point.begin());
    std::copy_n(&places[vertex * 3], 3, place.begin());
    bring_out(point, holds[vertex], field, Worn::Clothes, place);
    std::copy(place.begin(), place.end(), places.begin() + std::ptrdiff_t(vertex * 3));
  }
}

}  // namespace kcds::runtime::appearance::refit
