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
// The rings of a trunk: how far apart, how far up and down the skin of one is looked for, and over
// how many rings on each side they are evened out. Cloth does not follow every hollow either.
constexpr float kTrunkStep = 0.01f;
constexpr float kTrunkSlice = 0.015f;
constexpr int kTrunkEven = 4;
constexpr float kWholeTurn = 6.2831853f;
// How far below the hips clothes stop to go with the trunk (metres).
constexpr float kBelowHips = 0.15f;

// From 0 at `none` to 1 at `whole`, even at both ends.
float fading(float at, float none, float whole) {
  const float part = std::clamp((at - none) / (whole - none), 0.0f, 1.0f);
  return part * part * (3.0f - 2.0f * part);
}

// The height of a joint; false when there is none of that name.
bool height_of(const std::vector<Joint>& joints, const char* name, float& height) {
  for (const Joint& joint : joints) {
    if (joint.name == name) {
      height = joint.bind[11];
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
constexpr const char* kArms[] = {"LeftArm", "LeftForeArm", "RightArm", "RightForeArm"};
constexpr const char* kFeet[] = {"LeftFoot", "RightFoot"};
constexpr const char* kToes[] = {"LeftToeBase", "RightToeBase"};
constexpr const char* kHead = "Head";
constexpr const char* kFingers[] = {"Thumb", "Index", "Middle", "Ring", "Pinky"};

// What a vertex held by this joint alone is held by.
Hold hold_of(const std::string& joint) {
  int number = kNoFinger;
  bool hand = false;
  for (const std::string name : kHands) {
    hand = hand || joint.rfind(name, 0) == 0;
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
  return {kNoFinger, hand ? 1.0f : 0.0f};
}

// Whether cloth on one finger may follow the skin of the other; the palm goes with all of them.
bool together(int one, int other) {
  return one == other || one == kNoFinger || other == kNoFinger;
}

}  // namespace

std::vector<bool> joints_of_head(const std::vector<Joint>& joints) {
  std::vector<bool> all(joints.size(), false);
  // Parents come before their children in the file.
  for (std::size_t index = 0; index < joints.size(); ++index) {
    const int parent = joints[index].parent;
    all[index] = joints[index].name == kHead ||
                 (parent >= 0 && std::size_t(parent) < index && all[std::size_t(parent)]);
  }
  return all;
}

std::vector<Hold> holds_of(const SkinFile& skin) {
  std::vector<Hold> joints;
  for (const Joint& joint : skin.joints) {
    joints.push_back(hold_of(joint.name));
  }
  const std::vector<bool> on_head = joints_of_head(skin.joints);
  for (std::size_t index = 0; index < joints.size(); ++index) {
    joints[index].head = on_head[index] ? 1.0f : 0.0f;
    const bool arm = std::any_of(std::begin(kArms), std::end(kArms), [&](const char* name) {
      return skin.joints[index].name.rfind(name, 0) == 0;
    });
    joints[index].arm = arm ? 1.0f : joints[index].hand;
  }
  std::vector<Hold> holds(skin.positions.size() / 3);
  for (std::size_t vertex = 0; vertex < std::min(holds.size(), skin.influences.size()); ++vertex) {
    const Influence& influence = skin.influences[vertex];
    float heaviest = 0.0f;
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
      holds[vertex].arm += weight * joint.arm;
      if (weight > heaviest) {
        heaviest = weight;
        holds[vertex].finger = joint.finger;
        holds[vertex].side = joint.side;
      }
    }
    if (total > 0.0f) {
      holds[vertex].hand /= total;
      holds[vertex].foot /= total;
      holds[vertex].head /= total;
      holds[vertex].arm /= total;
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
  his_trunk_ = trunk_of(his_, his_joints_);
  her_trunk_ = trunk_of(hers_, her_joints_);
  float chest = 0.0f;
  float hips = 0.0f;
  float shoulders = 0.0f;
  if (height_of(his_joints_, "Hips", hips) && height_of(his_joints_, "Spine3", chest) &&
      height_of(his_joints_, "LeftArm", shoulders)) {
    reach_ = {hips - kBelowHips, hips, chest, shoulders};
  } else {
    his_trunk_ = {};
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
  for (float height = lower->bind[11]; height < upper->bind[11]; height += kNeckStep) {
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

BodyField::Trunk BodyField::trunk_of(const Skin& body, const std::vector<Joint>& joints) {
  float hips = 0.0f;
  float shoulders = 0.0f;
  Trunk trunk;
  if (!height_of(joints, "Hips", hips) || !height_of(joints, "LeftArm", shoulders) ||
      shoulders <= hips) {
    return trunk;
  }
  trunk.low = hips - kBelowHips - kTrunkStep * float(kTrunkEven);
  std::vector<Trunk::Ring> rings(std::size_t((shoulders - trunk.low) / kTrunkStep) + 1);
  for (std::size_t index = 0; index < rings.size(); ++index) {
    const float height = trunk.low + kTrunkStep * float(index);
    std::vector<Vec3> skin;
    float front = -std::numeric_limits<float>::max();
    float back = std::numeric_limits<float>::max();
    for (std::size_t vertex = 0; vertex < body.points.size(); ++vertex) {
      const Vec3& point = body.points[vertex];
      if (std::fabs(point[2] - height) < kTrunkSlice && body.holds[vertex].arm < 0.5f) {
        skin.push_back(point);
        front = std::max(front, point[1]);
        back = std::min(back, point[1]);
      }
    }
    if (skin.empty()) {
      return {};
    }
    Trunk::Ring& ring = rings[index];
    ring.middle = (front + back) / 2;
    for (const Vec3& point : skin) {
      const float x = point[0];
      const float y = point[1] - ring.middle;
      const float turn = std::atan2(x, y) / kWholeTurn + 1.0f;
      const auto side = std::size_t(turn * float(Trunk::kSides) + 0.5f) % Trunk::kSides;
      ring.radii[side] = std::max(ring.radii[side], std::hypot(x, y));
    }
    // A direction without a vertex lies between its neighbours.
    const std::array<float, Trunk::kSides> seen = ring.radii;
    for (std::size_t side = 0; side < Trunk::kSides; ++side) {
      for (std::size_t away = 1; ring.radii[side] <= 0.0f && away < Trunk::kSides / 2; ++away) {
        const float one = seen[(side + away) % Trunk::kSides];
        const float other = seen[(side + Trunk::kSides - away) % Trunk::kSides];
        ring.radii[side] = one > 0.0f && other > 0.0f ? (one + other) / 2 : std::max(one, other);
      }
    }
  }
  trunk.rings.resize(rings.size());
  for (int index = 0; index < int(rings.size()); ++index) {
    Trunk::Ring& even = trunk.rings[std::size_t(index)];
    const int first = std::max(index - kTrunkEven, 0);
    const int last = std::min(index + kTrunkEven, int(rings.size()) - 1);
    const float by = 1.0f / float(last - first + 1);
    for (int near = first; near <= last; ++near) {
      const Trunk::Ring& ring = rings[std::size_t(near)];
      even.middle += ring.middle * by;
      for (std::size_t side = 0; side < Trunk::kSides; ++side) {
        const float beside = ring.radii[(side + 1) % Trunk::kSides] +
                             ring.radii[(side + Trunk::kSides - 1) % Trunk::kSides];
        even.radii[side] += (ring.radii[side] / 2 + beside / 4) * by;
      }
    }
  }
  return trunk;
}

BodyField::Trunk::Ring BodyField::Trunk::at(float height) const {
  const float place = std::clamp((height - low) / kTrunkStep, 0.0f, float(rings.size() - 1));
  const std::size_t under = std::size_t(place);
  const Ring& one = rings[under];
  const Ring& other = rings[std::min(under + 1, rings.size() - 1)];
  const float share = place - float(under);
  Ring ring;
  ring.middle = one.middle + (other.middle - one.middle) * share;
  for (std::size_t side = 0; side < kSides; ++side) {
    ring.radii[side] = one.radii[side] + (other.radii[side] - one.radii[side]) * share;
  }
  return ring;
}

float BodyField::Trunk::radius(const Ring& ring, float x, float y) {
  const float turn = (std::atan2(x, y) / kWholeTurn + 1.0f) * float(kSides);
  const float share = turn - std::floor(turn);
  const std::size_t side = std::size_t(turn);
  return ring.radii[side % kSides] * (1.0f - share) + ring.radii[(side + 1) % kSides] * share;
}

float BodyField::Trunk::size(const Ring& ring) {
  float sum = 0.0f;
  for (const float radius : ring.radii) {
    sum += radius;
  }
  return sum / float(kSides);
}

void BodyField::take_in(const Vec3& point, Vec3& place) const {
  if (his_trunk_.rings.empty() || her_trunk_.rings.empty()) {
    return;
  }
  const float share = fading(point[2], reach_.bottom, reach_.hips) *
                      fading(point[2], reach_.shoulders, reach_.chest);
  if (share <= 0.0f) {
    return;
  }
  const Trunk::Ring his = his_trunk_.at(point[2]);
  const Trunk::Ring hers = her_trunk_.at(place[2]);
  const float off = std::hypot(point[0], point[1] - his.middle) -
                    Trunk::radius(his, point[0], point[1] - his.middle);
  const float x = place[0];
  const float y = place[1] - hers.middle;
  const float now = std::hypot(x, y);
  const float size = Trunk::size(hers) / Trunk::size(his);
  const float wanted = Trunk::radius(hers, x, y) + std::max(off, 0.0f) * size;
  if (now <= wanted) {
    return;
  }
  const float by = 1.0f + (wanted / now - 1.0f) * share;
  place[0] = x * by;
  place[1] = hers.middle + y * by;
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
                                const Carried& carried, const BodyField& field) {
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
    if (shares[vertex] >= 1.0f) {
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
// That depends on nothing but its place, so vertices two pieces share stay together. What is worn
// over other clothes keeps a little farther off her than it lay off him, or they would come through
// it.
void bring_out(const Vec3& point, const Hold& hold, const BodyField& field, bool over_clothes,
               Vec3& place) {
  const FieldSettings& settings = field.settings();
  float off = 0.0f;
  Vec3 normal;
  if (!field.off_him(point, hold.finger, off, normal)) {
    return;
  }
  float wanted = least_off(off, hold.hand, settings);
  if (over_clothes) {
    wanted = std::max(wanted, std::min(off, settings.over) + settings.apart);
  }
  const float whole = std::clamp(2.0f + off / settings.sunk, 0.0f, 1.0f);
  Vec3 out = place;
  float left = kMostOut;
  for (int round = 0; round < kOutRounds && left > 0.0f; ++round) {
    if (!field.off_her(out, hold.finger, off, normal) || off >= wanted) {
      break;
    }
    const float push = std::min(wanted - off, left);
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
                       Worn worn) {
  const std::size_t count = piece.positions.size() / 3;
  if (count == 0 || piece.influences.size() != count) {
    return {};
  }
  std::vector<Vec3> points(count);
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    std::copy_n(&piece.positions[vertex * 3], 3, points[vertex].begin());
  }
  std::vector<Vec3> places = carried_moves(points, piece, carried, field);
  const FieldSettings& settings = field.settings();
  const std::vector<Hold> holds = holds_of(piece);
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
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
    Vec3 on_trunk = places[vertex];
    field.take_in(points[vertex], on_trunk);
    places[vertex] =
        plus(places[vertex], minus(on_trunk, places[vertex]), 1.0f - holds[vertex].arm);
    Vec3 on_neck;
    float share = 0.0f;
    const bool at_neck = field.on_her_neck(points[vertex], worn == Worn::Hood, on_neck, share);
    if (at_neck) {
      places[vertex] = plus(places[vertex], minus(on_neck, places[vertex]), share);
    }
    bring_out(points[vertex], holds[vertex], field, worn == Worn::Hood, places[vertex]);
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

}  // namespace kcds::runtime::appearance::refit
