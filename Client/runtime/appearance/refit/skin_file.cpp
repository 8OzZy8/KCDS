#include "skin_file.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace kcds::runtime::appearance::refit {
namespace {

constexpr std::uint32_t kVersion = 0x746;
constexpr std::size_t kHeaderSize = 16;
constexpr std::size_t kEntrySize = 16;

constexpr std::uint16_t kCompiledBones = 0x2000;
constexpr std::size_t kBonesHead = 32;
constexpr std::size_t kBoneSize = 584;
constexpr std::size_t kBoneInverse = 216;
constexpr std::size_t kBoneBind = 264;
constexpr std::size_t kBoneName = 312;
constexpr std::size_t kBoneNameSize = 256;
constexpr std::size_t kBoneParent = 572;

constexpr std::uint16_t kDataStream = 0x1016;
constexpr std::size_t kStreamHead = 24;
constexpr std::uint32_t kPositionsStream = 0;
constexpr std::uint32_t kPositionSize = 12;
constexpr std::uint32_t kNormalsStream = 1;
constexpr std::uint32_t kNormalSize = 12;
constexpr std::uint32_t kBoneMapStream = 9;
constexpr std::uint32_t kBoneMapSize = 12;

constexpr std::uint16_t kInnerVertices = 0x2005;
constexpr std::size_t kInnerHead = 32;
constexpr std::size_t kInnerSize = 64;
constexpr std::size_t kInnerPosition = 12;
constexpr std::uint16_t kInnerMap = 0x2006;

constexpr std::uint16_t kClothData = 0x101A;
constexpr std::size_t kLinkSize = 12;
// How far a link's kept length may be from its vertices' distance (metres squared, and as a
// share of it) to be one.
constexpr float kLinkSlack = 1e-6f;
constexpr float kLinkShare = 1e-3f;
// A number of a place, a normal or a bind pose beyond this, or none at all, is no part of a body,
// metres (as cut/skin_rewrite.cpp reads them).
constexpr float kFarthest = 100.0f;

template <class T>
T value_at(const std::vector<std::uint8_t>& bytes, std::size_t offset) {
  T value{};
  std::memcpy(&value, &bytes[offset], sizeof(value));
  return value;
}

bool are_finite(const float* values, std::size_t count) {
  return std::all_of(values, values + count, [](float value) { return std::isfinite(value); });
}

// Finite, and near enough to be part of a body.
bool are_usable(const float* values, std::size_t count) {
  return std::all_of(values, values + count,
                     [](float value) { return std::fabs(value) <= kFarthest; });
}

bool read_joints(const std::vector<std::uint8_t>& bytes, const Chunk& chunk,
                 std::vector<Joint>& joints) {
  if (chunk.size < kBonesHead || (chunk.size - kBonesHead) % kBoneSize != 0) {
    return false;
  }
  const std::size_t count = (chunk.size - kBonesHead) / kBoneSize;
  for (std::size_t index = 0; index < count; ++index) {
    const std::size_t record = chunk.offset + kBonesHead + index * kBoneSize;
    Joint joint;
    const char* name = reinterpret_cast<const char*>(&bytes[record + kBoneName]);
    joint.name.assign(name, strnlen(name, kBoneNameSize));
    const auto parent = value_at<std::int32_t>(bytes, record + kBoneParent);
    // Counted wide, as an offset near the end of its range would overflow an int.
    const std::int64_t at = parent == 0 ? -1 : std::int64_t(index) + parent;
    if (at >= std::int64_t(count) || at < -1) {
      return false;
    }
    joint.parent = int(at);
    std::memcpy(joint.bind.data(), &bytes[record + kBoneBind], sizeof(joint.bind));
    if (!are_usable(joint.bind.data(), joint.bind.size())) {
      return false;
    }
    joints.push_back(joint);
  }
  return !joints.empty();
}

float squared_distance(const std::vector<float>& positions, std::uint32_t a, std::uint32_t b) {
  float sum = 0.0f;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const float part = positions[std::size_t(a) * 3 + axis] - positions[std::size_t(b) * 3 + axis];
    sum += part * part;
  }
  return sum;
}

// The engine's own copy of the vertices moves with the drawn ones, each found through the map.
void move_inner_vertices(std::vector<std::uint8_t>& bytes, const Chunk& vertices, const Chunk& map,
                         const std::vector<float>& positions) {
  const std::size_t count = positions.size() / 3;
  if (vertices.size < kInnerHead || map.size < count * 2) {
    return;
  }
  const std::size_t inner_count = (vertices.size - kInnerHead) / kInnerSize;
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    const std::size_t inner = value_at<std::uint16_t>(bytes, map.offset + vertex * 2);
    if (inner < inner_count) {
      std::memcpy(&bytes[vertices.offset + kInnerHead + inner * kInnerSize + kInnerPosition],
                  &positions[vertex * 3], kPositionSize);
    }
  }
}

// The links at the end of a cloth's data take their new lengths. They are read from the last one
// back for as long as each holds the length its two vertices had.
void stretch_links(std::vector<std::uint8_t>& bytes, const Chunk& cloth,
                   const std::vector<float>& before, const std::vector<float>& after) {
  const std::size_t count = before.size() / 3;
  for (std::size_t end = cloth.size; end >= kLinkSize; end -= kLinkSize) {
    const std::size_t at = cloth.offset + end - kLinkSize;
    const auto a = value_at<std::uint32_t>(bytes, at);
    const auto b = value_at<std::uint32_t>(bytes, at + 4);
    const auto kept = value_at<float>(bytes, at + 8);
    if (a >= count || b >= count || a == b) {
      return;
    }
    const float was = squared_distance(before, a, b);
    if (!(std::fabs(kept - was) <= std::max(kLinkSlack, was * kLinkShare))) {
      return;
    }
    const float now = squared_distance(after, a, b);
    std::memcpy(&bytes[at + 8], &now, sizeof(now));
  }
}

}  // namespace

bool read_chunks(const std::vector<std::uint8_t>& bytes, std::vector<Chunk>& chunks) {
  if (bytes.size() < kHeaderSize || std::memcmp(bytes.data(), "CrCh", 4) != 0 ||
      value_at<std::uint32_t>(bytes, 4) != kVersion) {
    return false;
  }
  const auto count = value_at<std::uint32_t>(bytes, 8);
  const std::size_t table = value_at<std::uint32_t>(bytes, 12);
  if (count > kMostChunks || table + std::size_t(count) * kEntrySize > bytes.size()) {
    return false;
  }
  for (std::uint32_t index = 0; index < count; ++index) {
    const std::size_t entry = table + std::size_t(index) * kEntrySize;
    Chunk chunk;
    chunk.type = value_at<std::uint16_t>(bytes, entry);
    chunk.version = value_at<std::uint16_t>(bytes, entry + 2);
    chunk.id = value_at<std::int32_t>(bytes, entry + 4);
    chunk.size = value_at<std::uint32_t>(bytes, entry + 8);
    chunk.offset = value_at<std::uint32_t>(bytes, entry + 12);
    if (chunk.offset + chunk.size > bytes.size()) {
      return false;
    }
    chunks.push_back(chunk);
  }
  return true;
}

bool read_skin(const std::vector<std::uint8_t>& bytes, SkinFile& skin) {
  std::vector<Chunk> chunks;
  if (!read_chunks(bytes, chunks)) {
    return false;
  }
  bool has_joints = false;
  bool has_positions = false;
  bool has_bone_map = false;
  std::size_t vertex_count = 0;
  std::size_t bone_map_count = 0;
  for (const Chunk& chunk : chunks) {
    if (chunk.type == kCompiledBones && !has_joints) {
      if (!read_joints(bytes, chunk, skin.joints)) {
        return false;
      }
      has_joints = true;
      continue;
    }
    if (chunk.type != kDataStream || chunk.size < kStreamHead) {
      continue;
    }
    const auto type = value_at<std::uint32_t>(bytes, chunk.offset + 4);
    const auto count = value_at<std::uint32_t>(bytes, chunk.offset + 8);
    const auto size = value_at<std::uint32_t>(bytes, chunk.offset + 12);
    const std::size_t data = chunk.offset + kStreamHead;
    if (std::size_t(count) * size > chunk.size - kStreamHead) {
      return false;
    }
    if (type == kPositionsStream && !has_positions) {
      if (size != kPositionSize) {
        return false;
      }
      skin.positions.resize(std::size_t(count) * 3);
      std::memcpy(skin.positions.data(), &bytes[data], std::size_t(count) * kPositionSize);
      skin.positions_offset = data;
      vertex_count = count;
      has_positions = true;
    } else if (type == kNormalsStream && size == kNormalSize && skin.normals.empty()) {
      skin.normals.resize(std::size_t(count) * 3);
      std::memcpy(skin.normals.data(), &bytes[data], std::size_t(count) * kNormalSize);
    } else if (type == kBoneMapStream && !has_bone_map) {
      if (size != kBoneMapSize) {
        return false;
      }
      skin.influences.resize(count);
      for (std::uint32_t vertex = 0; vertex < count; ++vertex) {
        const std::size_t at = data + std::size_t(vertex) * kBoneMapSize;
        Influence& influence = skin.influences[vertex];
        for (std::size_t k = 0; k < 4; ++k) {
          influence.joints[k] = value_at<std::uint16_t>(bytes, at + k * 2);
          influence.weights[k] = float(bytes[at + 8 + k]) / 255.0f;
        }
      }
      bone_map_count = count;
      has_bone_map = true;
    }
  }
  if (!has_joints || has_positions != has_bone_map || vertex_count != bone_map_count) {
    return false;
  }
  if (!are_usable(skin.positions.data(), skin.positions.size()) ||
      !are_usable(skin.normals.data(), skin.normals.size())) {
    return false;
  }
  if (!skin.normals.empty() && skin.normals.size() != skin.positions.size()) {
    skin.normals.clear();
  }
  for (const Influence& influence : skin.influences) {
    for (std::size_t k = 0; k < 4; ++k) {
      if (influence.weights[k] > 0.0f && influence.joints[k] >= skin.joints.size()) {
        return false;
      }
    }
  }
  return true;
}

std::vector<std::uint8_t> with_positions(const std::vector<std::uint8_t>& bytes,
                                         const SkinFile& skin,
                                         const std::vector<float>& positions) {
  if (positions.size() != skin.positions.size() || skin.positions.empty() ||
      skin.positions_offset + positions.size() * sizeof(float) > bytes.size()) {
    return {};
  }
  std::vector<std::uint8_t> copy = bytes;
  std::memcpy(&copy[skin.positions_offset], positions.data(), positions.size() * sizeof(float));
  std::vector<Chunk> chunks;
  if (!read_chunks(bytes, chunks)) {
    return {};
  }
  const Chunk* inner = nullptr;
  const Chunk* map = nullptr;
  for (const Chunk& chunk : chunks) {
    if (chunk.type == kInnerVertices && !inner) {
      inner = &chunk;
    } else if (chunk.type == kInnerMap && !map) {
      map = &chunk;
    } else if (chunk.type == kClothData) {
      stretch_links(copy, chunk, skin.positions, positions);
    }
  }
  if (inner && map) {
    move_inner_vertices(copy, *inner, *map, positions);
  }
  return copy;
}

void move_joints(std::vector<std::uint8_t>& bytes, const std::vector<JointMove>& moves) {
  std::vector<Chunk> chunks;
  if (!read_chunks(bytes, chunks)) {
    return;
  }
  for (const Chunk& chunk : chunks) {
    if (chunk.type != kCompiledBones || chunk.size < kBonesHead + moves.size() * kBoneSize) {
      continue;
    }
    for (std::size_t index = 0; index < moves.size(); ++index) {
      const std::size_t record = chunk.offset + kBonesHead + index * kBoneSize;
      const auto bind = value_at<Matrix34>(bytes, record + kBoneBind);
      const auto inverse = value_at<Matrix34>(bytes, record + kBoneInverse);
      const std::array<float, 9>& turn = moves[index].turn;
      const std::array<float, 3>& shift = moves[index].shift;
      // A joint whose pose or move is no number stays as it is, rather than be written as none.
      if (!are_finite(bind.data(), bind.size()) || !are_finite(inverse.data(), inverse.size()) ||
          !are_finite(turn.data(), turn.size()) || !are_finite(shift.data(), shift.size())) {
        continue;
      }
      Matrix34 moved = bind;
      Matrix34 back = inverse;
      for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
          moved[row * 4 + column] = 0.0f;
          back[row * 4 + column] = 0.0f;
          for (std::size_t k = 0; k < 3; ++k) {
            moved[row * 4 + column] += turn[row * 3 + k] * bind[k * 4 + column];
            // A turn's inverse has its rows for columns.
            back[row * 4 + column] += inverse[row * 4 + k] * turn[column * 3 + k];
          }
        }
        moved[row * 4 + 3] = bind[row * 4 + 3] + shift[row];
      }
      for (std::size_t row = 0; row < 3; ++row) {
        // The inverse had the old place at its middle and gets the new one there.
        float middle = inverse[row * 4 + 3];
        for (std::size_t k = 0; k < 3; ++k) {
          middle += inverse[row * 4 + k] * bind[k * 4 + 3] - back[row * 4 + k] * moved[k * 4 + 3];
        }
        back[row * 4 + 3] = middle;
      }
      std::memcpy(&bytes[record + kBoneBind], moved.data(), sizeof(moved));
      std::memcpy(&bytes[record + kBoneInverse], back.data(), sizeof(back));
    }
    return;
  }
}

}  // namespace kcds::runtime::appearance::refit
