#include "undrawn_parts.hpp"

#include <array>
#include <cstring>
#include <string_view>
#include <unordered_set>
#include <vector>

#include "worn_pieces.hpp"

namespace kcds::runtime::appearance::refit::undrawn {
namespace {

constexpr std::size_t kGender = 24;
constexpr std::size_t kGenderSet = 25;
constexpr std::size_t kFeatures = 0x68;
constexpr std::size_t kFeatureSize = 0x48;
constexpr std::size_t kFeatureName = 0x08;
constexpr std::size_t kFeatureMaterial = 0x10;
constexpr std::size_t kMostFeatures = 512;
// A part his body leaves undrawn: its material is the one that draws nothing.
constexpr std::string_view kUndrawnPart = "MailSkirt";
// The stand-ins for a whole body seen from afar: hers has its own.
constexpr std::string_view kFarBody = "Uberlod";

using Feature = std::array<std::uint8_t, kFeatureSize>;

// A std::vector as the game's compiler lays it out.
struct Features {
  const std::uint8_t* begin = nullptr;
  const std::uint8_t* end = nullptr;
  const std::uint8_t* room = nullptr;
};

const void* body_vtable = nullptr;
MergeFeatures merge_features = nullptr;
Logger log_line = nullptr;
// His undrawn parts, as they lie in his body, which the game keeps: they are only read from here.
std::vector<Feature> undrawn_parts;
// The women's bodies that were there before his was read, and those that have his parts.
std::unordered_set<std::uint8_t*> waiting;
std::unordered_set<std::uint8_t*> given;

template <class T>
T read(const void* object, std::size_t offset) {
  T value{};
  std::memcpy(&value, static_cast<const std::uint8_t*>(object) + offset, sizeof(value));
  return value;
}

std::string_view name_of(const std::uint8_t* feature) {
  const char* name = read<const char*>(feature, kFeatureName);
  return name ? name : "";
}

void read_his(const std::uint8_t* body) {
  const auto features = read<Features>(body, kFeatures);
  const std::size_t count = std::size_t(features.end - features.begin) / kFeatureSize;
  if (count > kMostFeatures) {
    return;
  }
  const void* nothing = nullptr;
  for (std::size_t index = 0; index < count; ++index) {
    const std::uint8_t* feature = features.begin + index * kFeatureSize;
    if (name_of(feature) == kUndrawnPart) {
      nothing = read<const void*>(feature, kFeatureMaterial);
    }
  }
  if (!nothing) {
    return;
  }
  for (std::size_t index = 0; index < count; ++index) {
    const std::uint8_t* feature = features.begin + index * kFeatureSize;
    if (read<const void*>(feature, kFeatureMaterial) == nothing &&
        name_of(feature).substr(0, kFarBody.size()) != kFarBody) {
      std::memcpy(undrawn_parts.emplace_back().data(), feature, kFeatureSize);
    }
  }
  log_line("REFIT %zu parts of men's clothes are not drawn on a woman", undrawn_parts.size());
}

void give(std::uint8_t* body) {
  const std::uint8_t* begin = undrawn_parts.front().data();
  const std::uint8_t* end = begin + undrawn_parts.size() * kFeatureSize;
  const Features his{begin, end, end};
  merge_features(body + kFeatures, &his);
  given.insert(body);
}

}  // namespace

bool install(const void* given_vtable, MergeFeatures merge, Logger logger) {
  body_vtable = given_vtable;
  merge_features = merge;
  log_line = logger;
  return body_vtable && merge_features;
}

void component_added(void* component) {
  if (!body_vtable || !merge_features || !component ||
      read<const void*>(component, 0) != body_vtable) {
    return;
  }
  auto* body = static_cast<std::uint8_t*>(component);
  if (!body[kGenderSet]) {
    return;
  }
  if (body[kGender] == pieces::kFemale && given.count(body) == 0) {
    waiting.insert(body);
  } else if (body[kGender] == pieces::kMale && undrawn_parts.empty()) {
    read_his(body);
  }
  if (undrawn_parts.empty()) {
    return;
  }
  for (std::uint8_t* hers : waiting) {
    give(hers);
  }
  waiting.clear();
}

}  // namespace kcds::runtime::appearance::refit::undrawn
