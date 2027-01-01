#include "../undrawn_parts.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "kcd2s/testkit.hpp"

namespace {

namespace undrawn = kcds::runtime::appearance::refit::undrawn;

const int body_class = 0;
const int clothing_class = 0;
const int nothing = 0;
const int linen = 0;

using Feature = std::array<std::uint8_t, 0x48>;

Feature feature(const char* name, const void* material) {
  Feature made{};
  std::memcpy(made.data() + 0x08, &name, sizeof(name));
  std::memcpy(made.data() + 0x10, &material, sizeof(material));
  return made;
}

// A std::_Ref_count as the game's compiler lays it out, which counts what is done to it.
using CountCall = void (*)(void* count);

struct Count {
  const CountCall* vtable;
  std::int32_t uses = 1;
  std::int32_t weak_uses = 1;
  int destroyed = 0;
  int deleted = 0;
};

void destroy(void* count) {
  ++static_cast<Count*>(count)->destroyed;
}

void delete_this(void* count) {
  ++static_cast<Count*>(count)->deleted;
}

const CountCall count_vtable[] = {destroy, delete_this};

struct Component {
  std::array<std::uint8_t, 0x148> bytes{};
  Count count{count_vtable};
  void* shared[2] = {bytes.data(), &count};

  Component(const void* vtable, std::uint8_t gender, const std::vector<Feature>& features) {
    std::memcpy(bytes.data(), &vtable, sizeof(vtable));
    bytes[24] = gender;
    bytes[25] = 1;
    set_features(features.data(), features.data() + features.size());
  }

  void set_features(const void* begin, const void* end) {
    std::memcpy(bytes.data() + 0x68, &begin, sizeof(begin));
    std::memcpy(bytes.data() + 0x70, &end, sizeof(end));
    std::memcpy(bytes.data() + 0x78, &end, sizeof(end));
  }
};

struct Merge {
  void* into;
  std::vector<std::string> names;
};
std::vector<Merge> merges;
// What each body's features are after a merge, as the game's merge keeps them in the body.
std::map<void*, std::vector<Feature>> merged;

void merge(void* features, const void* added) {
  const std::uint8_t* range[2];
  std::memcpy(range, added, sizeof(range));
  const std::uint8_t* own[2];
  std::memcpy(own, features, sizeof(own));
  std::vector<Feature> after;
  for (const std::uint8_t* at = own[0]; at && at < own[1]; at += sizeof(Feature)) {
    std::memcpy(after.emplace_back().data(), at, sizeof(Feature));
  }
  Merge done{features, {}};
  for (const std::uint8_t* at = range[0]; at < range[1]; at += sizeof(Feature)) {
    const char* name = nullptr;
    std::memcpy(&name, at + 0x08, sizeof(name));
    done.names.push_back(name);
    std::memcpy(after.emplace_back().data(), at, sizeof(Feature));
  }
  merges.push_back(done);
  std::vector<Feature>& kept = merged[features];
  kept = std::move(after);
  const void* begin = kept.data();
  const void* end = kept.data() + kept.size();
  std::memcpy(features, &begin, sizeof(begin));
  std::memcpy(static_cast<std::uint8_t*>(features) + 8, &end, sizeof(end));
  std::memcpy(static_cast<std::uint8_t*>(features) + 16, &end, sizeof(end));
}

}  // namespace

// The first test of this file: his parts are read only once, and the tests after it find them.
KCD2S_TEST(undrawn_parts, a_man_without_features_or_a_reference_is_passed_over) {
  const std::vector<Feature> his = {feature("MailSkirt", &nothing)};
  Component without_features(&body_class, 1, his);
  without_features.set_features(nullptr, nullptr);
  Component without_count(&body_class, 1, his);
  without_count.shared[1] = nullptr;
  Component no_gender(&body_class, 1, his);
  no_gender.bytes[25] = 0;
  void* empty[2] = {nullptr, nullptr};
  KCD2S_CHECK(undrawn::install(&body_class, merge, nullptr));

  undrawn::component_added(without_features.shared);
  undrawn::component_added(without_count.shared);
  undrawn::component_added(no_gender.shared);
  undrawn::component_added(empty);
  undrawn::component_added(nullptr);
  KCD2S_CHECK(merges.empty());
  KCD2S_CHECK_EQ(without_features.count.uses, 1);
  KCD2S_CHECK_EQ(no_gender.count.uses, 1);
}

KCD2S_TEST(undrawn_parts, a_womans_body_gets_once_what_his_leaves_undrawn) {
  const std::vector<Feature> his = {feature("Skin", &linen), feature("MailSkirtMiddle", &nothing),
                                    feature("MailSkirt", &nothing), feature("Uberlod1", &nothing)};
  const std::vector<Feature> none;
  Component man(&body_class, 1, his);
  Component coat(&clothing_class, 1, his);
  Component first(&body_class, 2, none);
  Component second(&body_class, 2, none);
  Component dropped(&body_class, 2, none);
  // No logger: the count of his parts is not written anywhere.
  KCD2S_CHECK(undrawn::install(&body_class, merge, nullptr));

  // Nothing is known of his yet, and a coat is no body. The women's bodies are held meanwhile.
  undrawn::component_added(first.shared);
  undrawn::component_added(first.shared);
  undrawn::component_added(dropped.shared);
  undrawn::component_added(coat.shared);
  KCD2S_CHECK(merges.empty());
  KCD2S_CHECK_EQ(first.count.uses, 2);
  KCD2S_CHECK_EQ(dropped.count.uses, 2);
  KCD2S_CHECK_EQ(coat.count.uses, 1);

  // Everything else lets go of one of them before his body comes.
  --dropped.count.uses;
  undrawn::component_added(man.shared);
  KCD2S_CHECK_EQ(merges.size(), std::size_t(1));
  KCD2S_CHECK(merges[0].into == first.bytes.data() + 0x68);
  KCD2S_CHECK((merges[0].names == std::vector<std::string>{"MailSkirtMiddle", "MailSkirt"}));
  // His body is held from now on, hers are let go of again, and the one nobody holds is destroyed.
  KCD2S_CHECK_EQ(man.count.uses, 2);
  KCD2S_CHECK_EQ(first.count.uses, 1);
  KCD2S_CHECK_EQ(first.count.destroyed, 0);
  KCD2S_CHECK_EQ(dropped.count.uses, 0);
  KCD2S_CHECK_EQ(dropped.count.destroyed, 1);
  KCD2S_CHECK_EQ(dropped.count.deleted, 1);

  undrawn::component_added(second.shared);
  undrawn::component_added(second.shared);
  undrawn::component_added(first.shared);
  KCD2S_CHECK_EQ(merges.size(), std::size_t(2));
  KCD2S_CHECK(merges[1].into == second.bytes.data() + 0x68);
  KCD2S_CHECK_EQ(second.count.uses, 1);

  // Another man's body is not read again.
  Component other(&body_class, 1, his);
  undrawn::component_added(other.shared);
  KCD2S_CHECK_EQ(other.count.uses, 1);
  KCD2S_CHECK_EQ(man.count.uses, 2);
}
