#include "../undrawn_parts.hpp"

#include <array>
#include <cstdint>
#include <cstring>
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

struct Component {
  std::array<std::uint8_t, 0x148> bytes{};

  Component(const void* vtable, std::uint8_t gender, const std::vector<Feature>& features) {
    const void* begin = features.data();
    const void* end = features.data() + features.size();
    std::memcpy(bytes.data(), &vtable, sizeof(vtable));
    bytes[24] = gender;
    bytes[25] = 1;
    std::memcpy(bytes.data() + 0x68, &begin, sizeof(begin));
    std::memcpy(bytes.data() + 0x70, &end, sizeof(end));
  }
};

struct Merge {
  void* into;
  std::vector<std::string> names;
};
std::vector<Merge> merges;

void merge(void* features, const void* added) {
  const std::uint8_t* range[2];
  std::memcpy(range, added, sizeof(range));
  Merge done{features, {}};
  for (const std::uint8_t* at = range[0]; at < range[1]; at += sizeof(Feature)) {
    const char* name = nullptr;
    std::memcpy(&name, at + 0x08, sizeof(name));
    done.names.push_back(name);
  }
  merges.push_back(done);
}

void quiet(const char*, ...) {
}

}  // namespace

KCD2S_TEST(undrawn_parts, a_womans_body_gets_once_what_his_leaves_undrawn) {
  const std::vector<Feature> his = {feature("Skin", &linen), feature("MailSkirtMiddle", &nothing),
                                    feature("MailSkirt", &nothing), feature("Uberlod1", &nothing)};
  const std::vector<Feature> none;
  Component man(&body_class, 1, his);
  Component coat(&clothing_class, 1, his);
  Component first(&body_class, 2, none);
  Component second(&body_class, 2, none);
  KCD2S_CHECK(undrawn::install(&body_class, merge, quiet));

  // Nothing is known of his yet, and a coat is no body.
  undrawn::component_added(first.bytes.data());
  undrawn::component_added(coat.bytes.data());
  undrawn::component_added(nullptr);
  KCD2S_CHECK(merges.empty());

  undrawn::component_added(man.bytes.data());
  KCD2S_CHECK_EQ(merges.size(), std::size_t(1));
  KCD2S_CHECK(merges[0].into == first.bytes.data() + 0x68);
  KCD2S_CHECK((merges[0].names == std::vector<std::string>{"MailSkirtMiddle", "MailSkirt"}));

  undrawn::component_added(second.bytes.data());
  undrawn::component_added(second.bytes.data());
  undrawn::component_added(first.bytes.data());
  KCD2S_CHECK_EQ(merges.size(), std::size_t(2));
  KCD2S_CHECK(merges[1].into == second.bytes.data() + 0x68);
}
