#include "../worn_only.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "../../inventory/stock_projection.hpp"
#include "../outfit.hpp"
#include "kcd2s/testkit.hpp"

namespace worn_only = kcds::runtime::appearance::worn_only;
using kcd2s::integration::ItemClassId;
using kcds::runtime::inventory::ItemIdentity;

namespace {

struct Item {
  ItemClassId item_class{};
  bool worn = false;
  bool worn_only = false;
  std::uint64_t handle = 0;
};

std::vector<std::unique_ptr<Item>> bag;
int actor = 0;
int entity = 0;
bool refuses = false;
// The game does not take units away.
bool keeps_units = false;
std::uint64_t next_handle = 1;

ItemClassId class_of(std::uint8_t number) {
  ItemClassId id{};
  id[0] = number;
  return id;
}

void drop(const void* item) {
  std::erase_if(bag, [&](const auto& own) { return own.get() == item; });
}

// How many pieces of a class are put on.
std::ptrdiff_t worn(std::uint8_t number) {
  return std::count_if(bag.begin(), bag.end(), [&](const auto& item) {
    return item->worn && item->item_class == class_of(number);
  });
}

// The allocator gives the address of a piece that went to an item the player owns.
void reuse_address(Item* item, std::uint8_t number) {
  *item = Item{class_of(number), true, false, next_handle++};
}

void start() {
  worn_only::reset(nullptr);
  bag.clear();
  refuses = false;
  keeps_units = false;
}

}  // namespace

// The game's side: the inventory of the player and what is put on.
namespace kcds::runtime::inventory {

ItemIdentity identity_of(void* item) {
  const Item* own = static_cast<Item*>(item);
  return ItemIdentity{own->handle, own->item_class};
}

bool holds(void* item, const ItemIdentity& identity) {
  return std::any_of(bag.begin(), bag.end(), [&](const auto& own) {
    return own.get() == item && identity_of(item) == identity;
  });
}

bool take_unit(void* item) {
  const auto found =
      std::find_if(bag.begin(), bag.end(), [&](const auto& own) { return own.get() == item; });
  if (found == bag.end() || keeps_units) {
    return false;
  }
  bag.erase(found);
  return true;
}

void set_worn_only(void* item, bool worn_only_item) {
  static_cast<Item*>(item)->worn_only = worn_only_item;
}

}  // namespace kcds::runtime::inventory

namespace kcds::runtime::appearance::outfit {

bool wear(void*, void* item, bool on) {
  if (on && refuses) {
    return false;
  }
  static_cast<Item*>(item)->worn = on;
  return true;
}

void* create_item_in_inventory(void*, const std::array<std::uint8_t, 16>& class_id) {
  bag.push_back(std::make_unique<Item>(Item{class_id, false, false, next_handle++}));
  return bag.back().get();
}

}  // namespace kcds::runtime::appearance::outfit

KCD2S_TEST(worn_only, a_piece_no_longer_wanted_goes) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  KCD2S_CHECK(worn(1) == 1 && bag.front()->worn_only);
  worn_only::keep(&actor, &entity, {}, 2);
  KCD2S_CHECK(bag.empty());
}

KCD2S_TEST(worn_only, a_piece_still_wanted_is_not_made_again) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  worn_only::keep(&actor, &entity, {class_of(1), class_of(2)}, 2);
  KCD2S_CHECK(bag.size() == 2 && worn(1) == 1 && worn(2) == 1);
}

KCD2S_TEST(worn_only, a_dropped_piece_comes_back_only_with_a_new_list) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  drop(bag.front().get());
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  KCD2S_CHECK(bag.empty());
  worn_only::keep(&actor, &entity, {class_of(1)}, 2);
  KCD2S_CHECK(worn(1) == 1);
}

KCD2S_TEST(worn_only, a_refused_piece_is_tried_again_with_a_new_list) {
  start();
  refuses = true;
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  KCD2S_CHECK(bag.size() == 1 && worn(1) == 0);
  refuses = false;
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  KCD2S_CHECK(worn(1) == 0);
  worn_only::keep(&actor, &entity, {class_of(1)}, 2);
  KCD2S_CHECK(bag.size() == 1 && worn(1) == 1);
}

KCD2S_TEST(worn_only, a_piece_taken_off_by_hand_stays_off) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  bag.front()->worn = false;
  worn_only::keep(&actor, &entity, {class_of(1), class_of(2)}, 2);
  KCD2S_CHECK(bag.size() == 2 && worn(1) == 0 && worn(2) == 1);
}

KCD2S_TEST(worn_only, leaving_takes_the_pieces_away) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1), class_of(2)}, 1);
  worn_only::reset(&actor);
  KCD2S_CHECK(bag.empty());
}

KCD2S_TEST(worn_only, an_item_at_a_reused_address_is_not_taken_away) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  Item* item = bag.front().get();
  reuse_address(item, 7);
  worn_only::keep(&actor, &entity, {}, 2);
  KCD2S_CHECK(bag.size() == 1 && item->worn && !item->worn_only && worn(7) == 1);
  worn_only::reset(&actor);
  KCD2S_CHECK(bag.size() == 1 && item->worn && !item->worn_only);
}

KCD2S_TEST(worn_only, an_item_of_the_same_class_at_a_reused_address_is_not_the_piece) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  Item* item = bag.front().get();
  // Same class, another handle: still the player's own item.
  reuse_address(item, 1);
  item->worn = false;
  worn_only::keep(&actor, &entity, {class_of(1)}, 2);
  KCD2S_CHECK(bag.size() == 2 && !item->worn && !item->worn_only);
  KCD2S_CHECK(bag.back()->worn && bag.back()->worn_only);
  worn_only::keep(&actor, &entity, {}, 3);
  KCD2S_CHECK(bag.size() == 1 && bag.front().get() == item && !item->worn_only);
}

KCD2S_TEST(worn_only, a_piece_the_game_keeps_stays_worn_only_and_goes_later) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  keeps_units = true;
  worn_only::keep(&actor, &entity, {}, 2);
  KCD2S_CHECK(bag.size() == 1 && worn(1) == 0 && bag.front()->worn_only);
  // Still refused: tried again on the same list, still tracked.
  worn_only::keep(&actor, &entity, {}, 2);
  KCD2S_CHECK(bag.size() == 1 && bag.front()->worn_only);
  keeps_units = false;
  worn_only::keep(&actor, &entity, {}, 2);
  KCD2S_CHECK(bag.empty());
}

KCD2S_TEST(worn_only, a_piece_the_game_keeps_is_put_on_again_when_wanted_again) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  keeps_units = true;
  worn_only::keep(&actor, &entity, {}, 2);
  worn_only::keep(&actor, &entity, {class_of(1)}, 3);
  KCD2S_CHECK(bag.size() == 1 && worn(1) == 1 && bag.front()->worn_only);
  keeps_units = false;
  worn_only::keep(&actor, &entity, {}, 4);
  KCD2S_CHECK(bag.empty());
}

KCD2S_TEST(worn_only, a_piece_the_game_keeps_when_leaving_goes_with_the_next_call) {
  start();
  worn_only::keep(&actor, &entity, {class_of(1)}, 1);
  keeps_units = true;
  worn_only::reset(&actor);
  KCD2S_CHECK(bag.size() == 1 && bag.front()->worn_only);
  keeps_units = false;
  worn_only::keep(&actor, &entity, {}, 1);
  KCD2S_CHECK(bag.empty());
}
