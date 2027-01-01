#include "worn_only.hpp"

#include <algorithm>
#include <string>

#include "../inventory/stock_projection.hpp"
#include "outfit.hpp"

namespace kcds::runtime::appearance::worn_only {
namespace {

using kcd2s::integration::ItemClassId;

struct Piece {
  ItemClassId item_class{};
  void* item = nullptr;
  // It was put on once. Later the player may take it off by hand.
  bool put_on = false;
};

Logger log_line = nullptr;
std::uint64_t applied_revision = 0;
std::vector<Piece> pieces;

// A piece the player has dropped or sold is no longer there to take.
void take_away(void* actor, const Piece& piece) {
  if (!inventory::holds(piece.item)) {
    return;
  }
  outfit::wear(actor, piece.item, false);
  inventory::set_worn_only(piece.item, false);
  inventory::take_unit(piece.item);
  if (log_line) {
    log_line("WORN %s taken off",
             kcd2s::integration::item_class_text(piece.item_class).substr(0, 8).c_str());
  }
}

}  // namespace

void install(Logger logger) {
  log_line = logger;
}

void keep(void* actor, void* entity, const std::vector<ItemClassId>& wanted,
          std::uint64_t revision) {
  if (!actor || !entity || revision == applied_revision) {
    return;
  }
  applied_revision = revision;
  // Pieces no longer wanted go.
  std::vector<Piece> kept;
  for (const Piece& piece : pieces) {
    if (std::find(wanted.begin(), wanted.end(), piece.item_class) == wanted.end()) {
      take_away(actor, piece);
    } else {
      kept.push_back(piece);
    }
  }
  pieces = std::move(kept);
  // New ones are made and put on once. One the game refused is tried again with every new list.
  for (const ItemClassId& item_class : wanted) {
    const auto have = std::find_if(pieces.begin(), pieces.end(), [&](const Piece& piece) {
      return piece.item_class == item_class && inventory::holds(piece.item);
    });
    if (have != pieces.end()) {
      have->put_on = have->put_on || outfit::wear(actor, have->item, true);
      continue;
    }
    void* item = outfit::create_item_in_inventory(entity, item_class);
    if (!item) {
      if (log_line) {
        log_line("WORN %s could not be made",
                 kcd2s::integration::item_class_text(item_class).substr(0, 8).c_str());
      }
      continue;
    }
    inventory::set_worn_only(item, true);
    const bool on = outfit::wear(actor, item, true);
    pieces.erase(std::remove_if(pieces.begin(), pieces.end(),
                                [&](const Piece& piece) { return piece.item_class == item_class; }),
                 pieces.end());
    pieces.push_back(Piece{item_class, item, on});
    if (log_line) {
      log_line("WORN %s made and %s",
               kcd2s::integration::item_class_text(item_class).substr(0, 8).c_str(),
               on ? "put on" : "not put on (the game refused)");
    }
  }
}

void reset(void* actor) {
  for (const Piece& piece : pieces) {
    if (actor) {
      take_away(actor, piece);
    }
  }
  pieces.clear();
  applied_revision = 0;
}

}  // namespace kcds::runtime::appearance::worn_only
