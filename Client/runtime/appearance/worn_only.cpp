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
  // The item's handle and class when it was made: its address may later be another item's.
  inventory::ItemIdentity identity{};
  // It was put on once. Later the player may take it off by hand.
  bool put_on = false;
  // No longer wanted, but the game did not take it away yet: it is tried again on every call.
  bool leaving = false;
};

enum class Outcome {
  // The player dropped or sold it, or its address is another item's now: nothing was done.
  gone,
  // It was taken off and away.
  taken,
  // The game did not take it away: it is still worn only and still tracked.
  kept,
};

Logger log_line = nullptr;
std::uint64_t applied_revision = 0;
std::vector<Piece> pieces;

std::string short_text(const ItemClassId& item_class) {
  return kcd2s::integration::item_class_text(item_class).substr(0, 8);
}

// Takes a piece off and away. Only the item made for it is touched: an item the player owns at
// the same address is left as it is.
Outcome take_away(void* actor, Piece& piece) {
  if (!inventory::holds(piece.item, piece.identity)) {
    return Outcome::gone;
  }
  outfit::wear(actor, piece.item, false);
  piece.put_on = false;
  inventory::set_worn_only(piece.item, false);
  if (!inventory::take_unit(piece.item)) {
    // Still in the inventory: it stays hidden from the stock until it is taken away.
    inventory::set_worn_only(piece.item, true);
    if (log_line && !piece.leaving) {
      log_line("WORN %s taken off, not taken away (tried again)",
               short_text(piece.item_class).c_str());
    }
    piece.leaving = true;
    return Outcome::kept;
  }
  if (log_line) {
    log_line("WORN %s taken off and away", short_text(piece.item_class).c_str());
  }
  return Outcome::taken;
}

// Tries again to take away the pieces the game kept before.
void take_away_leaving(void* actor) {
  std::vector<Piece> kept;
  for (Piece& piece : pieces) {
    if (!piece.leaving || take_away(actor, piece) == Outcome::kept) {
      kept.push_back(piece);
    }
  }
  pieces = std::move(kept);
}

}  // namespace

void install(Logger logger) {
  log_line = logger;
}

void keep(void* actor, void* entity, const std::vector<ItemClassId>& wanted,
          std::uint64_t revision) {
  if (!actor || !entity) {
    return;
  }
  take_away_leaving(actor);
  if (revision == applied_revision) {
    return;
  }
  applied_revision = revision;
  // Pieces no longer wanted go; one the game keeps stays tracked until it goes.
  std::vector<Piece> kept;
  for (Piece& piece : pieces) {
    const bool is_wanted =
        std::find(wanted.begin(), wanted.end(), piece.item_class) != wanted.end();
    if (is_wanted) {
      piece.leaving = false;
      kept.push_back(piece);
    } else if (piece.leaving || take_away(actor, piece) == Outcome::kept) {
      // A leaving piece was just tried above.
      kept.push_back(piece);
    }
  }
  pieces = std::move(kept);
  // New ones are made and put on once. One the game refused is tried again with every new list.
  for (const ItemClassId& item_class : wanted) {
    const auto have = std::find_if(pieces.begin(), pieces.end(), [&](const Piece& piece) {
      return piece.item_class == item_class && inventory::holds(piece.item, piece.identity);
    });
    if (have != pieces.end()) {
      have->put_on = have->put_on || outfit::wear(actor, have->item, true);
      continue;
    }
    void* item = outfit::create_item_in_inventory(entity, item_class);
    if (!item) {
      if (log_line) {
        log_line("WORN %s could not be made", short_text(item_class).c_str());
      }
      continue;
    }
    const inventory::ItemIdentity identity = inventory::identity_of(item);
    inventory::set_worn_only(item, true);
    const bool on = outfit::wear(actor, item, true);
    pieces.erase(std::remove_if(pieces.begin(), pieces.end(),
                                [&](const Piece& piece) { return piece.item_class == item_class; }),
                 pieces.end());
    pieces.push_back(Piece{item_class, item, identity, on});
    if (log_line) {
      log_line("WORN %s made and %s", short_text(item_class).c_str(),
               on ? "put on" : "not put on (the game refused)");
    }
  }
}

void reset(void* actor) {
  // Without an actor nothing can be taken off; the pieces are forgotten. With one, a piece the
  // game keeps stays tracked and is taken away by the next call that has an actor.
  std::vector<Piece> kept;
  if (actor) {
    for (Piece& piece : pieces) {
      if (take_away(actor, piece) == Outcome::kept) {
        kept.push_back(piece);
      }
    }
  }
  pieces = std::move(kept);
  applied_revision = 0;
}

}  // namespace kcds::runtime::appearance::worn_only
