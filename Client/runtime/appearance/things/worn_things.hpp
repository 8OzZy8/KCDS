// The things on the players' clothes (Player.setModelShape's `things`, thing.hpp), on the local
// body, its figure in the inventory and every replica.
//
// Each is a skin of its own on an attachment of our own (skin_binding.hpp), so it changes nothing
// of the garment it is on, and goes when that garment is taken off. A skin is made once for all who
// wear the same thing on the same garment. A hidden thing is off the body: an attachment left empty
// would keep the game from dressing it.
//
// Engine thread; the skins are written on a thread of their own.
#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "thing.hpp"

namespace kcds::runtime::appearance::things {

// Every frame, for each body that is drawn: `entity`, a body or the figure of the player `player`,
// wears `things`, which swing when it is `close_by`. `bags` is what the game shows of the wearer's
// pouch and bag (worn_bags::capture). Only remote bodies coalesce changes to bags. The local body
// and its figure update together. After the cuts and shapes of the frame, which tell whose copy a
// worn skin is.
void show(std::uint32_t player, void* entity,
          const std::vector<std::shared_ptr<const Thing>>& things, std::int64_t bags, bool close_by,
          double now, bool remote);

// Once a frame, after them: takes the next skin that is written and forgets the bodies not shown.
void keep_shown(double now);

// The world is left and its bodies with it.
void reset();

}  // namespace kcds::runtime::appearance::things
