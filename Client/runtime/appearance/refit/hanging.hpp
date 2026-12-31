// What hangs from the belt: a pouch, a satchel, a dagger or the belt's own end, each held by a
// joint of its own under the spine or the hips, on which it swings. Fitted vertex by vertex it
// would shrink, and it would stay behind where the skirt under it goes out over her hips. So it
// moves whole: it keeps off her what it kept off him, and leans out with the skirt from its joint
// down.
//
// Its weight turns the axis of its joint to the vertical. On him the axis leans outward and his
// hips hold the thing off his skirt; the female skeleton has no such shape for it. So on her the
// axis is vertical at rest, and the thing hangs where it was fitted.
//
// Plain data, no game calls: any thread.
#pragma once

#include <array>
#include <optional>
#include <vector>

#include "body_fit.hpp"
#include "skin_file.hpp"

namespace kcds::runtime::appearance::refit {

// Moves what hangs from the belt of `piece`, whose vertices were fitted to `places`. `room`: how
// much wider than on him the skirts are drawn on her, metres. Gives the move of each joint that
// holds such a thing, nothing for the others.
std::vector<std::optional<JointMove>> hang(const SkinFile& piece, const Carried& carried,
                                           const BodyField& field, float room,
                                           std::vector<float>& places);

}  // namespace kcds::runtime::appearance::refit
