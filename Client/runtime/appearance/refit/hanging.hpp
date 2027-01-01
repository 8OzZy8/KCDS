// What hangs from the belt: a pouch, a satchel, a dagger or the belt's own end, each held by a
// joint of its own under the spine or the hips, on which it swings. Fitted vertex by vertex it
// would shrink, and it would stay behind where the skirt under it goes out over her hips. So it
// moves whole: it lies off her as far as the skirt under it does, and leans out with it from its
// joint down.
//
// Its weight turns the axis of its joint to the vertical. On him the axis leans outward and his
// hips hold the thing off his skirt; the female skeleton has no such shape for it. So on her the
// axis is vertical at rest, and the thing hangs where it was fitted.
//
// One model can be worn by several pieces whose joints swing by different axes, so the axes come
// from the piece and not from the model.
//
// Plain data, no game calls: any thread.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "body_fit.hpp"
#include "skin_file.hpp"

namespace kcds::runtime::appearance::refit {

// Whether each joint holds such a thing or a part of it.
std::vector<bool> joints_of_belt(const std::vector<Joint>& joints, const Carried& carried);

// A joint and the axis its weight turns to the vertical, in the joint's own space.
struct Swing {
  std::string joint;
  std::array<float, 3> axis{};
};

// The axis turned by a rotation (x, y, z, w), of unit length; nothing for one without a direction.
std::optional<std::array<float, 3>> turned_axis(const std::array<float, 3>& axis,
                                                const std::array<float, 4>& rotation);

// Moves what hangs from the belt of `piece`, whose vertices were fitted to `places`. `room`: how
// much wider than on him the skirts are drawn on her, metres. Gives the move of each joint that
// holds such a thing, nothing for the others. A joint that is not in `swings` is not turned.
std::vector<std::optional<JointMove>> hang(const SkinFile& piece, const Carried& carried,
                                           const BodyField& field, float room,
                                           const std::vector<Swing>& swings,
                                           std::vector<float>& places);

}  // namespace kcds::runtime::appearance::refit
