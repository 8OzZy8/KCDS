// Room under a skirt for the leg that steps forward in it.
//
// The simulation holds a skirt off the game's own legs, which stay as thick as they were when a
// part makes the body larger: only the moves of the skirt make room for that. A leg that is lifted
// slides up inside the skirt, so a place of it comes to lie over what was farther down the thigh
// and may have grown more.
//
// Plain data, no game calls: any thread.
#pragma once

#include <vector>

#include "../refit/skin_file.hpp"
#include "over_body.hpp"

namespace kcds::runtime::appearance::shape {

// Where a step stops reaching for the cloth farther down, metres.
inline constexpr float kStepEnds = 0.20f;

// How much cloth this far down counts for a place above it, 0 to 1.
float counts_in_step(float distance);

// How much farther out a place this far below the hips goes, when it goes `own` by itself and the
// cloth a step farther down goes `below`.
float further_for_step(float own, float below, float below_hips);

// Moves the simulated cloth below the hips at least as far out as the cloth a step farther down.
// It starts little by little under the hips, so the skirt does not stand off below the belt.
void make_room_for_steps(const refit::SkinFile& skirt, std::vector<PartMoves>& parts);

}  // namespace kcds::runtime::appearance::shape
