// A small thing the game modelled as a part of a garment, such as a pouch, a rosary or a knife on
// its string, taken out of that garment's skin and worn on another one.
//
// The thing becomes a skin of its own. It keeps its look, and it goes with the cloth it is put on:
// a small one in one piece, as the place of the cloth beside its upper end does, a long one such as
// a belt bends with the cloth all along it. Both skins are read from the player's own game.
//
// Plain data, no game calls: any thread.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "../vectors.hpp"
#include "hanging.hpp"

namespace kcds::runtime::appearance::things {

// When a thing that is worn is seen.
enum class Shown {
  Always,
  // While the game shows the pouch or the bag of the wearer's clothes (worn_bags.hpp).
  WithPouch,
  WithBag,
};

struct Thing {
  // The game path of the skin it is taken from, and any vertex of each connected piece of it.
  std::string from;
  std::vector<std::uint32_t> vertices;
  // The game path of the material it is drawn with.
  std::string material;
  // The file name of the skin it is worn on.
  std::string on;
  // Where its middle goes on the body at rest; where it was without one.
  std::optional<Vector3> at;
  // Degrees around x, then y, then z, about its middle.
  Vector3 turn{};
  float scale = 1.0f;
  // The place whose cloth carries it in one piece, its upper end without one. Things that belong
  // together name the same place, so they stay together.
  std::optional<Vector3> held;
  // Every place of it goes with the cloth beside it, however short it is: a string of beads.
  bool bends = false;
  // It swings (hanging.hpp), in one piece from the cloth at its hinge or the place `held`.
  std::optional<Swings> swings;
  Shown shown = Shown::Always;
};

// The skin of `thing`, with the shapes it swings with, from the file it is a part of and the file
// of the skin it is worn on. Where that is the garment fitted to another body, `made` is the file
// of the garment as it was made, which the places of the thing are on: the thing moves as the cloth
// there did. Empty when either is no skin this can read or the thing is not in it.
std::vector<std::uint8_t> thing_skin(const Thing& thing, const std::vector<std::uint8_t>& from,
                                     const std::vector<std::uint8_t>& on,
                                     const std::vector<std::uint8_t>& made = {});

}  // namespace kcds::runtime::appearance::things
