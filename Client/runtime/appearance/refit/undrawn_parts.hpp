// The parts of men's clothes nobody is to see, on a woman's body.
//
// One model of a piece holds more parts than one look of it needs: a gambeson has the hem of a mail
// skirt, which a mail shirt's look covers with rings. Every component of a body (clothes, and the
// body itself, C_Body) says which material the parts it knows get: a vector of features at + 0x68,
// 0x48 bytes each, the part's name (a CryString) at + 8 and the material (a shared_ptr) at + 0x10.
// The game goes from the outermost piece to the body and takes the first material a part has, and
// one no component knows keeps whatever was drawn there before. A man's body names the parts that
// are left over and gives them a material that draws nothing. A woman's body doesn't, as nobody
// wore his clothes on it: so it gets those of his.
//
// The first man's body read is held (a reference of its shared_ptr) for the rest of the game, as
// the features taken from it point into what it owns. A woman's body put on before it is held too
// until his parts are given to her, and let go of then.
//
// Engine thread only.
#pragma once

#include <cstddef>
#include <cstdint>

namespace kcds::runtime::appearance::refit::undrawn {

using Logger = void (*)(const char* format, ...);

// Adds the features of a vector to another; one that is there keeps its material. The game's.
using MergeFeatures = void (*)(void* features, const void* added);

// `body_vtable`: C_Body's. False when either is missing: such parts are then drawn on her. The
// logger may be null.
bool install(const void* body_vtable, MergeFeatures merge, Logger logger);

// For every component put on a body, before it is, as the shared_ptr (two pointers: the object and
// its std::_Ref_count) the add is given: a man's body is read once, and each woman's body is given
// his undrawn parts once.
void component_added(void* const* component);

}  // namespace kcds::runtime::appearance::refit::undrawn
