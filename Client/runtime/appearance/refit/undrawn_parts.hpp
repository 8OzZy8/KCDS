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
// Engine thread only.
#pragma once

#include <cstddef>
#include <cstdint>

namespace kcds::runtime::appearance::refit::undrawn {

using Logger = void (*)(const char* format, ...);

// Adds the features of a vector to another; one that is there keeps its material. The game's.
using MergeFeatures = void (*)(void* features, const void* added);

// `body_vtable`: C_Body's. False when either is missing: such parts are then drawn on her.
bool install(const void* body_vtable, MergeFeatures merge, Logger logger);

// For every component put on a body, before it is: a man's body is read once, and each woman's body
// is given his undrawn parts once.
void component_added(void* component);

}  // namespace kcds::runtime::appearance::refit::undrawn
