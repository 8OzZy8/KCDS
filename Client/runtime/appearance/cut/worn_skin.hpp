// The skins a body wears, as their attachments hold them, and the shapes a worn skin blends
// (WHGame 1.5.5).
//
//   IAttachment      slot 7 SetFlags(u32), slot 8 GetFlags, slot 29 its skin interface
//   IAttachmentSkin  slot 2 GetISkin, slot 3 its CVertexAnimation
//   ISkin            slot 4 the file it was loaded from
//   CVertexAnimation slot 1 SetFrameWeightByName(skin, name, weight), slot 2 makes the states of a
//                    skin's shapes (and returns how many), slot 3 forgets them
//
// Simulated cloth has no CVertexAnimation until a skin of it has shapes; its attachment's slot 27
// makes one for a skin.
//
// The engine blends a worn skin's shapes only while its attachment has the flags 0x40 (skinned on
// the graphics card) and 0x80 (with shapes). A skin put on in place of another keeps the states
// of the one before, so they are made anew. The engine writes the shapes in use into a list with as
// many places as the body has joints, shared by everything it wears and not checked: only a few
// may have a weight at a time.
//
// Engine thread.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace kcds::runtime::appearance::cut::worn {

// Shapes that may have a weight on one body.
inline constexpr std::size_t kMostShapes = 64;

struct Worn {
  void* manager = nullptr;
  void* attachment = nullptr;
  // The attachment object the skin is bound with (skin_binding.hpp).
  void* object = nullptr;
  // The game path of the skin, in lower case with '/'.
  std::string path;
  // A thing can have a different path after the body reshapes it.
  bool thing = false;
};

// Every skin on a body's attachment manager but those only readied and those the game takes off.
std::vector<Worn> skins(void* manager);

// The skin itself, which the attachment holds.
void* skin_of(const Worn& worn);

// Checks the current binding without dereferencing a cached attachment.
bool still_worn(void* manager, const Worn& worn);

// Whether `path` is the model named `model` ("coat01_torso.skin", any case), also as it was fitted
// to a body of the other gender (refit/worn_pieces.hpp).
bool is_model(const std::string& path, const std::string& model);

// Has the game make what it draws `skin` with on this body, on a hidden attachment of ours beside
// the piece. Asked every frame until it is true; a swap() to that skin then shows it at once, where
// the piece would be gone for some frames. Also true when the game takes too long.
bool ready(const Worn& worn, void* skin);

// Every frame before ready(). While the game dresses the body, keep our hidden skins off it.
// If the wait times out, ready() allows a direct swap.
void heed_dressing(void* manager);

// Once a second for a body: takes away what ready() put on it and nobody asked for since.
void drop_unasked(void* manager);

// Puts `skin` on in place of what `worn` holds, drawn with the same materials and ready to blend
// its shapes, all of them at no weight. `worn` then holds the new object. False when the game
// refused it.
bool swap(Worn& worn, void* skin, const std::string& path);

// Has an attachment of ours blend the shapes of `skin`, which is bound to it next.
void blend_shapes_of(void* manager, void* attachment, void* skin);

// What the names of the attachments of worn things (things/worn_things.hpp) begin with.
inline constexpr const char* kThingPrefix = "kcds_thing_";

inline bool is_thing(std::string_view name, std::string_view path) {
  return name.starts_with(kThingPrefix) ||
         path.find("objects/kcds_things/") != std::string_view::npos;
}

// Removes any tracked blend-shape flags for an attachment that is being removed.
void forget_attachment(void* manager, void* attachment);

// How many times a skin of a body was swapped: with the same number no shape lost its weight to a
// swap.
unsigned swaps(void* manager);

// A number for what a body wears now, another one once the game dressed it anew. Much cheaper than
// skins().
std::uint64_t state_of(void* manager);

// Whether the skin is drawn over simulated cloth.
bool simulated(const Worn& worn);

// The weight of a shape of the skin worn, by its name.
void set_weight(const Worn& worn, const std::string& shape, float weight);
void set_weight(void* attachment, const std::string& shape, float weight);

// Every few seconds, forget bodies seen by neither heed_dressing() nor drop_unasked().
// Another body can come to lie where one that is gone was.
void forget_gone();

// Forgets the attachments changed, once the world has taken them away.
void forget();

}  // namespace kcds::runtime::appearance::cut::worn
