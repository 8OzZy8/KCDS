#pragma once

namespace kcds::runtime::appearance::cut {

// Tells when skins may be made ready beside the pieces of a body: once the game has not dressed it
// for some frames. A change of clothes only shows on a body some frames after it is known.
class QuietBody {
 public:
  // Every frame: whether a skin was asked for since the frame before, and whether the game dresses
  // the body.
  void frame(bool asked, bool dressed) {
    frames_ = asked && !dressed ? frames_ + 1 : 0;
  }

  bool quiet() const {
    return frames_ >= kFrames;
  }

 private:
  static constexpr int kFrames = 5;
  int frames_ = 0;
};

}  // namespace kcds::runtime::appearance::cut
