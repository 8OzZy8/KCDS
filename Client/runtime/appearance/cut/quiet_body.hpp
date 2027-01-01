#pragma once

namespace kcds::runtime::appearance::cut {

// Tells when skins may be made ready beside the pieces of a body: once the game has not dressed it
// for some frames. A change of clothes only shows on a body some frames after it is known.
class QuietBody {
 public:
  // Every frame: whether a skin was asked for since the frame before, and whether the game dresses
  // the body.
  void frame(bool asked, bool dressed) {
    if (!asked) {
      frames_ = 0;
      waited_ = 0;
      return;
    }
    if (dressed) {
      frames_ = 0;
    } else if (frames_ < kFrames) {
      ++frames_;
    }
    // Changing clothes can restart the quiet period, but cannot extend the wait forever.
    if (quiet()) {
      waited_ = 0;
    } else if (waited_ < kMostQuietWaitFrames) {
      ++waited_;
    }
  }

  bool quiet() const {
    return frames_ == kFrames;
  }

  bool timed_out() const {
    return waited_ == kMostQuietWaitFrames;
  }

 private:
  static constexpr int kFrames = 5;
  static constexpr int kMostQuietWaitFrames = 30;
  int frames_ = 0;
  int waited_ = 0;
};

}  // namespace kcds::runtime::appearance::cut
