#include "../quiet_body.hpp"

#include "kcd2s/testkit.hpp"

using kcds::runtime::appearance::cut::QuietBody;

namespace {

void frames(QuietBody& body, int count, bool asked, bool dressed) {
  for (int frame = 0; frame < count; ++frame) {
    body.frame(asked, dressed);
  }
}

}  // namespace

KCD2S_TEST(quiet_body, skins_wait_some_frames_after_they_are_asked_for) {
  QuietBody body;
  KCD2S_CHECK(!body.quiet());
  frames(body, 4, true, false);
  KCD2S_CHECK(!body.quiet());
  // Once for the whole body: it stays so for the pieces after the first.
  frames(body, 1, true, false);
  KCD2S_CHECK(body.quiet());
  frames(body, 20, true, false);
  KCD2S_CHECK(body.quiet());
}

KCD2S_TEST(quiet_body, a_change_of_clothes_starts_the_wait_again) {
  QuietBody body;
  frames(body, 10, true, false);
  frames(body, 1, true, true);
  KCD2S_CHECK(!body.quiet());
  frames(body, 40, true, true);
  KCD2S_CHECK(!body.quiet());
  frames(body, 5, true, false);
  KCD2S_CHECK(body.quiet());
}

KCD2S_TEST(quiet_body, the_wait_starts_again_when_nothing_was_asked_for) {
  QuietBody body;
  frames(body, 10, true, false);
  frames(body, 1, false, false);
  KCD2S_CHECK(!body.quiet());
  // A body nobody asks for anything never gets there.
  frames(body, 10, false, false);
  KCD2S_CHECK(!body.quiet());
}
