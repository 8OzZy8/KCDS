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

KCD2S_TEST(quiet_body, a_long_quiet_period_saturates_and_dressing_resets_it) {
  QuietBody body;
  frames(body, 1'000'000, true, false);
  KCD2S_CHECK(body.quiet());
  KCD2S_CHECK(!body.timed_out());

  body.frame(true, true);
  KCD2S_CHECK(!body.quiet());
  frames(body, 4, true, false);
  KCD2S_CHECK(!body.quiet());
  body.frame(true, false);
  KCD2S_CHECK(body.quiet());
}

KCD2S_TEST(quiet_body, stuck_dressing_times_out_until_requests_stop) {
  QuietBody body;
  frames(body, 29, true, true);
  KCD2S_CHECK(!body.timed_out());
  body.frame(true, true);
  KCD2S_CHECK(body.timed_out());
  frames(body, 1'000'000, true, true);
  KCD2S_CHECK(body.timed_out());
  KCD2S_CHECK(!body.quiet());

  body.frame(false, true);
  KCD2S_CHECK(!body.timed_out());
  frames(body, 4, true, false);
  KCD2S_CHECK(!body.quiet());
  body.frame(true, false);
  KCD2S_CHECK(body.quiet());
}

KCD2S_TEST(quiet_body, repeated_changes_of_clothes_cannot_extend_the_wait) {
  QuietBody body;
  for (int change = 0; change < 6; ++change) {
    frames(body, 4, true, false);
    KCD2S_CHECK(!body.timed_out());
    body.frame(true, true);
  }
  KCD2S_CHECK(!body.quiet());
  KCD2S_CHECK(body.timed_out());
}

KCD2S_TEST(quiet_body, reaching_quiet_resets_wait_budget_for_later_dressing) {
  QuietBody body;
  // Burn most of the wait budget before reaching quiet.
  frames(body, 25, true, true);
  KCD2S_CHECK(!body.timed_out());
  frames(body, 5, true, false);
  KCD2S_CHECK(body.quiet());
  KCD2S_CHECK(!body.timed_out());

  // A later dressing episode while asked stays true gets a full fresh wait window.
  body.frame(true, true);
  KCD2S_CHECK(!body.quiet());
  KCD2S_CHECK(!body.timed_out());
  frames(body, 28, true, true);
  KCD2S_CHECK(!body.timed_out());
  body.frame(true, true);
  KCD2S_CHECK(body.timed_out());
}
