#include "lying_awake.hpp"

#include "kcd2s/testkit.hpp"

using kcds::runtime::knockout::LyingAwake;
using kcds::runtime::knockout::LyingBody;
using kcds::runtime::knockout::revive_stands_body_up;

namespace {
constexpr LyingBody kLeftLying{true, false, false};
constexpr LyingBody kGameGetsUp{true, true, false};
constexpr LyingBody kUnconscious{true, false, true};
constexpr LyingBody kStanding{false, false, false};
}  // namespace

KCD2S_TEST(lying_awake, a_revive_stands_up_only_a_body_the_game_does_not) {
  KCD2S_CHECK(revive_stands_body_up(kUnconscious));
  KCD2S_CHECK(!revive_stands_body_up(kGameGetsUp));
  KCD2S_CHECK(!revive_stands_body_up(kStanding));
}

KCD2S_TEST(lying_awake, a_body_left_lying_after_a_revive_is_stood_up_once) {
  LyingAwake watch;
  watch.revived(1000);
  KCD2S_CHECK(!watch.update(1016, kLeftLying));
  KCD2S_CHECK(!watch.update(1016 + LyingAwake::kWaitMs - 1, kLeftLying));
  KCD2S_CHECK(watch.update(1016 + LyingAwake::kWaitMs, kLeftLying));
  KCD2S_CHECK(!watch.update(9000, kLeftLying));
}

KCD2S_TEST(lying_awake, the_games_own_getting_up_starts_the_wait_anew) {
  LyingAwake watch;
  watch.revived(1000);
  KCD2S_CHECK(!watch.update(1016, kLeftLying));
  KCD2S_CHECK(!watch.update(2000, kGameGetsUp));
  KCD2S_CHECK(!watch.update(1016 + LyingAwake::kWaitMs, kLeftLying));
  KCD2S_CHECK(!watch.update(3000, kUnconscious));
  KCD2S_CHECK(!watch.update(3100, kLeftLying));
  KCD2S_CHECK(watch.update(3100 + LyingAwake::kWaitMs, kLeftLying));
}

KCD2S_TEST(lying_awake, a_body_on_its_feet_ends_the_watch) {
  LyingAwake watch;
  watch.revived(1000);
  KCD2S_CHECK(!watch.update(1016, kStanding));
  KCD2S_CHECK(!watch.update(2000, kLeftLying));
  KCD2S_CHECK(!watch.update(5000, kLeftLying));
}

KCD2S_TEST(lying_awake, a_fall_without_a_revive_is_left_alone) {
  LyingAwake watch;
  KCD2S_CHECK(!watch.update(1000, kLeftLying));
  KCD2S_CHECK(!watch.update(9000, kLeftLying));
  watch.revived(10000);
  KCD2S_CHECK(!watch.update(10000 + LyingAwake::kWatchMs + 1, kLeftLying));
  KCD2S_CHECK(!watch.update(10000 + LyingAwake::kWatchMs + 5000, kLeftLying));
}
