#include "../step_room.hpp"

#include <cmath>

#include "kcd2s/testkit.hpp"

using namespace kcds::runtime::appearance;

namespace {

constexpr std::uint16_t kHips = 0;
constexpr std::uint16_t kSimulated = 1;
constexpr float kHipHeight = 1.0f;

// The front of a skirt, a vertex every 5 cm from the hips down, and what a part does with it.
struct Skirt {
  refit::SkinFile skin;
  std::vector<shape::PartMoves> parts{{"body", {}, {}}};

  Skirt() {
    skin.joints = {{"Hips", -1, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, kHipHeight}},
                   {"vcloth_joint_0", 0, {}}};
  }

  void add(float below_hips, float out, float simulated = 1.0f) {
    skin.positions.insert(skin.positions.end(), {0.0f, 0.2f, kHipHeight - below_hips});
    skin.influences.push_back(
        {{kSimulated, kHips, 0, 0}, {simulated, 1.0f - simulated, 0.0f, 0.0f}});
    parts[0].moves.push_back({0.0f, out, 0.0f});
  }

  float out(std::size_t vertex) const {
    return parts[0].moves[vertex][1];
  }
};

bool near(float a, float b) {
  return std::fabs(a - b) < 1e-5f;
}

}  // namespace

KCD2S_TEST(step_room, a_skirt_goes_out_as_far_as_a_step_farther_down) {
  Skirt skirt;
  skirt.add(0.15f, 0.06f);
  skirt.add(0.25f, 0.09f);
  skirt.add(0.35f, 0.08f);
  shape::make_room_for_steps(skirt.skin, skirt.parts);
  KCD2S_CHECK(near(skirt.out(0), 0.09f));
  // What is higher up does not count, and nothing is drawn in.
  KCD2S_CHECK(near(skirt.out(1), 0.09f));
  KCD2S_CHECK(near(skirt.out(2), 0.08f));
}

KCD2S_TEST(step_room, what_no_step_lifts_so_high_does_not_count) {
  Skirt skirt;
  skirt.add(0.15f, 0.06f);
  skirt.add(0.36f, 0.09f);
  shape::make_room_for_steps(skirt.skin, skirt.parts);
  KCD2S_CHECK(near(skirt.out(0), 0.06f));
}

KCD2S_TEST(step_room, a_skirt_starts_to_widen_under_the_hips) {
  Skirt skirt;
  skirt.add(0.02f, 0.05f);
  skirt.add(0.04f, 0.05f);
  skirt.add(0.12f, 0.09f);
  shape::make_room_for_steps(skirt.skin, skirt.parts);
  KCD2S_CHECK(near(skirt.out(0), 0.06f));
  KCD2S_CHECK(near(skirt.out(1), 0.07f));
}

KCD2S_TEST(step_room, only_what_the_simulation_moves_gets_it) {
  Skirt skirt;
  skirt.add(0.15f, 0.06f, 0.0f);
  skirt.add(0.15f, 0.06f, 0.5f);
  skirt.add(0.25f, 0.09f);
  // Above the hips.
  skirt.add(-0.05f, 0.03f);
  shape::make_room_for_steps(skirt.skin, skirt.parts);
  KCD2S_CHECK(near(skirt.out(0), 0.06f));
  KCD2S_CHECK(near(skirt.out(1), 0.075f));
  KCD2S_CHECK(near(skirt.out(3), 0.03f));
}

KCD2S_TEST(step_room, a_slimmer_body_draws_the_skirt_in_as_before) {
  Skirt skirt;
  skirt.add(0.15f, -0.02f);
  skirt.add(0.25f, -0.05f);
  shape::make_room_for_steps(skirt.skin, skirt.parts);
  KCD2S_CHECK(near(skirt.out(0), -0.02f));
  KCD2S_CHECK(near(skirt.out(1), -0.05f));
}
