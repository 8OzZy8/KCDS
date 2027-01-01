#include "../hanging.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "kcd2s/testkit.hpp"

using namespace kcds::runtime::appearance;
using things::Hinge;
using things::JointPose;
using things::Pendulum;
using things::Swings;
using things::SwingWeights;

namespace {

constexpr float kPi = 3.14159265f;

// A cloth before the body and one behind it, each on a joint that is turned about the vertical.
refit::SkinFile cloth() {
  refit::SkinFile skin;
  skin.joints.resize(2);
  skin.joints[0].name = "Front";
  skin.joints[0].bind = {0, -1, 0, 0, 1, 0, 0, 0.1f, 0, 0, 1, 0.9f};
  skin.joints[1].name = "Back";
  skin.joints[1].bind = {1, 0, 0, 0, 0, 1, 0, -0.1f, 0, 0, 1, 0.9f};
  skin.positions = {0.0f, 0.2f, 1.0f, 0.0f, -0.2f, 1.0f};
  // The second is a lining: it faces the body.
  skin.normals = {0.0f, 0.8f, 0.6f, 0.0f, 1.0f, 0.0f};
  skin.influences.resize(2);
  skin.influences[0].weights = {0.8f, 0.2f, 0.0f, 0.0f};
  skin.influences[0].joints = {0, 1, 0, 0};
  skin.influences[1].weights = {1.0f, 0.0f, 0.0f, 0.0f};
  skin.influences[1].joints = {1, 0, 0, 0};
  return skin;
}

Swings pouch() {
  Swings swings;
  swings.from = {0.0f, 0.21f, 1.0f};
  return swings;
}

// The front joint as the body at rest has it, moved.
JointPose front_joint(float x = 0.0f, float y = 0.0f) {
  const float half = std::sqrt(0.5f);
  return {{x, 0.1f + y, 0.9f}, {0.0f, 0.0f, half, half}};
}

// A body with that joint alone.
things::PoseOf body(const JointPose& pose) {
  return [pose](const std::string& joint) {
    return joint == "Front" ? std::optional(pose) : std::nullopt;
  };
}

things::PoseOf front(float x = 0.0f, float y = 0.0f) {
  return body(front_joint(x, y));
}

bool close(float a, float b, float within = 1e-4f) {
  return std::fabs(a - b) < within;
}

float most_of(const SwingWeights& weights) {
  return *std::max_element(weights.begin(), weights.end());
}

Vector3 move_of(const cut::Shape& shape, std::uint32_t vertex) {
  const auto found = std::find(shape.vertices.begin(), shape.vertices.end(), vertex);
  return found == shape.vertices.end() ? Vector3{}
                                       : shape.moves[std::size_t(found - shape.vertices.begin())];
}

}  // namespace

KCD2S_TEST(hanging, its_hinge_is_on_the_joint_of_the_cloth_there) {
  const Hinge hinge = things::hinge_on(pouch(), pouch().from, cloth(), {});
  KCD2S_CHECK_EQ(hinge.joint, std::string("Front"));
  // The joint is turned a quarter to the left: what is before the body is along its x.
  KCD2S_CHECK(close(hinge.place[0], 0.11f) && close(hinge.place[1], 0.0f));
  KCD2S_CHECK(close(hinge.place[2], 0.1f) && close(hinge.out[0], 1.0f));
  KCD2S_CHECK(close(hinge.down[2], -1.0f));
  Swings behind = pouch();
  behind.from = {0.0f, -0.21f, 1.0f};
  const Hinge back = things::hinge_on(behind, behind.from, cloth(), {});
  KCD2S_CHECK_EQ(back.joint, std::string("Back"));
  KCD2S_CHECK(close(back.out[1], -1.0f));
  // Hangs in front, but the cloth behind carries it.
  const Hinge carried = things::hinge_on(pouch(), behind.from, cloth(), {});
  KCD2S_CHECK_EQ(carried.joint, std::string("Back"));
  KCD2S_CHECK(close(carried.out[1], 1.0f));
  // On a cloth fitted to a narrower body, 5 cm further back in front.
  refit::SkinFile narrow = cloth();
  for (std::size_t vertex = 0; vertex < narrow.positions.size() / 3; ++vertex) {
    narrow.positions[vertex * 3 + 1] -= narrow.positions[vertex * 3 + 1] > 0.0f ? 0.05f : 0.0f;
  }
  const Hinge fitted = things::hinge_on(pouch(), pouch().from, narrow, cloth());
  KCD2S_CHECK_EQ(fitted.joint, std::string("Front"));
  KCD2S_CHECK(close(fitted.place[0], 0.06f) && close(fitted.place[2], 0.1f));
  KCD2S_CHECK(things::hinge_on(pouch(), pouch().from, {}, {}).joint.empty());
}

KCD2S_TEST(hanging, its_shapes_turn_it_about_the_hinge) {
  const Swings swings = pouch();
  const std::vector<float> places{0.0f, 0.21f, 1.05f, 0.0f, 0.21f, 0.9f, 0.03f, 0.21f, 0.9f};
  const auto shapes = things::swing_shapes(swings, cloth(), places);
  for (const cut::Shape& shape : shapes) {
    KCD2S_CHECK_EQ(shape.vertices.size(), std::size_t(2));
    const Vector3 first = move_of(shape, 1);
    const Vector3 second = move_of(shape, 2);
    // As far from the hinge and from each other as before.
    KCD2S_CHECK(close(length_of({first[0], first[1], first[2] - 0.1f}), 0.1f));
    KCD2S_CHECK(
        close(length_of({second[0] + 0.03f - first[0], second[1] - first[1], second[2] - first[2]}),
              0.03f));
    KCD2S_CHECK(first[2] > 0.0f);
  }
  KCD2S_CHECK(close(move_of(shapes[0], 1)[1], 0.05f));
  KCD2S_CHECK(close(std::fabs(move_of(shapes[1], 1)[0]), 0.05f));
  KCD2S_CHECK(close(move_of(shapes[1], 1)[0], -move_of(shapes[2], 1)[0]));
}

KCD2S_TEST(hanging, a_leg_that_lifts_the_cloth_takes_it_along) {
  // Below the front cloth is some that a leg carries.
  refit::SkinFile skirt = cloth();
  refit::Joint leg;
  leg.name = "Leg";
  leg.bind = {1, 0, 0, 0, 0, 1, 0, 0.1f, 0, 0, 1, 0.9f};
  skirt.joints.push_back(leg);
  skirt.positions.insert(skirt.positions.end(), {0.0f, 0.2f, 0.9f});
  skirt.normals.insert(skirt.normals.end(), {0.0f, 1.0f, 0.0f});
  skirt.influences.push_back({{2, 0, 0, 0}, {1.0f, 0.0f, 0.0f, 0.0f}});
  const Hinge hinge = things::hinge_on(pouch(), pouch().from, skirt, {});
  KCD2S_CHECK_EQ(hinge.joint, std::string("Front"));
  KCD2S_CHECK(!hinge.under.empty());
  const auto with_leg = [&](float forward) {
    Pendulum pendulum;
    SwingWeights weights{};
    for (int frame = 0; frame < 300; ++frame) {
      const auto pose_of = [&](const std::string& joint) -> std::optional<JointPose> {
        if (joint == "Leg") {
          return JointPose{{0.0f, 0.1f + forward, 0.9f}, {0.0f, 0.0f, 0.0f, 1.0f}};
        }
        return joint == "Front" ? std::optional(front_joint()) : std::nullopt;
      };
      weights = pendulum.step(pouch(), hinge, pose_of, 1.0 / 60.0);
    }
    return weights;
  };
  KCD2S_CHECK(close(most_of(with_leg(0.0f)), 0.0f, 1e-3f));
  KCD2S_CHECK(close(most_of(with_leg(-0.05f)), 0.0f, 1e-3f));
  // 3 cm on 10 cm: about 17 of 30 degrees.
  const SwingWeights lifted = with_leg(0.03f);
  KCD2S_CHECK(lifted[0] > 0.5f && lifted[0] < 0.65f && close(lifted[1], 0.0f, 1e-3f));
  KCD2S_CHECK(close(with_leg(0.5f)[0], 1.0f));
}

KCD2S_TEST(hanging, it_hangs_still_on_a_body_that_stands_or_walks_evenly) {
  const Hinge hinge = things::hinge_on(pouch(), pouch().from, cloth(), {});
  Pendulum pendulum;
  for (int frame = 0; frame < 120; ++frame) {
    const SwingWeights weights = pendulum.step(pouch(), hinge, front(), 1.0 / 60.0);
    KCD2S_CHECK(close(most_of(weights), 0.0f, 1e-3f));
  }
  SwingWeights weights{};
  for (int frame = 0; frame < 600; ++frame) {
    weights = pendulum.step(pouch(), hinge, front(float(frame) * 1.4f / 60.0f), 1.0 / 60.0);
  }
  KCD2S_CHECK(close(most_of(weights), 0.0f, 0.02f));
}

KCD2S_TEST(hanging, a_sudden_step_swings_it_back_and_it_comes_to_rest) {
  const Hinge hinge = things::hinge_on(pouch(), pouch().from, cloth(), {});
  Pendulum pendulum;
  pendulum.step(pouch(), hinge, front(), 0.0);
  // To the right: it stays behind on the left first.
  float right = 0.0f;
  float left = 0.0f;
  SwingWeights weights{};
  for (int frame = 1; frame <= 600; ++frame) {
    weights =
        pendulum.step(pouch(), hinge, front(std::min(float(frame) * 0.02f, 0.2f)), 1.0 / 60.0);
    const auto shapes = things::swing_shapes(pouch(), cloth(), {0.0f, 0.21f, 0.9f});
    float beside = 0.0f;
    for (std::size_t number = 0; number < things::kSwingShapes; ++number) {
      KCD2S_CHECK(weights[number] >= 0.0f && weights[number] <= 1.0f);
      beside += weights[number] * move_of(shapes[number], 0)[0];
    }
    if (frame <= 10) {
      left = std::min(left, beside);
    } else {
      right = std::max(right, beside);
    }
  }
  KCD2S_CHECK(left < -0.01f && right > 0.01f);
  KCD2S_CHECK(close(most_of(weights), 0.0f, 0.01f));
}

KCD2S_TEST(hanging, it_never_goes_into_the_body) {
  const Hinge hinge = things::hinge_on(pouch(), pouch().from, cloth(), {});
  Pendulum pendulum;
  pendulum.step(pouch(), hinge, front(), 0.0);
  float out = 0.0f;
  for (int frame = 1; frame <= 120; ++frame) {
    // Forward: the body pushes it along. Then it stops and the pouch flies on.
    const float y = std::min(float(frame) * 0.05f, 1.0f);
    const SwingWeights weights = pendulum.step(pouch(), hinge, front(0.0f, y), 1.0 / 60.0);
    if (frame <= 20) {
      KCD2S_CHECK(close(weights[0], 0.0f, 1e-3f));
    }
    out = std::max(out, weights[0]);
  }
  KCD2S_CHECK(close(out, 1.0f, 1e-3f));
}

KCD2S_TEST(hanging, it_hangs_down_on_a_body_that_leans) {
  const Hinge hinge = things::hinge_on(pouch(), pouch().from, cloth(), {});
  const Swings swings = pouch();
  Pendulum pendulum;
  // The body leans 20 degrees forward, about its own x.
  const float half = std::sqrt(0.5f);
  const float lean = -10.0f * kPi / 180.0f;
  const JointPose leaning{{0.0f, 0.1f, 0.9f},
                          {std::sin(lean) * half, -std::sin(lean) * half, std::cos(lean) * half,
                           std::cos(lean) * half}};
  SwingWeights weights{};
  for (int frame = 0; frame < 600; ++frame) {
    weights = pendulum.step(swings, hinge, body(leaning), 1.0 / 60.0);
  }
  // Most of the way: the cloth holds it back a little.
  KCD2S_CHECK(weights[0] > 0.45f && weights[0] < 20.0f / 30.0f);
}

KCD2S_TEST(hanging, a_body_that_is_elsewhere_at_once_does_not_throw_it) {
  const Hinge hinge = things::hinge_on(pouch(), pouch().from, cloth(), {});
  Pendulum pendulum;
  pendulum.step(pouch(), hinge, front(), 0.0);
  KCD2S_CHECK(close(most_of(pendulum.step(pouch(), hinge, front(50.0f), 1.0 / 60.0)), 0.0f, 1e-3f));
  KCD2S_CHECK(close(most_of(pendulum.step(pouch(), hinge, front(50.5f), 3.0)), 0.0f, 1e-3f));
}

KCD2S_TEST(hanging, it_swings_alike_at_any_frame_rate) {
  const Hinge hinge = things::hinge_on(pouch(), pouch().from, cloth(), {});
  const auto after = [&](int rate) {
    Pendulum pendulum;
    SwingWeights weights{};
    for (int frame = 0; frame <= rate / 2; ++frame) {
      const float time = float(frame) / float(rate);
      weights = pendulum.step(pouch(), hinge, front(0.05f * std::sin(time * 8.0f)),
                              frame == 0 ? 0.0 : 1.0 / rate);
    }
    return weights[1] - weights[2];
  };
  KCD2S_CHECK(close(after(30), after(120), 0.12f));
}

KCD2S_TEST(hanging, short_position_vectors_do_not_read_out_of_bounds) {
  refit::SkinFile short_skin;
  short_skin.joints.resize(1);
  short_skin.joints[0].name = "Front";
  short_skin.joints[0].bind = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
  for (const std::vector<float> short_pos : {std::vector<float>{1.0f}, {1.0f, 2.0f}}) {
    short_skin.positions = short_pos;
    KCD2S_CHECK(things::cloth_under(pouch(), short_skin, {}).empty());
    KCD2S_CHECK(things::hinge_on(pouch(), pouch().from, short_skin, {}).joint.empty());
    const auto shapes = things::swing_shapes(pouch(), short_skin, {0.0f, 0.21f, 0.9f});
    for (const cut::Shape& shape : shapes) {
      KCD2S_CHECK(shape.vertices.empty());
    }
  }
  const auto shapes = things::swing_shapes(pouch(), cloth(), {0.0f, 0.21f});
  for (const cut::Shape& shape : shapes) {
    KCD2S_CHECK(shape.vertices.empty());
  }
}

KCD2S_TEST(hanging, non_finite_inputs_and_state_recover_cleanly) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const Hinge hinge = things::hinge_on(pouch(), pouch().from, cloth(), {});
  Pendulum pendulum;
  const SwingWeights initial = pendulum.step(pouch(), hinge, front(), 0.0);
  for (float w : initial) {
    KCD2S_CHECK(std::isfinite(w) && w >= 0.0f && w <= 1.0f);
  }
  // A non-finite joint pose resets the pendulum instead of permanently poisoning it.
  const JointPose bad_pose{{nan, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}};
  const SwingWeights poisoned = pendulum.step(pouch(), hinge, body(bad_pose), 1.0 / 60.0);
  for (float w : poisoned) {
    KCD2S_CHECK(std::isfinite(w) && w == 0.0f);
  }
  // Next valid frame resumes cleanly with finite bounded weights.
  for (int frame = 0; frame < 60; ++frame) {
    const SwingWeights weights = pendulum.step(pouch(), hinge, front(0.05f), 1.0 / 60.0);
    for (float w : weights) {
      KCD2S_CHECK(std::isfinite(w) && w >= 0.0f && w <= 1.0f);
    }
  }
  // Degenerate swings parameters are rejected safely.
  Swings zero_length = pouch();
  zero_length.length = 0.0f;
  for (float w : pendulum.step(zero_length, hinge, front(), 1.0 / 60.0)) {
    KCD2S_CHECK(std::isfinite(w) && w == 0.0f);
  }
  Swings zero_angle = pouch();
  zero_angle.angle = 0.0f;
  for (float w : pendulum.step(zero_angle, hinge, front(), 1.0 / 60.0)) {
    KCD2S_CHECK(std::isfinite(w) && w == 0.0f);
  }
  // Non-finite bind matrix yields an empty hinge.
  refit::SkinFile bad_bind = cloth();
  bad_bind.joints[0].bind[3] = nan;
  KCD2S_CHECK(things::hinge_on(pouch(), pouch().from, bad_bind, {}).joint.empty());
  // Reset clears velocity cleanly.
  pendulum.reset();
  const SwingWeights after_reset = pendulum.step(pouch(), hinge, front(2.0f), 1.0 / 60.0);
  KCD2S_CHECK(close(most_of(after_reset), 0.0f, 1e-3f));
}
