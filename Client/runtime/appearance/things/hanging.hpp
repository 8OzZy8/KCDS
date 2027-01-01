// How a worn thing that hangs, such as a pouch on its strap or a rosary, swings on its garment.
//
// The game lets such things swing on joints of their own garment, which the one they are worn on
// does not have. So the thing's skin gets three shapes the engine blends: hanging away from the
// body, to its left and to its right, each as far as it goes at most. A pendulum that hangs from
// the cloth tells every frame how much of them shows. It never goes into the body, and a leg that
// lifts the cloth under it takes it along.
//
// Plain math, no game calls: any thread.
#pragma once

#include <array>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "../cut/cut_opening.hpp"
#include "../refit/skin_file.hpp"
#include "../vectors.hpp"

namespace kcds::runtime::appearance::things {

// What is the same for all things that hang together, so they swing as one.
struct Swings {
  // The place on the body at rest it hangs from. What is above it stays.
  Vector3 from{};
  // From there to its weight, metres.
  float length = 0.1f;
  // Degrees it goes at most to each side.
  float angle = 30.0f;
  // How firmly the cloth pulls it back, 1/s2, and how soon it comes to rest, 1/s. Its own weight
  // is always there.
  float stiffness = 20.0f;
  float damping = 4.0f;

  bool operator==(const Swings&) const = default;
};

// Where it hangs on the garment: the joint that carries the cloth there and, in the space of that
// joint, the place and the ways away from the body, to the side and down.
struct Hinge {
  std::string joint;
  Vector3 place{};
  Vector3 out{};
  Vector3 side{};
  Vector3 down{};

  // A place of the cloth under the thing: the joints that carry it, where it is for each of them,
  // and how far out it is seen from the hinge on the body at rest, radians.
  struct Held {
    std::string joint;
    Vector3 place{};
    float weight = 0.0f;
  };
  struct Under {
    std::vector<Held> held;
    float at_rest = 0.0f;
  };
  std::vector<Under> under;
};

// The cloth as it was made when it is that of `cloth`, which is then fitted to another body, or
// `cloth` itself.
const refit::SkinFile& as_made(const refit::SkinFile& cloth, const refit::SkinFile& made);

// `held`: the place whose cloth carries the thing, so the hinge goes where the thing does. Both
// places are on `made`, the cloth before it was fitted. Empty joint when the cloth has none there.
Hinge hinge_on(const Swings& swings, const Vector3& held, const refit::SkinFile& cloth,
               const refit::SkinFile& made);

// The places of the cloth a thing that hangs is over, from its hinge down; on `made` as above.
std::vector<Vector3> cloth_under(const Swings& swings, const refit::SkinFile& cloth,
                                 const refit::SkinFile& made);

// The shapes, in the order of SwingWeights, and their names in the skin.
inline constexpr std::size_t kSwingShapes = 3;
using SwingWeights = std::array<float, kSwingShapes>;
inline constexpr std::array<const char*, kSwingShapes> kSwingNames{
    "kcds_swing_out", "kcds_swing_side", "kcds_swing_back"};

// Of a thing with vertices at `positions`.
std::array<cut::Shape, kSwingShapes> swing_shapes(const Swings& swings,
                                                  const refit::SkinFile& cloth,
                                                  const std::vector<float>& positions);

// A joint in the world: its place and its turn (x, y, z, w).
struct JointPose {
  std::array<float, 3> place{};
  std::array<float, 4> turn{};
};

// Where a joint of the body is now; nothing when it has no such joint.
using PoseOf = std::function<std::optional<JointPose>(const std::string& joint)>;

class Pendulum {
 public:
  // What shows `seconds` after the last time. It hangs still the first time, after a pause and when
  // the body is somewhere else at once.
  SwingWeights step(const Swings& swings, const Hinge& hinge, const PoseOf& pose_of,
                    double seconds);

  // Clears the simulation state so the next step starts cleanly at rest.
  void reset();

 private:
  bool known_ = false;
  // In the world: what it hangs from, its weight and how fast that one goes.
  Vector3 from_{};
  Vector3 weight_{};
  Vector3 speed_{};
};

}  // namespace kcds::runtime::appearance::things
