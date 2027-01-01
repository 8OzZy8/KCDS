// A whole file of a piece fitted to a body of the other gender: its vertices (body_fit.hpp) and the
// joints that body does not have.
//
// Simulated cloth is two skins: the drawn one, held by joints of its own ("vcloth_joint_0" and so
// on), and a coarse one the simulation moves. The game drives each such joint with the simulated
// vertex that lies within a centimetre of it at rest, and a joint without one stays where it is.
// So the joints move exactly as the vertices of the simulated mesh do, in both files, and the drawn
// cloth on them as the simulated mesh around it does.
//
// Plain data, no game calls: any thread.
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "body_fit.hpp"
#include "hanging.hpp"
#include "skin_file.hpp"

namespace kcds::runtime::appearance::refit {

// Where the vertices of a simulated mesh lay and lie now.
struct SimulatedMesh {
  std::vector<std::array<float, 3>> before;
  std::vector<std::array<float, 3>> after;
};

struct FitOptions {
  Worn worn = Worn::Clothes;
  // The mesh `bytes` is itself simulated: its vertices are given in `simulated`.
  bool is_simulated = false;
  // How much wider a simulated skirt is drawn than it is simulated, metres.
  float skirt_room = 0.0f;
  // The piece is made to be worn under armour.
  bool under_armour = false;
  // The same for a file that holds no skirt but what hangs over one (hanging.hpp).
  float hanging_room = 0.0f;
  std::vector<Swing> swings;
  // Only a woman playing the male clips has her weapon slots placed by the retarget.
  bool for_woman = true;
};

// The file `bytes` fitted; empty when it cannot be. `simulated`: the mesh that moves the piece's
// cloth, empty for none; filled when the file is that mesh.
std::vector<std::uint8_t> fit_piece(const std::vector<std::uint8_t>& bytes,
                                    const std::vector<Joint>& her_joints, const BodyField& field,
                                    const FitOptions& options, SimulatedMesh& simulated);

}  // namespace kcds::runtime::appearance::refit
