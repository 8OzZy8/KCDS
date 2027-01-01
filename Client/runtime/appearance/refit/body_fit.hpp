// A man's piece fitted to a woman's body with math: the piece changes, not her body or skeleton.
//
// The engine draws a worn piece with the rest pose of the body's own skeleton: a joint that stands
// as it does at rest moves nothing, and the bind pose kept in the piece is not used. A man's piece
// on a woman therefore keeps his shoulders, sleeves and collar where they were on him, although her
// joints lie elsewhere. carry() gives for each joint of the piece the way from its place on him to
// its place on her (her bind times the inverse of the piece's bind). That fits her bone
// lengths but keeps the man's volume: a gambeson stood a few centimetres off her waist and her
// chest pushed through it.
//
// BodyField measures the difference of the two bodies. The male body, carried onto her skeleton the
// same way, is moved along each vertex's normal onto her body (the nearest of her vertices in a
// thin tube around the normal); the moves are smoothed over neighbours. fit() carries each vertex
// of a piece onto her skeleton, then moves it by the mean move of the nearest carried male body
// vertices, fading out away from the body. The result is where the vertex lies on her at rest, the
// space the engine reads it in. Every piece takes the same field, so layers (a gambeson under a
// brigandine) keep their order.
//
// Not everything goes with its joints. The joints of simulated cloth, straps and pouches are none
// of hers: what hangs on them goes as the body's surface beside it goes, and joins what her joints
// hold without a step. A foot is too small and its toes too uneven for the surface: a shoe goes
// with the size of the whole foot. A hood or a collar lying on the shoulders goes with them too,
// not with the joints of the spine inside. A helmet or a cap is nearly rigid, so what her head
// holds goes with the size of the whole head, and the mail below it as a collar does. Her neck is
// shorter and thinner than his and her joints there lie farther apart: what goes round it takes its
// size, so that a collar leaves as much of it bare as on him. Round her slimmer trunk and arms a
// coat that stood off as many centimetres as on him would look wide, so it stands off by their
// size, and what is loose is drawn in as a woman's cut is: close at the waist, wider over the
// hips and as wide as it was from the upper thighs down, where the legs need the room.
// Last, what came to lie inside her skin or barely off it is brought out, layers in the order they
// had on him.
#pragma once

#include <array>
#include <cstddef>
#include <unordered_map>
#include <vector>

#include "skin_file.hpp"

namespace kcds::runtime::appearance::refit {

// For each joint of a piece the transform that carries its bind pose onto hers, and whether she has
// it; one she lacks takes its nearest ancestor's transform.
struct Carried {
  std::vector<Matrix34> moves;
  std::vector<bool> hers;
};
Carried carry(const std::vector<Joint>& piece_joints, const std::vector<Joint>& her_joints);

// Fingers lie so close that the skin or cloth nearest to a point is often the next one's, so each
// vertex knows its own: 1 to 5 on the left hand, 6 to 10 on the right. `hand`: the share of its
// weights on the joints of a hand. `foot`: the same for a foot, the left one (0) or the right (1).
// `head`: the same for the head and what hangs on it, as a visor does. `arm`: the same for the
// left arm (0) and the right one from the shoulder's joint on, the hand too. `leg`: the same for a
// leg from the hip's joint on.
// `sheath`: the same for the joint of a scabbard.
constexpr int kNoFinger = 0;
struct Hold {
  int finger = kNoFinger;
  float hand = 0.0f;
  int side = 0;
  float foot = 0.0f;
  float head = 0.0f;
  std::array<float, 2> arm{};
  std::array<float, 2> leg{};
  float sheath = 0.0f;
};
std::vector<Hold> holds_of(const SkinFile& skin);

// Whether each joint is the head or hangs on it.
std::vector<bool> joints_of_head(const std::vector<Joint>& joints);

// From 0 at `none` to 1 at `whole`, even at both ends; a step at `whole` when the two are one.
float fading(float at, float none, float whole);

// How much of what stood off his outline is kept off hers, by their sizes: the share hers has of
// his, at most all of it, and all of it where his has no size.
float size_share(float his_size, float her_size);

struct FieldSettings {
  // The tube around a male body normal in which her body is looked for, and how far along it.
  float tube_radius = 0.03f;
  float reach = 0.15f;
  // Smoothing: neighbours within this distance, this many rounds.
  float smooth_radius = 0.04f;
  int smooth_rounds = 3;
  // A piece vertex takes the mean of this many nearest body vertices, and no move at all from
  // this far off the body.
  std::size_t nearest = 8;
  float fade = 0.25f;
  // What lies on the body goes with its surface up to this far off it, and with its own joints from
  // the second distance on.
  float lying = 0.04f;
  float hanging = 0.12f;
  // How far off her what lay on him comes to lie at least: `least` for cloth that lay `sunk` inside
  // his skin, growing evenly to `clearance` for cloth that lay as far off him. Cloth lies inside
  // the skin where the game hides the body under it, which it does only on those the piece is made
  // for.
  float clearance = 0.01f;
  float least = 0.006f;
  float sunk = 0.03f;
  // The least a glove keeps off her hand.
  float glove = 0.001f;
  // Up to this far off, a hood or a collar keeps off her what it kept off him: clothes are under
  // it.
  float over = 0.04f;
  // And this much more, as the clothes under it do not go quite the way it goes.
  float apart = 0.004f;
  // Cloth that stood farther off him than `close` keeps this share of what is over it: 1 leaves the
  // cut as loose as it was. A skirt keeps more and more of it from the waist down and all of it
  // over the thighs. It never lets a layer pass another one.
  float close = 0.015f;
  float loose = 1.0f;
  // `close` of hose: they stay nearer to the leg, clear of the skirts drawn in over them.
  float hose_close = 0.005f;
  // Nothing comes nearer to her than it was to him by more than this.
  float most_in = 0.04f;
};

// How a piece is worn: a hood, a collar or a helmet goes with the surface it lies on, stays over
// other clothes and takes the size of the head in it, a shoe with the size of the foot in it. Hose
// and the shaft of a boot go round each leg for itself, other clothes round both. A
// glove is brought out of her hand on the side it lay on.
enum class Worn { Clothes, Hood, Shoe, Hose, Glove };

class BodyField {
 public:
  // The field from the male body (positions, normals and bone map of the game's male body skin)
  // to her body (in her bind space; its normals keep clothes out of it) on her skeleton. False when
  // the male body has no normals or no vertex of it found her body.
  bool build(const SkinFile& male_body, const std::vector<Joint>& her_joints,
             const SkinFile& her_body, const FieldSettings& settings = {});

  // Their heads, skins of their own (in the same space as the bodies). False when one is no head.
  bool add_heads(const SkinFile& his_head, const SkinFile& her_head);

  // The move at a point of her space (zero far from the body), for cloth of the given finger.
  std::array<float, 3> move_at(const std::array<float, 3>& point, int finger = kNoFinger) const;

  // How the body's surface nearest to a point of his space goes with her joints, and how far off
  // the point is. Even: it is a mean over a patch that widens with the distance.
  std::array<float, 3> surface_move_at(const std::array<float, 3>& point, float& distance) const;

  // How far a point lies out of his skin or hers (inside is negative), with the skin's normal
  // there; false far from it.
  bool off_him(const std::array<float, 3>& point, int finger, float& off,
               std::array<float, 3>& normal) const;
  bool off_her(const std::array<float, 3>& point, int finger, float& off,
               std::array<float, 3>& normal) const;

  // Where a point beside his foot lies beside hers: his foot stretched to the size of hers, so that
  // a shoe keeps its shape and the room before the toes. False when a body has no such foot.
  bool on_her_foot(const std::array<float, 3>& point, int side, std::array<float, 3>& place) const;

  // Where a point at his head lies at hers: his head stretched to the size of hers, the skull and
  // the face with the ears each for itself, as her skull is narrower than his and her ears are not.
  // His eyes come to the height of hers, so that she looks out of the holes of a helmet.
  // False without heads.
  bool on_her_head(const std::array<float, 3>& point, std::array<float, 3>& place) const;

  // Where a point at his neck lies at hers: about the neck's narrowest place, by the size of the
  // two there; further down on the chest by no size. `share`: how much a point there goes with the
  // neck, 1 round it down to 0 on the shoulders. What is worn over clothes stands off the neck all
  // round and goes with it as far as it does. False without heads or away from the neck.
  bool on_her_neck(const std::array<float, 3>& point, bool over_clothes,
                   std::array<float, 3>& place, float& share) const;

  // Takes what lay at `point` round his trunk, an arm or a leg and lies at `place` round hers in,
  // until it stands off her as far as it did off him in the size of the two and in the cut she is
  // to have (FieldSettings::loose). Never outwards. `hold`: what it is held by. Hose and shoes go
  // round each leg for themselves. Round the trunk it acts from the chest down to the middle of the
  // thighs, both legs being one there as they are for a skirt, and fades to the shoulders and the
  // calves; on an arm it acts from the shoulder to the wrist, on a leg from the thigh to the ankle.
  void take_in(const std::array<float, 3>& point, const Hold& hold, Worn worn,
               std::array<float, 3>& place) const;

  // How far off her a skirt comes to stand at a point of his space that stood `off` him.
  float skirt_off(const std::array<float, 3>& point, float off) const;

  // As off_him() and off_her(), for the skin of the heads.
  bool off_his_head(const std::array<float, 3>& point, float& off,
                    std::array<float, 3>& normal) const;
  bool off_her_head(const std::array<float, 3>& point, float& off,
                    std::array<float, 3>& normal) const;

  bool has_heads() const {
    return his_head_box_.found && her_head_box_.found;
  }

  const FieldSettings& settings() const {
    return settings_;
  }

  std::size_t size() const {
    return points_.size();
  }

 private:
  struct Cell {
    int x = 0;
    int y = 0;
    int z = 0;
    bool operator==(const Cell& other) const {
      return x == other.x && y == other.y && z == other.z;
    }
  };
  struct CellHash {
    std::size_t operator()(const Cell& cell) const;
  };

  // A body's vertices and normals, looked up by place.
  struct Skin {
    std::vector<std::array<float, 3>> points;
    std::vector<std::array<float, 3>> normals;
    std::vector<Hold> holds;
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> grid;

    void take(const SkinFile& body);
    bool off(const std::array<float, 3>& point, int finger, float& distance,
             std::array<float, 3>& normal) const;
  };

  // The box round a foot: its sides below the ankle, the sole and the ankle's height.
  struct Foot {
    std::array<float, 3> low;
    std::array<float, 3> high;
    bool found = false;
  };
  static Foot foot_of(const Skin& body, const std::vector<Joint>& joints, int side);

  // How far a head reaches sideways and to its front and back, its height and that of its eyes.
  struct Head {
    struct Outline {
      std::array<float, 2> low;
      std::array<float, 2> high;
    };
    float bottom = 0.0f;
    float top = 0.0f;
    float eyes = 0.0f;
    Outline face;
    Outline skull;
    bool found = false;

    bool has_eyes() const {
      return eyes > bottom && eyes < top;
    }
  };
  static Head head_of(const Skin& head);

  // The narrowest place of a neck: its middle, and how far off that its skin is.
  struct Neck {
    std::array<float, 3> middle{};
    float radius = 0.0f;
    bool found = false;
  };
  static Neck neck_of(const Skin& body, const Skin& head, const std::vector<Joint>& joints);

  // The outline of a trunk, an arm or a leg as cloth stretched round it has it, without hollows: at
  // even steps along a line through it the middle and how far off it the outline lies in each
  // direction round the line.
  struct Outline {
    static constexpr std::size_t kSides = 24;
    struct Ring {
      std::array<float, 2> middle{};
      std::array<float, kSides> radii{};
    };
    // A point as seen from the line: how far to its two sides and along it.
    std::array<float, 3> start{};
    std::array<std::array<float, 3>, 3> ways{};
    std::vector<Ring> rings;

    static Outline of(const std::vector<std::array<float, 3>>& skin,
                      const std::array<float, 3>& start, const std::array<float, 3>& end);
    std::array<float, 3> seen(const std::array<float, 3>& point) const;
    Ring at(float along) const;
    static float radius(const Ring& ring, float x, float y);
    static float size(const Ring& ring);
  };
  // The trunk with both legs, the left arm, the right one, the left leg and the right one. Empty
  // where the body has none.
  static constexpr std::size_t kParts = 5;
  // FieldSettings::close and ::loose at one place.
  struct Cut {
    float close = 0.0f;
    float loose = 1.0f;
  };
  static std::array<Outline, kParts> outlines_of(const Skin& body,
                                                 const std::vector<Joint>& joints);
  void take_in(std::size_t part, const std::array<float, 3>& point, float share, const Cut& cut,
               std::array<float, 3>& place) const;
  // What stood `off` him where the two outlines have these sizes, on her.
  float drawn_in(float off, const Cut& cut, float his_size, float her_size) const;
  // The cut of a skirt `along` his trunk.
  Cut skirt_cut(float along) const;

  Cell cell_of(const std::array<float, 3>& point) const;

  FieldSettings settings_;
  float cell_size_ = 0.05f;
  std::vector<std::array<float, 3>> points_;
  std::vector<std::array<float, 3>> moves_;
  std::unordered_map<Cell, std::vector<std::size_t>, CellHash> grid_;
  Skin his_;
  Skin hers_;
  std::array<Foot, 2> his_feet_;
  std::array<Foot, 2> her_feet_;
  Skin his_head_;
  Skin her_head_;
  Head his_head_box_;
  Head her_head_box_;
  std::vector<Joint> his_joints_;
  std::vector<Joint> her_joints_;
  Neck his_neck_;
  Neck her_neck_;
  std::array<Outline, kParts> his_outlines_;
  std::array<Outline, kParts> her_outlines_;
  // How far along each of his clothes begin to go with it, do so whole, and no more.
  struct Reach {
    float begins = 0.0f;
    float whole = 0.0f;
    float whole_to = 0.0f;
    float ends = 0.0f;

    float share(float along) const;
  };
  std::array<Reach, kParts> reaches_;
  // How far along his trunk a skirt is as loose as it was, and from where on drawn in whole.
  float skirt_loose_ = 0.0f;
  float waist_ = 0.0f;
  // The way each of his vertices goes with her joints, and the same thinned out.
  std::vector<std::array<float, 3>> carried_;
  std::vector<std::array<float, 3>> patch_points_;
  std::vector<std::array<float, 3>> patch_moves_;
};

// The piece's positions on her body at rest: `piece` read from its .skin, `carried` from carry()
// for its joints. Vertices set aside in full in `fixed` stay put and do not guide nearby cloth.
// Empty when the piece has no mesh.
std::vector<float> fit(const SkinFile& piece, const Carried& carried, const BodyField& field,
                       Worn worn = Worn::Clothes, const std::vector<float>& fixed = {});

// Brings the vertices that were moved after fit() out of her skin as it does, those with a share.
void keep_off_skin(const SkinFile& piece, const std::vector<float>& shares, const BodyField& field,
                   std::vector<float>& places);

}  // namespace kcds::runtime::appearance::refit
