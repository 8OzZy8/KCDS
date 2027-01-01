#include "worn_things.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <future>
#include <iterator>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>

#include "../../core/log.hpp"
#include "../../level/model_parts.hpp"
#include "../../props/prop_entity.hpp"
#include "../background_jobs.hpp"
#include "../cut/worn_cut.hpp"
#include "../cut/worn_skin.hpp"
#include "../game_skins.hpp"
#include "../refit/skin_file.hpp"
#include "../shape/shape_layers.hpp"
#include "../shape/worn_shape.hpp"
#include "../skin_binding.hpp"
#include "../worn_bags.hpp"
#include "hanging.hpp"
#include "thing_selection.hpp"

namespace kcds::runtime::appearance::things {
namespace {

namespace binding = skin_binding;
namespace parts = level::parts;
namespace worn = cut::worn;

using Bytes = std::vector<std::uint8_t>;

struct Written {
  Bytes skin;
  // Where it hangs, if it swings, and the places of the cloth under it.
  Hinge hinge;
  std::vector<Vector3> holds;
};

// How often a body is looked at for clothes put on since, when it seems to wear the same.
constexpr double kLookSeconds = 2.0;
// A skin nobody wore or wanted for this long is freed.
constexpr double kIdleSeconds = 30.0;
constexpr std::size_t kMostWorking = 2;
// Shapes that swing things on one body at a time, beside those that reshape it (worn::kMostShapes).
constexpr std::size_t kMostSwinging = 24;
// Reserve headroom for the game's own facial and morph shapes on the skeleton.
constexpr std::size_t kEngineShapeHeadroom = 16;

// A thing made for one garment.
struct Made {
  std::shared_future<Written> work;
  bool done = false;
  std::string source;
  // Only a mounted pack has a path to release.
  std::string path;
  shape::ClothUnder cloth;
  // Null when it could not be made.
  std::shared_ptr<void> skin;
  void* material = nullptr;
  Hinge hinge;
  // Somebody wore or wanted it since free_idle.
  bool used = true;
};

// A thing on a body, by the name of its attachment.
struct Put {
  const Made* made = nullptr;
  bool refused = false;
  bool pending = false;
};

// Things on a body that swing as one.
struct Swinging {
  std::shared_ptr<const Thing> thing;
  Hinge hinge;
  std::vector<std::string> names;
  Pendulum pendulum;
};

struct Body {
  std::uint32_t entity_id = 0;
  void* manager = nullptr;
  Selection selection;
  std::map<std::string, Put> put;
  std::vector<Swinging> swinging;
  double swung_at = 0.0;
  // They hang as they were made.
  bool still = true;
  // worn::state_of() when it was looked at.
  std::uint64_t worn = 0;
  double looked_at = -1.0;
  // Nothing it should wear is still being made.
  bool ready = false;
  bool shown = true;
};

std::unordered_map<void*, Body> bodies;
// By all that tells one from another. The addresses stay.
std::unordered_map<std::string, Made> made;
BackgroundJobs<Written> writing{"worn thing", kMostWorking};
unsigned mounted_count = 0;
double freed_at = 0.0;

std::string id_of(const Thing& thing, const std::string& cloth) {
  std::string id = thing.from + "|" + thing.material + "|" + cloth + "|";
  const auto add = [&](float number) { id += std::to_string(number) + ","; };
  for (const std::uint32_t vertex : thing.vertices) {
    id += std::to_string(vertex) + ",";
  }
  for (std::size_t axis = 0; axis < 3; ++axis) {
    add(thing.turn[axis]);
    if (thing.at) {
      add((*thing.at)[axis]);
    }
  }
  add(thing.scale);
  if (thing.held) {
    id += "held ";
    for (const float place : *thing.held) {
      add(place);
    }
  }
  if (thing.bends) {
    id += "bends ";
  }
  if (thing.swings) {
    id += "swings ";
    for (const float place : thing.swings->from) {
      add(place);
    }
    add(thing.swings->length);
    add(thing.swings->angle);
  }
  return id;
}

bool seen_with(const Thing& thing, std::int64_t bags) {
  switch (thing.shown) {
    case Shown::WithPouch:
      return worn_bags::pouch_shown(bags);
    case Shown::WithBag:
      return worn_bags::bag_shown(bags);
    default:
      return true;
  }
}

void release_mount(Made& one) {
  if (!one.path.empty()) {
    shape::lay_on(one.path, {});
    game_skins::release(one.path);
    one.path.clear();
  }
  one.cloth = {};
}

// Mounts and loads what was written.
void take(Made& one) {
  Written result = one.work.get();
  one.work = {};
  one.done = true;
  const std::string source = std::move(one.source);
  if (result.skin.empty()) {
    release_mount(one);
    game_client::log("THING %s: not a part of that skin", source.c_str());
    return;
  }
  one.hinge = std::move(result.hinge);
  one.cloth.holds = std::move(result.holds);
  // Below a folder for clothing, so the shapes of the body reshape it too.
  const std::string file =
      "kcds_things/" + std::to_string(++mounted_count) + "/clothing/" + shape::model_name(source);
  one.path = game_skins::mount(file, result.skin);
  one.skin = one.path.empty() ? nullptr : binding::hold_skin(one.path);
  if (!one.skin) {
    release_mount(one);
    game_client::log("THING %s: the game did not load it", file.c_str());
    return;
  }
  shape::lay_on(one.path, std::move(one.cloth));
  one.cloth = {};
}

Written written(const Thing& thing, const Bytes& from, const Bytes& on, const Bytes& as_made) {
  Written out{thing_skin(thing, from, on, as_made), {}, {}};
  refit::SkinFile cloth;
  refit::SkinFile unfitted;
  if (!refit::read_skin(as_made, unfitted)) {
    unfitted = {};
  }
  if (thing.swings && refit::read_skin(on, cloth)) {
    out.hinge = hinge_on(*thing.swings, thing.held.value_or(thing.swings->from), cloth, unfitted);
    out.holds = cloth_under(*thing.swings, cloth, unfitted);
  }
  return out;
}

// The thing for the garment whose own skin is at `cloth`, or null while it is made.
Made* made_for(const Thing& thing, const std::string& cloth) {
  const auto [found, first] = made.try_emplace(id_of(thing, cloth));
  Made& one = found->second;
  one.used = true;
  if (!first) {
    return one.done ? &one : nullptr;
  }
  if (writing.busy() || !game_skins::room()) {
    made.erase(found);
    return nullptr;
  }
  one.source = thing.from;
  Bytes from = game_skins::read(thing.from);
  auto on_bytes = std::make_shared<const Bytes>(game_skins::read(cloth));
  if (from.empty() || on_bytes->empty()) {
    one.done = true;
    one.cloth = {};
    return &one;
  }
  // A garment fitted to another body lies beside the one it was made from.
  const std::string plain = cloth.substr(0, cloth.find_last_of('/') + 1) + shape::model_name(cloth);
  Bytes unfitted = plain == cloth ? Bytes() : game_skins::read(plain);
  one.material = props::entity::load_material(thing.material.substr(0, thing.material.rfind('.')));
  parts::hold(one.material);
  if (!one.material) {
    game_client::log("THING %s was not found", thing.material.c_str());
  }
  one.cloth = {cloth, on_bytes, {}};
  one.work = writing.start(
      [thing, from = std::move(from), on = std::move(on_bytes), unfitted = std::move(unfitted)] {
        return written(thing, from, *on, unfitted);
      });
  if (!one.work.valid()) {
    one.cloth = {};
    parts::release(one.material);
    made.erase(found);
  }
  return nullptr;
}

bool put_on(void* manager, const std::string& name, const Made& one) {
  void* attachment = binding::own_attachment(manager, name.c_str());
  if (!attachment || binding::leaving(attachment)) {
    return false;
  }
  if (binding::bound_object(attachment)) {
    binding::clear(attachment);
  }
  worn::blend_shapes_of(manager, attachment, one.skin.get());
  void* object =
      binding::bind(attachment, one.skin.get()) ? binding::bound_object(attachment) : nullptr;
  if (!object) {
    binding::remove(manager, name.c_str());
    return false;
  }
  for (int lod = 0; one.material && lod < binding::kLods; ++lod) {
    binding::replace_material(object, lod, one.material);
  }
  return true;
}

void take_off(void* manager, const std::string& name) {
  if (void* attachment = binding::named_attachment(manager, name.c_str())) {
    worn::forget_attachment(manager, attachment);
    binding::remove(manager, name.c_str());
  }
}

void take_off_all(void* manager, const Body& body) {
  if (manager && manager == body.manager) {
    for (const auto& [name, put] : body.put) {
      take_off(manager, name);
    }
  }
}

void clear_swing_weights(void* manager, const std::string& name) {
  void* attachment = binding::named_attachment(manager, name.c_str());
  if (!attachment || !binding::bound_object(attachment) || binding::leaving(attachment)) {
    return;
  }
  for (std::size_t number = 0; number < kSwingShapes; ++number) {
    worn::set_weight(attachment, kSwingNames[number], 0.0f);
  }
}

// The game's own path of the garment a thing is worn on, or nothing while the body does not wear
// it.
std::string cloth_for(const Thing& thing, const std::vector<worn::Worn>& skins,
                      std::uint32_t player) {
  for (const worn::Worn& one : skins) {
    if (!one.thing && !one.path.empty() && worn::is_model(one.path, thing.on)) {
      return shape::original_of(cut::original_of(player, one.path));
    }
  }
  return {};
}

bool same_hinge(const Hinge& a, const Hinge& b) {
  return a.joint == b.joint && a.place == b.place && a.out == b.out && a.side == b.side &&
         a.down == b.down;
}

// Which of its things swing together. Those that did go on.
void find_swinging(Body& body) {
  std::vector<Swinging> found;
  const Selection& selection = body.selection;
  for (std::size_t index = 0; index < selection.things.size(); ++index) {
    const auto& thing = selection.things[index];
    const auto put = body.put.find(worn::kThingPrefix + std::to_string(index));
    if (!thing->swings || put == body.put.end() || put->second.refused || put->second.pending ||
        !put->second.made || put->second.made->hinge.joint.empty()) {
      continue;
    }
    const auto with = [&](const Swinging& one) {
      return one.thing->on == thing->on && *one.thing->swings == *thing->swings &&
             one.thing->held == thing->held && same_hinge(one.hinge, put->second.made->hinge);
    };
    auto group = std::find_if(found.begin(), found.end(), with);
    if (group == found.end()) {
      const auto before = std::find_if(body.swinging.begin(), body.swinging.end(), with);
      const Pendulum pendulum = before == body.swinging.end() ? Pendulum() : before->pendulum;
      found.push_back({thing, put->second.made->hinge, {}, pendulum});
      group = std::prev(found.end());
    }
    group->names.push_back(put->first);
  }
  body.swinging = std::move(found);
}

void swing(void* entity, void* manager, Body& body, bool close_by, double now) {
  const double seconds = now - std::exchange(body.swung_at, now);
  if (body.swinging.empty()) {
    return;
  }
  if (!close_by) {
    for (Swinging& one : body.swinging) {
      one.pendulum.reset();
    }
    if (body.still) {
      return;
    }
  }
  body.still = !close_by;
  // The engine has a place for as many shapes in use as the body has joints.
  const auto joints = std::size_t(std::max(props::entity::joint_count(entity), 0));
  const std::size_t reserved = worn::kMostShapes + kEngineShapeHeadroom;
  const std::size_t room =
      joints > reserved ? std::min(kMostSwinging, joints - reserved) : std::size_t(0);
  std::map<std::string, std::optional<JointPose>> poses;
  const auto pose_of = [&](const std::string& joint) {
    const auto [known, first] = poses.try_emplace(joint);
    JointPose pose;
    if (first &&
        props::entity::joint_pose(entity, joint.c_str(), pose.place.data(), pose.turn.data())) {
      known->second = pose;
    }
    return known->second;
  };
  std::size_t in_use = 0;
  for (Swinging& one : body.swinging) {
    SwingWeights weights{};
    if (close_by) {
      weights = one.pendulum.step(*one.thing->swings, one.hinge, pose_of, seconds);
    }
    for (const std::string& name : one.names) {
      void* attachment = binding::named_attachment(manager, name.c_str());
      if (!attachment || !binding::bound_object(attachment) || binding::leaving(attachment)) {
        continue;
      }
      for (std::size_t number = 0; number < kSwingShapes; ++number) {
        const float raw = weights[number];
        const float clamped = std::isfinite(raw) ? std::clamp(raw, 0.0f, 1.0f) : 0.0f;
        const bool fits = clamped <= 0.0f || ++in_use <= room;
        worn::set_weight(attachment, kSwingNames[number], fits ? clamped : 0.0f);
      }
    }
  }
}

void look_at(std::uint32_t player, void* manager, Body& body) {
  const std::vector<worn::Worn> skins = worn::skins(manager);
  body.ready = true;
  std::map<std::string, Put> put;
  const Selection& selection = body.selection;
  for (std::size_t index = 0; index < selection.things.size(); ++index) {
    const Thing& thing = *selection.things[index];
    const std::string cloth =
        seen_with(thing, selection.bags) ? cloth_for(thing, skins, player) : "";
    if (cloth.empty()) {
      continue;
    }
    const std::string name = worn::kThingPrefix + std::to_string(index);
    const auto before = body.put.find(name);
    const Made* one = made_for(thing, cloth);
    if (!one) {
      body.ready = false;
      // What it had there stays until then, with any previous swing weights cleared so they
      // cannot freeze unaccounted across a pending replacement.
      if (before != body.put.end()) {
        clear_swing_weights(manager, name);
        Put kept = before->second;
        kept.pending = true;
        put.emplace(name, kept);
      }
      continue;
    }
    if (!one->skin) {
      continue;
    }
    const bool same = before != body.put.end() && before->second.made == one;
    void* attachment = binding::named_attachment(manager, name.c_str());
    const bool on = attachment && binding::bound_object(attachment);
    if (same && (on || before->second.refused)) {
      Put kept = before->second;
      kept.pending = false;
      put.emplace(name, kept);
      continue;
    }
    const bool taken = put_on(manager, name, *one);
    if (!taken) {
      game_client::log("THING %s: the game did not put it on", one->path.c_str());
    }
    put[name] = {one, !taken, false};
  }
  for (const auto& [name, had] : body.put) {
    if (put.count(name) == 0) {
      take_off(manager, name);
    }
  }
  body.put = std::move(put);
  find_swinging(body);
  body.worn = worn::state_of(manager);
}

// Frees the skins nobody wore or wanted since the last time.
void free_idle(double now) {
  if (now - freed_at < kIdleSeconds) {
    return;
  }
  freed_at = now;
  std::map<const Made*, bool> on;
  for (const auto& [entity, body] : bodies) {
    for (const auto& [name, put] : body.put) {
      on[put.made] = true;
    }
  }
  std::erase_if(made, [&](auto& entry) {
    Made& one = entry.second;
    if (!one.done || std::exchange(one.used, false) || on.count(&one) != 0) {
      return false;
    }
    release_mount(one);
    parts::release(one.material);
    return true;
  });
}

}  // namespace

void show(std::uint32_t player, void* entity,
          const std::vector<std::shared_ptr<const Thing>>& things, std::int64_t bags, bool close_by,
          double now, bool remote) {
  if (!binding::installed() || !entity) {
    return;
  }
  if (things.empty()) {
    if (const auto found = bodies.find(entity); found != bodies.end()) {
      take_off_all(binding::attachment_manager(entity), found->second);
      bodies.erase(found);
    }
    return;
  }
  void* manager = binding::attachment_manager(entity);
  if (!manager) {
    return;
  }
  Body& body = bodies[entity];
  const auto id = props::entity::id_of(entity);
  if (body.entity_id != id || body.manager != manager) {
    body = Body{};
    body.entity_id = id;
    body.manager = manager;
  }
  body.shown = true;
  const bool changed = body.selection.update(things, bags, now, remote);
  if (!changed && body.ready && now - body.looked_at < kLookSeconds &&
      body.worn == worn::state_of(manager)) {
    swing(entity, manager, body, close_by, now);
    return;
  }
  body.looked_at = now;
  look_at(player, manager, body);
  swing(entity, manager, body, close_by, now);
}

void keep_shown(double now) {
  std::erase_if(bodies, [](auto& entry) {
    Body& body = entry.second;
    if (std::exchange(body.shown, false)) {
      return false;
    }
    // A body may have left view or been destroyed. Only touch a live entity still wearing them.
    void* entity = props::entity::by_id(body.entity_id);
    if (entity && entity == entry.first) {
      take_off_all(binding::attachment_manager(entity), body);
    }
    return true;
  });
  writing.free_done();
  if (game_skins::room()) {
    const auto ready = std::find_if(made.begin(), made.end(), [](const auto& entry) {
      return entry.second.work.valid() && is_done(entry.second.work);
    });
    if (ready != made.end()) {
      take(ready->second);
    }
  }
  free_idle(now);
}

void reset() {
  bodies.clear();
  for (auto& [id, one] : made) {
    release_mount(one);
    parts::release(one.material);
  }
  made.clear();
}

}  // namespace kcds::runtime::appearance::things
