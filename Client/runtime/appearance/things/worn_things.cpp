#include "worn_things.hpp"

#include <algorithm>
#include <cstddef>
#include <future>
#include <map>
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
#include "../shape/worn_shape.hpp"
#include "../skin_binding.hpp"
#include "../worn_bags.hpp"

namespace kcds::runtime::appearance::things {
namespace {

namespace binding = skin_binding;
namespace parts = level::parts;
namespace worn = cut::worn;

using Bytes = std::vector<std::uint8_t>;

// How often a body is looked at for clothes put on since, when it seems to wear the same.
constexpr double kLookSeconds = 2.0;
// A skin nobody wore or wanted for this long is freed.
constexpr double kIdleSeconds = 30.0;
constexpr std::size_t kMostWorking = 2;

// A thing made for one garment.
struct Made {
  std::shared_future<Bytes> work;
  bool done = false;
  std::string path;
  // Null when it could not be made.
  std::shared_ptr<void> skin;
  void* material = nullptr;
  // Somebody wore or wanted it since free_idle.
  bool used = true;
};

// A thing on a body, by the name of its attachment.
struct Put {
  const Made* made = nullptr;
  bool refused = false;
};

struct Body {
  std::vector<std::shared_ptr<const Thing>> things;
  std::int64_t bags = 0;
  std::map<std::string, Put> put;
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
BackgroundJobs<Bytes> writing{"worn thing", kMostWorking};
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
  return thing.bends ? id + "bends" : id;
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

// Mounts and loads what was written.
void take(Made& one) {
  const Bytes bytes = one.work.get();
  one.work = {};
  one.done = true;
  if (bytes.empty()) {
    game_client::log("THING %s: not a part of that skin", one.path.c_str());
    return;
  }
  // Below a folder for clothing, so the shapes of the body reshape it too.
  const std::string file = "kcds_things/" + std::to_string(++mounted_count) + "/clothing/" +
                           one.path.substr(one.path.find_last_of('/') + 1);
  one.path = game_skins::mount(file, bytes);
  one.skin = one.path.empty() ? nullptr : binding::hold_skin(one.path);
  if (!one.skin) {
    game_client::log("THING %s: the game did not load it", file.c_str());
  }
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
  one.path = thing.from;
  Bytes from = game_skins::read(thing.from);
  Bytes on = game_skins::read(cloth);
  one.material = props::entity::load_material(thing.material.substr(0, thing.material.rfind('.')));
  parts::hold(one.material);
  if (!one.material) {
    game_client::log("THING %s was not found", thing.material.c_str());
  }
  one.work = writing.start(
      [thing, from = std::move(from), on = std::move(on)] { return thing_skin(thing, from, on); });
  if (!one.work.valid()) {
    parts::release(one.material);
    made.erase(found);
  }
  return nullptr;
}

bool put_on(void* manager, const std::string& name, const Made& one) {
  void* attachment = binding::own_attachment(manager, name.c_str());
  if (!attachment) {
    return false;
  }
  if (binding::bound_object(attachment)) {
    binding::clear(attachment);
  }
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
  if (binding::named_attachment(manager, name.c_str())) {
    binding::remove(manager, name.c_str());
  }
}

// The game's own path of the garment a thing is worn on, or nothing while the body does not wear
// it.
std::string cloth_for(const Thing& thing, const std::vector<worn::Worn>& skins,
                      std::uint32_t player) {
  for (const worn::Worn& one : skins) {
    if (!one.path.empty() && worn::is_model(one.path, thing.on)) {
      return shape::original_of(cut::original_of(player, one.path));
    }
  }
  return {};
}

void look_at(std::uint32_t player, void* manager, Body& body) {
  const std::vector<worn::Worn> skins = worn::skins(manager);
  body.ready = true;
  std::map<std::string, Put> put;
  for (std::size_t index = 0; index < body.things.size(); ++index) {
    const Thing& thing = *body.things[index];
    const std::string cloth = seen_with(thing, body.bags) ? cloth_for(thing, skins, player) : "";
    if (cloth.empty()) {
      continue;
    }
    const std::string name = worn::kThingPrefix + std::to_string(index);
    const auto before = body.put.find(name);
    const Made* one = made_for(thing, cloth);
    if (!one) {
      body.ready = false;
      // What it had there stays until then.
      if (before != body.put.end()) {
        put.insert(*before);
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
      put.insert(*before);
      continue;
    }
    const bool taken = put_on(manager, name, *one);
    if (!taken) {
      game_client::log("THING %s: the game did not put it on", one->path.c_str());
    }
    put[name] = {one, !taken};
  }
  for (const auto& [name, had] : body.put) {
    if (put.count(name) == 0) {
      take_off(manager, name);
    }
  }
  body.put = std::move(put);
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
    if (one.skin) {
      game_skins::release(one.path);
    }
    parts::release(one.material);
    return true;
  });
}

}  // namespace

void show(std::uint32_t player, void* entity,
          const std::vector<std::shared_ptr<const Thing>>& things, std::int64_t bags, double now) {
  if (!binding::installed() || !entity) {
    return;
  }
  auto found = bodies.find(entity);
  if (found == bodies.end()) {
    if (things.empty()) {
      return;
    }
    found = bodies.try_emplace(entity).first;
  }
  Body& body = found->second;
  body.shown = true;
  void* manager = binding::attachment_manager(entity);
  if (!manager) {
    return;
  }
  const bool changed = body.things != things || body.bags != bags;
  if (!changed && body.ready && now - body.looked_at < kLookSeconds &&
      body.worn == worn::state_of(manager)) {
    return;
  }
  body.things = things;
  body.bags = bags;
  body.looked_at = now;
  look_at(player, manager, body);
  if (body.things.empty()) {
    bodies.erase(found);
  }
}

void keep_shown(double now) {
  // The attachments of a body that is gone went with it.
  std::erase_if(bodies, [](auto& entry) { return !std::exchange(entry.second.shown, false); });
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
    if (one.skin) {
      game_skins::release(one.path);
    }
    parts::release(one.material);
  }
  made.clear();
}

}  // namespace kcds::runtime::appearance::things
