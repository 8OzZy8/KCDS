// Winsock before Windows.h (see client_internal.hpp).
#include "../core/client_internal.hpp"

#include "held_settings.hpp"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <iterator>

#include "../core/int_variable.hpp"
#include "../core/log.hpp"

namespace kcds::runtime::hud::held_settings {
namespace {

constexpr std::size_t kConsoleGetCVar = 23;
constexpr std::size_t kCVarGetInt = 2;
constexpr std::size_t kCVarSetInt = 7;
using GetCVar = void*(__fastcall*)(void* console, const char* name);
using CVarGetInt = int(__fastcall*)(void* cvar);
using CVarSetInt = void(__fastcall*)(void* cvar, int value);

template <class Fn>
Fn slot(void* object, std::size_t index) {
  if (!object) {
    return nullptr;
  }
  void* const* table = *static_cast<void* const* const*>(object);
  if (!table || !table[index]) {
    return nullptr;
  }
  return reinterpret_cast<Fn>(table[index]);
}

// Sets a variable as the console would. Only cheat variables flagged for direct writes (the combat
// cursor mode) fall back to writing their int storage when the console refuses Set; settings whose
// change callback matters (SpeakerName) keep using Set. Returns true once confirmed by read-back.
bool set_value(void* cvar, int value, bool allow_direct_write) {
  auto get_int = slot<CVarGetInt>(cvar, kCVarGetInt);
  if (!get_int) {
    return false;
  }
  if (auto set_int = slot<CVarSetInt>(cvar, kCVarSetInt)) {
    set_int(cvar, value);
    if (get_int(cvar) == value) {
      return true;
    }
  }
  if (!allow_direct_write) {
    return false;
  }
  if (int* number = int_variable_value(cvar)) {
    *number = value;
    return get_int(cvar) == value;
  }
  return false;
}

struct Setting {
  const char* part;
  const char* variable;
  int held_value;
  bool allow_direct_write;
  std::atomic<bool> wanted{false};
  // Whether the variable is held now, and the player's own value to give back (engine thread).
  bool holding = false;
  int player_value = 1;
  // Latched once on failure so unwritable variables are not retried at frame rate.
  bool write_failed = false;
  bool release_failed = false;
};
Setting settings[] = {
    {"SpeakerName", "wh_ui_EnableSubtitleSpeakerName", 0, false},
    {"CombatDirections", "wh_cs_CombatCursorMode", 2, true},
};

void hold_setting(Setting& setting, void* console) {
  auto get_cvar = slot<GetCVar>(console, kConsoleGetCVar);
  void* cvar = get_cvar ? get_cvar(console, setting.variable) : nullptr;
  if (!cvar) {
    return;
  }
  auto get_int = slot<CVarGetInt>(cvar, kCVarGetInt);
  if (!get_int) {
    return;
  }
  const int value = get_int(cvar);
  if (value == setting.held_value) {
    if (!setting.holding) {
      setting.player_value = value;
      setting.holding = true;
      setting.write_failed = false;
      setting.release_failed = false;
      game_client::log("HUD %s held at %d, now %d (the player's setting %d)", setting.part,
                       setting.held_value, value, setting.player_value);
    }
    return;
  }
  // The player's value when the hold starts, or what they chose in the settings meanwhile.
  setting.player_value = value;
  if (setting.write_failed) {
    return;
  }
  if (set_value(cvar, setting.held_value, setting.allow_direct_write)) {
    const bool first = !setting.holding;
    setting.holding = true;
    setting.write_failed = false;
    setting.release_failed = false;
    if (first) {
      game_client::log("HUD %s held at %d, now %d (the player's setting %d)", setting.part,
                       setting.held_value, get_int(cvar), setting.player_value);
    }
    return;
  }
  setting.holding = false;
  setting.write_failed = true;
  game_client::log("HUD %s could not set %s to %d (still %d)", setting.part, setting.variable,
                   setting.held_value, get_int(cvar));
}

void release_setting(Setting& setting, void* console) {
  if (!setting.holding) {
    setting.write_failed = false;
    setting.release_failed = false;
    return;
  }
  auto get_cvar = console ? slot<GetCVar>(console, kConsoleGetCVar) : nullptr;
  void* cvar = get_cvar ? get_cvar(console, setting.variable) : nullptr;
  if (!cvar) {
    return;
  }
  auto get_int = slot<CVarGetInt>(cvar, kCVarGetInt);
  if (!get_int) {
    return;
  }
  const int value = get_int(cvar);
  // Restore only when the variable still equals the forced value, preserving newer player choices
  // (matching animation/feet_lock_holds.hpp).
  if (value != setting.held_value) {
    setting.holding = false;
    setting.write_failed = false;
    setting.release_failed = false;
    game_client::log("HUD %s released (now %d, keeping current setting)", setting.part, value);
    return;
  }
  if (setting.player_value == setting.held_value) {
    setting.holding = false;
    setting.write_failed = false;
    setting.release_failed = false;
    game_client::log("HUD %s given back (%d)", setting.part, setting.player_value);
    return;
  }
  if (setting.release_failed) {
    return;
  }
  if (set_value(cvar, setting.player_value, setting.allow_direct_write)) {
    setting.holding = false;
    setting.write_failed = false;
    setting.release_failed = false;
    game_client::log("HUD %s given back (%d)", setting.part, setting.player_value);
    return;
  }
  setting.release_failed = true;
  game_client::log("HUD %s could not restore %s to %d (still %d)", setting.part, setting.variable,
                   setting.player_value, get_int(cvar));
}

}  // namespace

bool is_setting(const std::string& part) {
  return std::any_of(std::begin(settings), std::end(settings),
                     [&](const Setting& setting) { return part == setting.part; });
}

void set_hidden(const std::set<std::string>& parts) {
  for (Setting& setting : settings) {
    setting.wanted.store(parts.count(setting.part) != 0);
  }
}

void frame(bool in_world) {
  void* console = game_client::console_slot ? *game_client::console_slot : nullptr;
  for (Setting& setting : settings) {
    const bool hold = in_world && setting.wanted.load();
    if (!hold && !setting.holding) {
      setting.write_failed = false;
      setting.release_failed = false;
      continue;
    }
    if (!console) {
      continue;
    }
    if (hold) {
      hold_setting(setting, console);
    } else {
      release_setting(setting, console);
    }
  }
}

void release_all() {
  void* console = game_client::console_slot ? *game_client::console_slot : nullptr;
  for (Setting& setting : settings) {
    setting.write_failed = false;
    setting.release_failed = false;
    if (setting.holding) {
      release_setting(setting, console);
    }
  }
}

}  // namespace kcds::runtime::hud::held_settings
