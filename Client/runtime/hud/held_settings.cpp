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
  return reinterpret_cast<Fn>((*static_cast<void***>(object))[index]);
}

// Sets a variable as the console would. The console refuses one registered as a cheat (the combat
// cursor mode is), so its number is written then.
void set_value(void* cvar, int value) {
  slot<CVarSetInt>(cvar, kCVarSetInt)(cvar, value);
  if (slot<CVarGetInt>(cvar, kCVarGetInt)(cvar) == value) {
    return;
  }
  if (int* number = int_variable_value(cvar)) {
    *number = value;
  }
}

struct Setting {
  const char* part;
  const char* variable;
  int held_value;
  std::atomic<bool> wanted{false};
  // Whether the variable is held now, and the player's own value to give back (engine thread).
  bool holding = false;
  int player_value = 1;
};
Setting settings[] = {
    {"SpeakerName", "wh_ui_EnableSubtitleSpeakerName", 0},
    {"CombatDirections", "wh_cs_CombatCursorMode", 2},
};

void hold_or_give_back(Setting& setting, void* console, bool hold) {
  void* cvar = slot<GetCVar>(console, kConsoleGetCVar)(console, setting.variable);
  if (!cvar) {
    return;
  }
  const int value = slot<CVarGetInt>(cvar, kCVarGetInt)(cvar);
  if (hold) {
    // The player's value when the hold starts, or what they chose in the settings meanwhile.
    if (!setting.holding || value != setting.held_value) {
      setting.player_value = value;
    }
    if (value != setting.held_value) {
      set_value(cvar, setting.held_value);
    }
    if (!setting.holding) {
      game_client::log("HUD %s held at %d, now %d (the player's setting %d)", setting.part,
                       setting.held_value, slot<CVarGetInt>(cvar, kCVarGetInt)(cvar),
                       setting.player_value);
    }
    setting.holding = true;
    return;
  }
  setting.holding = false;
  if (value != setting.player_value) {
    set_value(cvar, setting.player_value);
  }
  game_client::log("HUD %s given back (%d)", setting.part, setting.player_value);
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
  for (Setting& setting : settings) {
    const bool hold = in_world && setting.wanted.load();
    void* console = game_client::console_slot ? *game_client::console_slot : nullptr;
    if (console && (hold || setting.holding)) {
      hold_or_give_back(setting, console, hold);
    }
  }
}

}  // namespace kcds::runtime::hud::held_settings
