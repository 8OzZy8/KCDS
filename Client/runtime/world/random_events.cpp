#include "random_events.hpp"

#include "../core/client_internal.hpp"
#include "../core/int_variable.hpp"
#include "../core/log.hpp"

#include <Windows.h>

#include <cstddef>

namespace kcds::runtime::world::random_events {
namespace {

// The variable is cheat protected (registered with VF_CHEAT): ICVar Set asks the console first and
// the console refuses. So the number itself is written (int_variable.hpp). The variable is found
// with the console's GetCVar (slot 23) once a second: the game registers it again with each level.
constexpr char kAutoSpawn[] = "wh_pl_RandomEventsAutoSpawnEnabled";
constexpr std::size_t kConsoleGetCVar = 23;
constexpr ULONGLONG kCheckMs = 1000;
ULONGLONG next_check = 0;
bool unknown_logged = false;
bool unreadable_logged = false;

}  // namespace

void keep_off() {
  const ULONGLONG now = GetTickCount64();
  if (now < next_check) {
    return;
  }
  next_check = now + kCheckMs;
  void* console = kcds::game_client::console_slot ? *kcds::game_client::console_slot : nullptr;
  if (!console) {
    return;
  }
  using GetCVar = void*(__fastcall*)(void* console, const char* name);
  auto get = reinterpret_cast<GetCVar>((*static_cast<void***>(console))[kConsoleGetCVar]);
  void* variable = get(console, kAutoSpawn);
  if (!variable) {
    if (!unknown_logged) {
      kcds::game_client::log("RANDOM EVENTS %s unknown", kAutoSpawn);
    }
    unknown_logged = true;
    return;
  }
  int* value = int_variable_value(variable);
  if (!value) {
    if (!unreadable_logged) {
      kcds::game_client::log("RANDOM EVENTS %s is not an int variable this client can write",
                             kAutoSpawn);
    }
    unreadable_logged = true;
    return;
  }
  if (*value == 0) {
    return;
  }
  kcds::game_client::log("RANDOM EVENTS off (%s was %d)", kAutoSpawn, *value);
  *value = 0;
}

}  // namespace kcds::runtime::world::random_events
