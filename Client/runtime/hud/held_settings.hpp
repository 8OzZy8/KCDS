// HUD parts that are settings of the game, not clips of its HUD movie, held while a resource
// hides them:
//
//   SpeakerName       the speaker's name before the subtitles ("Speaker name",
//                     wh_ui_EnableSubtitleSpeakerName), held at 0
//   CombatDirections  the directions of the melee star and the signs of a perfect block and a
//                     riposte (wh_cs_CombatCursorMode), held at 2, the game's own hardcore mode
//
// A setting is set as the console sets it (IConsole::GetCVar, slot 23; ICVar GetIVal slot 2,
// Set(int) slot 7); only cheat variables flagged for direct writes (CombatDirections) fall back to
// writing their int storage when the console refuses Set. While held it is set back every frame: a
// player who changes it in the game's settings sees it held again, and that choice is the one
// given back when the hold ends — unless the current value no longer matches the held value, in
// which case the newer value stays. Teardown calls release_all() on the engine thread so held
// settings do not survive a world reset or disconnect.
#pragma once

#include <set>
#include <string>

namespace kcds::runtime::hud::held_settings {

// Whether a HUD part is one of these settings.
bool is_setting(const std::string& part);

// The parts resources hide now; names that are no settings are ignored (any thread).
void set_hidden(const std::set<std::string>& parts);

// Every frame on the engine thread.
void frame(bool in_world);

// Restores every currently held setting on the engine thread (world reset / disconnect).
void release_all();

}  // namespace kcds::runtime::hud::held_settings
