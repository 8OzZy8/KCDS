// Voice chat in the game client: joins the voice engine (Client/voice) to the
// session. The engine does its work on its own threads; these functions are quick and never wait
// for audio.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "kcd2s/sdk/value.hpp"

namespace kcds::runtime::voice {

// When the microphone is heard: while the talk key is held, when the player speaks, or always until
// they mute it.
enum class TalkBy { Key, Voice, OpenMicrophone };

// How the player talks; kept on this computer in %LOCALAPPDATA%/KCDS/voice.json.
struct Settings {
  TalkBy talk_by = TalkBy::Key;
  float input_volume = 1.0f;
  float output_volume = 1.0f;
  std::string input_device;
  std::string output_device;
  // Voice activation: how sure it must be that this is speech, 0.3 (opens easily) to 0.9.
  float voice_threshold = 0.6f;
  // A microphone beside the names of those talking, and beside the player's own voice line.
  bool show_talking_icons = true;
  bool show_own_mic = true;
  // For players on speakers: their voices taken back out of the microphone.
  bool echo_cancellation = false;
  // Off for an instrument, which it makes quieter.
  bool noise_removal = true;
};

// Before a session's first frame: where its voice datagrams go.
using DatagramSender = bool (*)(const std::uint8_t* data, std::size_t size);
void session_started(DatagramSender sender);
// The session ends: every device closes, before the socket goes.
void session_ended();
// Whether the player wants the microphone beside the names of those talking.
bool talking_icons_shown();
// How loud the microphone is now, 0 to 1, for the sound page's microphone test.
float input_level();

// The network thread: a voice datagram from the server.
void on_datagram(const std::uint8_t* data, std::size_t size);

// Engine thread, every frame.
void frame();

// Network thread, after each tick: tells the resource runtime the state when it changed.
// `session` identifies the active client and resource runtime generation so a restart replays the
// current state immediately.
void pump(const void* session, const std::function<bool(const kcd2s::sdk::Value&)>& send);

// For local::Client::set_local_runtime_handler: true when the message was a voice one.
//   { op: "voiceSettings", ...any of mode, inputDevice, outputDevice, inputVolume, outputVolume,
//     sensitivity, echoCancellation, noiseRemoval }, { op: "voiceTierAsk", tier },
//   { op: "voiceMute", muted }, { op: "voiceHearSelf", seconds },
//   { op: "voiceDevicesAsk" }: answered by pump with voiceDevices { inputs, outputs },
//   { op: "voiceLevelAsk" }: pump tells voiceLevel { level } for the next seconds.
bool handle_runtime_message(const kcd2s::sdk::Value& message);

// Whether this player's voice is being heard now, for their plate. Engine thread.
bool is_talking(std::uint32_t player);

// Live lip-sync (voice_lipsync.hpp): a body's mouth follows its voice. Engine thread.
// Each frame a replica's animation field is applied. `script_speaking`: the owner's script style
// (Player.setSpeaking) plays instead. True when the canned talking loop should stand in: no mix
// runs here or the skeleton has no speech poses, and the player's packets say they talk.
bool keep_replica_mouth(std::uint32_t player, void* body, bool script_speaking);
// Every frame in a world: the local player's own mouth follows their microphone, seen in the
// third person, the photo mode or under a free camera. `head_hidden`: the first-person view hides
// the head (appearance/first_person_head.hpp).
void keep_own_mouth(void* actor, void* body, bool script_speaking, bool head_hidden);
// A replica went: the poses its mouth had go with it.
void forget_mouth(std::uint32_t player);
// A world reset or the session's end: every mouth's poses go.
void forget_mouths();

// The player's own mute, until they lift it or the game ends.
bool self_muted();

// Voice activation's sensitivity, 0 to 1, as the settings show it, and the threshold it stands for.
float sensitivity_of(float threshold);
float threshold_of(float sensitivity);
// The microphone's level on a meter, 0 to 1, as an ear hears it: quiet speech shows too.
float meter_of(float level);

Settings settings();
// The player's own settings as kept in voice.json, without any script session overlay.
Settings saved_settings();
void set_settings(const Settings& changed);
// The microphones and the outputs this computer has, by name.
std::vector<std::string> input_devices();
std::vector<std::string> output_devices();

}  // namespace kcds::runtime::voice
