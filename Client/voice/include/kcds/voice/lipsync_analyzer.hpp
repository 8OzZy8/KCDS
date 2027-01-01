// A talker's mouth from their voice: each block of 48 kHz mono speech becomes the weights of the
// lower face's speech poses, the FA_POSE_* driver joints every human skeleton of the game has.
// The game's face model reads each driver's position x as its weight and does not clamp it, so
// every weight given out here is finite and between 0 and the tuning's max_amp.
//
// How: four band-pass filters (two biquads each, so a strong first formant does not spill into
// the next band) split the voice at its formants (150-450, 450-1100, 1100-2800 and 3000-8000 Hz);
// the share of each band tells an open vowel (/a/, /o/) from a rounded one (/u/) and a spread one
// (/i/, /e/), the zero crossings and the highest band tell a hiss (/s/), a noisy onset after
// a quiet moment tells a burst (/p/, /b/) and a low hum after speech tells closed lips (/m/).
// A gate with hysteresis keeps noise out, and each weight rises quickly and falls slowly.
//
// One analyzer per voice, on one thread at a time. It knows nothing of the game.
#ifndef KCDS_VOICE_LIPSYNC_ANALYZER_HPP
#define KCDS_VOICE_LIPSYNC_ANALYZER_HPP

#include <array>
#include <cstddef>

namespace kcds::voice {

inline constexpr std::size_t kLipsyncVisemes = 11;

// The index of each pose in LipsyncPose::weights, in the order of kLipsyncJoints.
namespace viseme {
inline constexpr std::size_t kJawDrop = 0;
inline constexpr std::size_t kLipPart = 1;
inline constexpr std::size_t kMouthStretch = 2;
inline constexpr std::size_t kRoundO = 3;
inline constexpr std::size_t kRoundU = 4;
inline constexpr std::size_t kFunnel = 5;
inline constexpr std::size_t kLeftStretch = 6;
inline constexpr std::size_t kRightStretch = 7;
inline constexpr std::size_t kPress = 8;
inline constexpr std::size_t kBite = 9;
inline constexpr std::size_t kCloseMax = 10;
}  // namespace viseme

// The skeleton's driver joint of each pose.
inline constexpr std::array<const char*, kLipsyncVisemes> kLipsyncJoints = {
    "FA_POSE_C_jawDrop", "FA_POSE_C_lipPart", "FA_POSE_C_mouthStretch", "FA_POSE_C_O",
    "FA_POSE_C_U",       "FA_POSE_C_funnel",  "FA_POSE_L_lipStretcher", "FA_POSE_R_lipStretcher",
    "FA_POSE_C_press",   "FA_POSE_C_bite",    "FA_POSE_C_closeMax"};

// The mouth now. Inactive when every weight has fallen to nothing.
struct LipsyncPose {
  std::array<float, kLipsyncVisemes> weights{};
  bool active = false;
};

struct LipsyncTuning {
  float sample_rate = 48000.0f;
  // The gate opens at this RMS and, once open, stays open down to close_level; below that it
  // closes after hold_seconds.
  float open_level = 0.012f;
  float close_level = 0.006f;
  float hold_seconds = 0.200f;
  // How quickly a weight follows a rise and a fall.
  float attack_seconds = 0.028f;
  float release_seconds = 0.080f;
  // The RMS at which the mouth opens fully: a voice after the sender's gain control speaks at
  // about 0.12.
  float full_level = 0.10f;
  // The highest weight of any pose, at most 1.
  float max_amp = 0.8f;
};

class LipsyncAnalyzer {
 public:
  explicit LipsyncAnalyzer(const LipsyncTuning& tuning = LipsyncTuning{});

  // Samples of the voice, -1 to 1 (anything else is clipped, anything not finite is silence).
  // Any count: long runs are taken 20 ms at a time. Null samples count as silence.
  void process(const float* samples, std::size_t count);
  // This many samples of nothing: the mouth closes as it would on silence.
  void silence(std::size_t count);
  // Back to a closed mouth and fresh filters.
  void reset();

  const LipsyncPose& pose() const {
    return pose_;
  }
  bool gate_open() const {
    return gate_open_;
  }

  // Weights below this count as a closed mouth.
  static constexpr float kRestWeight = 0.004f;

 private:
  struct Biquad {
    float b0 = 0.0f;
    float b1 = 0.0f;
    float b2 = 0.0f;
    float a1 = 0.0f;
    float a2 = 0.0f;
    float z1 = 0.0f;
    float z2 = 0.0f;
    float run(float input);
  };

  // One window of at most kWindow samples.
  void analyse(const float* samples, std::size_t count);
  void settle(const std::array<float, kLipsyncVisemes>& targets, float seconds);

  static constexpr std::size_t kWindow = 960;
  static constexpr std::size_t kBands = 4;
  static constexpr std::size_t kParts = 4;

  LipsyncTuning tuning_;
  // Each band's two sections, one after the other.
  std::array<std::array<Biquad, 2>, kBands> bands_{};
  LipsyncPose pose_{};
  bool gate_open_ = false;
  float hold_left_ = 0.0f;
  // The recent speech level, for a hum that is quieter than the words around it.
  float speech_level_ = 0.0f;
  // The last quarter window's RMS, for a burst at the start of the next window.
  float last_part_level_ = 0.0f;
  int last_sign_ = 0;
};

}  // namespace kcds::voice

#endif
