#include "kcds/voice/lipsync_analyzer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace kcds::voice {
namespace {

constexpr float kPi = 3.14159265f;
// The formant bands, in hertz.
constexpr std::array<std::array<float, 2>, 4> kBandEdges = {
    {{150.0f, 450.0f}, {450.0f, 1100.0f}, {1100.0f, 2800.0f}, {3000.0f, 8000.0f}}};
// Samples nearer zero than this do not count as a crossing: the quietest hiss still crosses
// more often than a voice, a silent line does not.
constexpr float kCrossingFloor = 1.0e-4f;
// Lips pressed in a pause within speech, and after a burst (the closure that came before it).
constexpr float kPausePress = 0.45f;
constexpr float kBurstPress = 0.7f;
// A quarter window this much louder than the one before, noisy, and from below the gate's close
// level, is a burst.
constexpr float kBurstRise = 4.0f;
constexpr float kBurstCrossings = 0.1f;
// How quickly the recent speech level falls, in seconds.
constexpr float kSpeechLevelFall = 1.0f;

// The bits of a float: fast-math builds may drop std::isfinite, the bits stay.
bool finite(float value) {
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7F800000u) != 0x7F800000u;
}

float sample_at(const float* samples, std::size_t index) {
  const float value = samples[index];
  if (!finite(value)) {
    return 0.0f;
  }
  return std::clamp(value, -1.0f, 1.0f);
}

float clamp_unit(float value) {
  if (!finite(value) || value < 0.0f) {
    return 0.0f;
  }
  return value > 1.0f ? 1.0f : value;
}

// 0 below `from`, 1 above `to`, a smooth curve between (`from` above `to` turns it round).
float smoothstep(float from, float to, float value) {
  const float t = clamp_unit((value - from) / (to - from));
  return t * t * (3.0f - 2.0f * t);
}

}  // namespace

float LipsyncAnalyzer::Biquad::run(float input) {
  const float output = b0 * input + z1;
  z1 = b1 * input - a1 * output + z2;
  z2 = b2 * input - a2 * output;
  // A decaying filter would end in denormals, which are slow on x86.
  if (std::fabs(z1) < 1.0e-20f) {
    z1 = 0.0f;
  }
  if (std::fabs(z2) < 1.0e-20f) {
    z2 = 0.0f;
  }
  return output;
}

LipsyncAnalyzer::LipsyncAnalyzer(const LipsyncTuning& tuning) : tuning_(tuning) {
  const LipsyncTuning defaults{};
  if (!finite(tuning_.sample_rate) || tuning_.sample_rate < 16000.0f) {
    tuning_.sample_rate = defaults.sample_rate;
  }
  tuning_.max_amp = finite(tuning_.max_amp) ? clamp_unit(tuning_.max_amp) : defaults.max_amp;
  if (!finite(tuning_.close_level)) {
    tuning_.close_level = defaults.close_level;
  }
  tuning_.close_level = std::max(tuning_.close_level, 1.0e-5f);
  if (!finite(tuning_.open_level)) {
    tuning_.open_level = defaults.open_level;
  }
  tuning_.open_level = std::max(tuning_.open_level, tuning_.close_level);
  if (!finite(tuning_.full_level)) {
    tuning_.full_level = defaults.full_level;
  }
  tuning_.full_level = std::max(tuning_.full_level, tuning_.open_level * 2.0f);
  if (!finite(tuning_.attack_seconds)) {
    tuning_.attack_seconds = defaults.attack_seconds;
  }
  tuning_.attack_seconds = std::max(tuning_.attack_seconds, 1.0e-3f);
  if (!finite(tuning_.release_seconds)) {
    tuning_.release_seconds = defaults.release_seconds;
  }
  tuning_.release_seconds = std::max(tuning_.release_seconds, 1.0e-3f);
  if (!finite(tuning_.hold_seconds)) {
    tuning_.hold_seconds = defaults.hold_seconds;
  }
  tuning_.hold_seconds = std::max(tuning_.hold_seconds, 0.0f);
  // Band-pass filters of 0 dB at their centre (the geometric mean of the band's edges) and as
  // wide as the band.
  const float nyquist = tuning_.sample_rate * 0.5f;
  for (std::size_t i = 0; i < kBands; ++i) {
    const float low = kBandEdges[i][0];
    const float high = std::min(kBandEdges[i][1], nyquist * 0.9f);
    const float centre = std::sqrt(low * high);
    const float q = centre / std::max(high - low, 1.0f);
    const float w0 = 2.0f * kPi * centre / tuning_.sample_rate;
    const float alpha = std::sin(w0) / (2.0f * q);
    const float a0 = 1.0f + alpha;
    for (Biquad& section : bands_[i]) {
      section.b0 = alpha / a0;
      section.b1 = 0.0f;
      section.b2 = -alpha / a0;
      section.a1 = -2.0f * std::cos(w0) / a0;
      section.a2 = (1.0f - alpha) / a0;
    }
  }
}

void LipsyncAnalyzer::reset() {
  for (auto& band : bands_) {
    for (Biquad& section : band) {
      section.z1 = 0.0f;
      section.z2 = 0.0f;
    }
  }
  pose_ = LipsyncPose{};
  gate_open_ = false;
  hold_left_ = 0.0f;
  speech_level_ = 0.0f;
  last_part_level_ = 0.0f;
  last_sign_ = 0;
}

void LipsyncAnalyzer::process(const float* samples, std::size_t count) {
  if (!samples) {
    silence(count);
    return;
  }
  std::size_t done = 0;
  while (done < count) {
    const std::size_t window = std::min(kWindow, count - done);
    analyse(samples + done, window);
    done += window;
  }
}

void LipsyncAnalyzer::silence(std::size_t count) {
  static const std::array<float, kWindow> kQuiet{};
  std::size_t done = 0;
  while (done < count) {
    const std::size_t window = std::min(kWindow, count - done);
    analyse(kQuiet.data(), window);
    done += window;
  }
}

void LipsyncAnalyzer::analyse(const float* samples, std::size_t count) {
  if (count == 0) {
    return;
  }
  const float seconds = float(count) / tuning_.sample_rate;
  double energy = 0.0;
  std::array<double, kBands> band_energy{};
  std::size_t crossings = 0;
  // Each quarter of the window on its own, for a burst within it.
  std::array<double, kParts> part_energy{};
  std::array<std::size_t, kParts> part_crossings{};
  std::array<std::size_t, kParts> part_count{};
  for (std::size_t i = 0; i < count; ++i) {
    const float x = sample_at(samples, i);
    const std::size_t part = std::min(kParts - 1, i * kParts / count);
    energy += double(x) * x;
    part_energy[part] += double(x) * x;
    part_count[part] += 1;
    for (std::size_t b = 0; b < kBands; ++b) {
      const float y = bands_[b][1].run(bands_[b][0].run(x));
      band_energy[b] += double(y) * y;
    }
    int sign = 0;
    if (x > kCrossingFloor) {
      sign = 1;
    } else if (x < -kCrossingFloor) {
      sign = -1;
    }
    if (sign != 0) {
      if (last_sign_ != 0 && sign != last_sign_) {
        crossings += 1;
        part_crossings[part] += 1;
      }
      last_sign_ = sign;
    }
  }
  const float level = float(std::sqrt(energy / double(count)));
  const float crossing_rate = float(crossings) / float(count);

  // The gate: opens on a voice, stays open through its quieter moments, closes after a pause.
  if (!gate_open_) {
    if (level >= tuning_.open_level) {
      gate_open_ = true;
      hold_left_ = tuning_.hold_seconds;
    }
  } else if (level >= tuning_.close_level) {
    hold_left_ = tuning_.hold_seconds;
  } else {
    hold_left_ -= seconds;
    if (hold_left_ <= 0.0f) {
      gate_open_ = false;
      hold_left_ = 0.0f;
    }
  }

  // A burst: a noisy quarter window that jumps up from near silence (the lips or the tongue
  // let go of a closure).
  bool burst = false;
  float previous_part = last_part_level_;
  for (std::size_t p = 0; p < kParts; ++p) {
    if (part_count[p] == 0) {
      continue;
    }
    const float part_level = float(std::sqrt(part_energy[p] / double(part_count[p])));
    const float part_rate = float(part_crossings[p]) / float(part_count[p]);
    if (previous_part < tuning_.close_level && part_level >= tuning_.open_level &&
        part_level > previous_part * kBurstRise && part_rate >= kBurstCrossings) {
      burst = true;
    }
    previous_part = part_level;
  }
  last_part_level_ = previous_part;

  std::array<float, kLipsyncVisemes> targets{};
  if (gate_open_ && level >= tuning_.close_level) {
    const float fall = std::exp(-seconds / kSpeechLevelFall);
    speech_level_ = std::max(level, speech_level_ * fall);

    const double tiny = 1.0e-12;
    const double total = band_energy[0] + band_energy[1] + band_energy[2] + band_energy[3] + tiny;
    // Where the voice's energy sits: low (F1 below 450 Hz: /u/, /i/, a hum) or mid (F1 higher:
    // /a/, /o/), and whether a high second formant stands out over the mid band (/i/, /e/) or the
    // mid band has nearly nothing above it (/o/, /u/).
    const float low_share = float(band_energy[0] / (band_energy[0] + band_energy[1] + tiny));
    const float front_share = float(band_energy[2] / (band_energy[1] + band_energy[2] + tiny));
    const float hiss_share = float(band_energy[3] / total);
    const float only_low = float(band_energy[0] / total);

    const float loud = std::sqrt(
        clamp_unit((level - tuning_.close_level) / (tuning_.full_level - tuning_.close_level)));
    const float hiss =
        std::sqrt(smoothstep(0.12f, 0.30f, crossing_rate) * smoothstep(0.25f, 0.60f, hiss_share));
    // A hum of closed lips (/m/): nearly all of it low, and quieter than the speech around it.
    const float quieter = clamp_unit((0.6f * speech_level_ - level) / (0.3f * speech_level_));
    const float hum = smoothstep(0.92f, 0.99f, only_low) * quieter;
    const float front = smoothstep(0.12f, 0.32f, front_share);
    const float open = 1.0f - smoothstep(0.20f, 0.60f, low_share);
    const float back = smoothstep(0.55f, 0.85f, low_share) * (1.0f - front);
    const float dark = 1.0f - smoothstep(0.04f, 0.12f, front_share);
    const float voiced = (1.0f - hiss) * (1.0f - hum);

    targets[viseme::kJawDrop] = (0.25f + 0.75f * open) * voiced * (1.0f - 0.4f * back);
    targets[viseme::kLipPart] = (0.5f + 0.5f * std::max(open, front)) * voiced + 0.4f * hiss;
    targets[viseme::kMouthStretch] = (0.8f * front + 0.2f * open) * voiced;
    targets[viseme::kRoundO] = (0.6f * open * dark + 0.5f * back) * voiced;
    targets[viseme::kRoundU] = back * voiced;
    targets[viseme::kFunnel] = 0.7f * back * voiced + 0.2f * hiss;
    const float stretch = 0.7f * front * voiced + 0.5f * hiss;
    targets[viseme::kLeftStretch] = stretch;
    targets[viseme::kRightStretch] = stretch;
    targets[viseme::kBite] = 0.4f * hiss;
    for (float& target : targets) {
      target *= loud;
    }
    // Closed lips are closed however loud the hum.
    targets[viseme::kPress] = hum;
  } else if (gate_open_) {
    // A pause within speech: the lips come together, less so the longer it lasts.
    const float held = tuning_.hold_seconds > 0.0f ? hold_left_ / tuning_.hold_seconds : 0.0f;
    targets[viseme::kPress] = kPausePress * clamp_unit(held);
  }
  if (burst) {
    targets[viseme::kPress] = std::max(targets[viseme::kPress], kBurstPress);
  }
  settle(targets, seconds);
}

void LipsyncAnalyzer::settle(const std::array<float, kLipsyncVisemes>& targets, float seconds) {
  const float rise = 1.0f - std::exp(-seconds / tuning_.attack_seconds);
  const float fall = 1.0f - std::exp(-seconds / tuning_.release_seconds);
  const float most = tuning_.max_amp;
  bool moving = false;
  for (std::size_t i = 0; i < kLipsyncVisemes; ++i) {
    const float target = std::min(clamp_unit(targets[i]), most);
    float& weight = pose_.weights[i];
    if (!finite(weight)) {
      weight = 0.0f;
    }
    weight += (target - weight) * (target > weight ? rise : fall);
    weight = std::min(clamp_unit(weight), most);
    if (weight < 1.0e-6f) {
      weight = 0.0f;
    }
    if (weight >= kRestWeight) {
      moving = true;
    }
  }
  // The strongest closure is never driven by speech: it would clamp the jaw shut over the rest.
  pose_.weights[viseme::kCloseMax] = 0.0f;
  pose_.active = moving;
  if (!moving) {
    pose_.weights.fill(0.0f);
  }
}

}  // namespace kcds::voice
