#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include "kcd2s/testkit.hpp"
#include "kcds/voice/lipsync_analyzer.hpp"

using namespace kcds::voice;

namespace {

constexpr float kRate = 48000.0f;
constexpr std::size_t kBlock = 960;  // 20 ms
constexpr double kTwoPi = 6.283185307179586;

// A two-pole resonance of unit gain at 0 Hz, as a formant synthesiser's cascade has them.
struct Resonator {
  double a1 = 0.0;
  double a2 = 0.0;
  double gain = 1.0;
  double y1 = 0.0;
  double y2 = 0.0;

  Resonator(double frequency, double bandwidth) {
    const double r = std::exp(-3.141592653589793 * bandwidth / kRate);
    a1 = 2.0 * r * std::cos(kTwoPi * frequency / kRate);
    a2 = -r * r;
    gain = 1.0 - a1 - a2;
  }

  double run(double x) {
    const double y = gain * x + a1 * y1 + a2 * y2;
    y2 = y1;
    y1 = y;
    return y;
  }
};

// A voice: a 120 Hz pulse train, softened as the glottis does, through three formants.
class Vowel {
 public:
  Vowel(double f1, double f2, double f3)
      : formants_{Resonator(f1, 80.0), Resonator(f2, 100.0), Resonator(f3, 140.0)} {
  }

  std::vector<float> samples(std::size_t count, float level) {
    std::vector<float> out(count);
    for (std::size_t i = 0; i < count; ++i) {
      phase_ += 120.0 / kRate;
      double pulse = 0.0;
      if (phase_ >= 1.0) {
        phase_ -= 1.0;
        pulse = 1.0;
      }
      glottis_ += (pulse - glottis_) * 0.2;
      double y = glottis_;
      for (Resonator& formant : formants_) {
        y = formant.run(y);
      }
      out[i] = float(y);
    }
    scale_to(out, level);
    return out;
  }

  static void scale_to(std::vector<float>& out, float level) {
    double energy = 0.0;
    for (const float sample : out) {
      energy += double(sample) * sample;
    }
    const double rms = std::sqrt(energy / double(out.size()));
    if (rms > 0.0) {
      for (float& sample : out) {
        sample = float(sample * level / rms);
      }
    }
  }

 private:
  std::array<Resonator, 3> formants_;
  double phase_ = 0.0;
  double glottis_ = 0.0;
};

Vowel vowel_a() {
  return Vowel(730.0, 1090.0, 2440.0);
}
Vowel vowel_u() {
  return Vowel(300.0, 870.0, 2240.0);
}
Vowel vowel_i() {
  return Vowel(270.0, 2290.0, 3010.0);
}

// A hiss: noise through a wide resonance high up, as a /s/ has it.
std::vector<float> hiss(std::size_t count, float level, unsigned& seed) {
  Resonator high(6000.0, 3000.0);
  std::vector<float> out(count);
  double last = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    seed = seed * 1664525u + 1013904223u;
    const double noise = double(int(seed >> 8) - (1 << 23)) / double(1 << 23);
    // The first difference takes the lows out before the resonance.
    const double step = noise - last;
    last = noise;
    out[i] = float(high.run(step));
  }
  Vowel::scale_to(out, level);
  return out;
}

std::vector<float> noise(std::size_t count, float level, unsigned& seed) {
  std::vector<float> out(count);
  for (float& sample : out) {
    seed = seed * 1664525u + 1013904223u;
    sample = float(int(seed >> 8) - (1 << 23)) / float(1 << 23);
  }
  Vowel::scale_to(out, level);
  return out;
}

// Feeds a run of samples 20 ms at a time, as the voice engine does.
void feed(LipsyncAnalyzer& analyzer, const std::vector<float>& samples) {
  for (std::size_t at = 0; at < samples.size(); at += kBlock) {
    analyzer.process(samples.data() + at, std::min(kBlock, samples.size() - at));
  }
}

LipsyncPose steady(Vowel vowel) {
  LipsyncAnalyzer analyzer;
  feed(analyzer, vowel.samples(kBlock * 20, 0.12f));
  return analyzer.pose();
}

bool all_in_range(const LipsyncPose& pose, float most) {
  for (const float weight : pose.weights) {
    if (!std::isfinite(weight) || weight < 0.0f || weight > most) {
      return false;
    }
  }
  return true;
}

void print(const char* name, const LipsyncPose& pose) {
  std::printf("%-8s active=%d", name, int(pose.active));
  for (const float weight : pose.weights) {
    std::printf(" %.3f", weight);
  }
  std::printf("\n");
}

}  // namespace

KCD2S_TEST(lipsync, silence_keeps_the_mouth_closed) {
  LipsyncAnalyzer analyzer;
  std::vector<float> quiet(kBlock * 50, 0.0f);
  feed(analyzer, quiet);
  KCD2S_CHECK(!analyzer.pose().active);
  KCD2S_CHECK(!analyzer.gate_open());
  for (const float weight : analyzer.pose().weights) {
    KCD2S_CHECK_EQ(weight, 0.0f);
  }
  analyzer.silence(kBlock * 10);
  analyzer.process(nullptr, kBlock);
  KCD2S_CHECK(!analyzer.pose().active);
}

KCD2S_TEST(lipsync, noise_under_the_gate_does_not_open_it) {
  LipsyncAnalyzer analyzer;
  unsigned seed = 7;
  // Below the open level: a quiet room, a fan.
  feed(analyzer, noise(kBlock * 50, 0.008f, seed));
  KCD2S_CHECK(!analyzer.gate_open());
  KCD2S_CHECK(!analyzer.pose().active);
}

KCD2S_TEST(lipsync, an_open_vowel_drops_the_jaw) {
  const LipsyncPose a = steady(vowel_a());
  const LipsyncPose u = steady(vowel_u());
  const LipsyncPose i = steady(vowel_i());
  print("/a/", a);
  print("/u/", u);
  print("/i/", i);
  KCD2S_CHECK(a.active);
  KCD2S_CHECK(a.weights[viseme::kJawDrop] > 0.5f);
  KCD2S_CHECK(a.weights[viseme::kJawDrop] > u.weights[viseme::kJawDrop] + 0.15f);
  KCD2S_CHECK(a.weights[viseme::kJawDrop] > i.weights[viseme::kJawDrop] + 0.15f);
  KCD2S_CHECK(a.weights[viseme::kLipPart] > 0.5f);
  KCD2S_CHECK(a.weights[viseme::kRoundU] < 0.1f);
}

KCD2S_TEST(lipsync, a_rounded_vowel_rounds_the_lips) {
  const LipsyncPose u = steady(vowel_u());
  const LipsyncPose a = steady(vowel_a());
  const LipsyncPose i = steady(vowel_i());
  KCD2S_CHECK(u.active);
  KCD2S_CHECK(u.weights[viseme::kRoundU] > 0.4f);
  KCD2S_CHECK(u.weights[viseme::kFunnel] > 0.3f);
  KCD2S_CHECK(u.weights[viseme::kRoundU] > a.weights[viseme::kRoundU] + 0.3f);
  KCD2S_CHECK(u.weights[viseme::kRoundU] > i.weights[viseme::kRoundU] + 0.3f);
  KCD2S_CHECK(u.weights[viseme::kLeftStretch] < 0.15f);
}

KCD2S_TEST(lipsync, a_mid_rounded_vowel_opens_to_an_o) {
  const LipsyncPose o = steady(Vowel(570.0, 840.0, 2410.0));
  const LipsyncPose a = steady(vowel_a());
  print("/o/", o);
  KCD2S_CHECK(o.active);
  KCD2S_CHECK(o.weights[viseme::kRoundO] > 0.3f);
  KCD2S_CHECK(o.weights[viseme::kRoundO] > a.weights[viseme::kRoundO] + 0.2f);
  KCD2S_CHECK(o.weights[viseme::kJawDrop] > 0.4f);
}

KCD2S_TEST(lipsync, a_spread_vowel_stretches_the_lips) {
  const LipsyncPose i = steady(vowel_i());
  const LipsyncPose u = steady(vowel_u());
  KCD2S_CHECK(i.active);
  KCD2S_CHECK(i.weights[viseme::kMouthStretch] > 0.4f);
  KCD2S_CHECK(i.weights[viseme::kLeftStretch] > 0.3f);
  KCD2S_CHECK_EQ(i.weights[viseme::kLeftStretch], i.weights[viseme::kRightStretch]);
  KCD2S_CHECK(i.weights[viseme::kLeftStretch] > u.weights[viseme::kLeftStretch] + 0.25f);
  KCD2S_CHECK(i.weights[viseme::kRoundU] < 0.1f);
}

KCD2S_TEST(lipsync, a_hiss_bites_and_keeps_the_jaw_up) {
  LipsyncAnalyzer analyzer;
  unsigned seed = 11;
  feed(analyzer, hiss(kBlock * 20, 0.06f, seed));
  const LipsyncPose s = analyzer.pose();
  print("/s/", s);
  const LipsyncPose a = steady(vowel_a());
  KCD2S_CHECK(s.active);
  KCD2S_CHECK(s.weights[viseme::kBite] > 0.15f);
  KCD2S_CHECK(s.weights[viseme::kLeftStretch] > 0.15f);
  KCD2S_CHECK(s.weights[viseme::kJawDrop] < 0.15f);
  KCD2S_CHECK(s.weights[viseme::kJawDrop] < a.weights[viseme::kJawDrop] * 0.3f);
  KCD2S_CHECK(a.weights[viseme::kBite] < 0.05f);
}

KCD2S_TEST(lipsync, a_burst_after_silence_presses_the_lips) {
  LipsyncAnalyzer analyzer;
  unsigned seed = 5;
  Vowel a = vowel_a();
  // Speech, a closure, then the burst of a /p/ and the vowel after it.
  feed(analyzer, a.samples(kBlock * 10, 0.12f));
  std::vector<float> closure(kBlock * 4, 0.0f);
  feed(analyzer, closure);
  std::vector<float> release = noise(kBlock / 2, 0.15f, seed);
  const std::vector<float> vowel = a.samples(kBlock / 2, 0.12f);
  release.insert(release.end(), vowel.begin(), vowel.end());
  const float before = analyzer.pose().weights[viseme::kPress];
  analyzer.process(release.data(), release.size());
  const float pressed = analyzer.pose().weights[viseme::kPress];
  print("/p/", analyzer.pose());
  KCD2S_CHECK(pressed > 0.3f);
  KCD2S_CHECK(pressed > before);
  // An onset without noise (a vowel starting softly from silence) is no burst.
  LipsyncAnalyzer soft;
  feed(soft, closure);
  std::vector<float> rising = vowel_a().samples(kBlock * 3, 0.12f);
  for (std::size_t n = 0; n < rising.size(); ++n) {
    rising[n] *= std::min(1.0f, float(n) / float(kBlock * 2));
  }
  feed(soft, rising);
  KCD2S_CHECK(soft.pose().weights[viseme::kPress] < 0.1f);
}

KCD2S_TEST(lipsync, a_pause_within_speech_brings_the_lips_together) {
  LipsyncAnalyzer analyzer;
  feed(analyzer, vowel_a().samples(kBlock * 15, 0.12f));
  // 100 ms of nothing: shorter than the gate's hold.
  std::vector<float> gap(kBlock * 5, 0.0f);
  feed(analyzer, gap);
  KCD2S_CHECK(analyzer.gate_open());
  KCD2S_CHECK(analyzer.pose().weights[viseme::kPress] > 0.15f);
  KCD2S_CHECK(analyzer.pose().weights[viseme::kJawDrop] < 0.3f);
}

KCD2S_TEST(lipsync, broken_samples_never_make_a_broken_weight) {
  LipsyncAnalyzer analyzer;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> bad(kBlock);
  for (int block = 0; block < 40; ++block) {
    for (std::size_t n = 0; n < kBlock; ++n) {
      const std::size_t kind = (n + std::size_t(block)) % 5;
      if (kind == 0) {
        bad[n] = nan;
      } else if (kind == 1) {
        bad[n] = inf;
      } else if (kind == 2) {
        bad[n] = -inf;
      } else if (kind == 3) {
        bad[n] = 1.0e30f;
      } else {
        bad[n] = -1.0e30f;
      }
    }
    analyzer.process(bad.data(), bad.size());
    KCD2S_CHECK(all_in_range(analyzer.pose(), LipsyncTuning{}.max_amp));
    KCD2S_CHECK_EQ(analyzer.pose().weights[viseme::kCloseMax], 0.0f);
  }
  // A NaN alone is silence: the mouth closes again.
  std::vector<float> nans(kBlock * 60, nan);
  feed(analyzer, nans);
  KCD2S_CHECK(!analyzer.pose().active);
  // Then it still hears a voice.
  feed(analyzer, vowel_a().samples(kBlock * 10, 0.12f));
  KCD2S_CHECK(analyzer.pose().active);
  KCD2S_CHECK(all_in_range(analyzer.pose(), LipsyncTuning{}.max_amp));
}

KCD2S_TEST(lipsync, clipping_stays_under_the_largest_weight) {
  LipsyncTuning tuning;
  tuning.max_amp = 0.5f;
  LipsyncAnalyzer analyzer(tuning);
  std::vector<float> loud = vowel_a().samples(kBlock * 30, 0.9f);
  for (float& sample : loud) {
    sample *= 8.0f;  // far past full scale
  }
  feed(analyzer, loud);
  KCD2S_CHECK(analyzer.pose().active);
  KCD2S_CHECK(all_in_range(analyzer.pose(), 0.5f));
  KCD2S_CHECK(analyzer.pose().weights[viseme::kJawDrop] > 0.3f);
  KCD2S_CHECK_EQ(analyzer.pose().weights[viseme::kCloseMax], 0.0f);
  // A tuning beyond 1 is held to 1.
  LipsyncTuning wild;
  wild.max_amp = 7.0f;
  LipsyncAnalyzer held(wild);
  feed(held, loud);
  KCD2S_CHECK(all_in_range(held.pose(), 1.0f));
}

KCD2S_TEST(lipsync, the_mouth_opens_quickly_and_closes_slowly) {
  LipsyncAnalyzer analyzer;
  Vowel a = vowel_a();
  const float full = steady(vowel_a()).weights[viseme::kJawDrop];
  // Attack: 40 ms in, past half of it; 100 ms in, nearly all of it.
  feed(analyzer, a.samples(kBlock * 2, 0.12f));
  const float at_40ms = analyzer.pose().weights[viseme::kJawDrop];
  feed(analyzer, a.samples(kBlock * 3, 0.12f));
  const float at_100ms = analyzer.pose().weights[viseme::kJawDrop];
  std::printf("attack: %.3f at 40 ms, %.3f at 100 ms of %.3f\n", at_40ms, at_100ms, full);
  KCD2S_CHECK(at_40ms > full * 0.5f);
  KCD2S_CHECK(at_100ms > full * 0.9f);
  feed(analyzer, a.samples(kBlock * 20, 0.12f));
  // Release: 40 ms after the voice stops, more than a third is left (slower than the attack).
  std::vector<float> quiet(kBlock * 2, 0.0f);
  feed(analyzer, quiet);
  const float after_40ms = analyzer.pose().weights[viseme::kJawDrop];
  feed(analyzer, std::vector<float>(kBlock * 8, 0.0f));
  const float after_200ms = analyzer.pose().weights[viseme::kJawDrop];
  std::printf("release: %.3f after 40 ms, %.3f after 200 ms\n", after_40ms, after_200ms);
  KCD2S_CHECK(after_40ms > full * 0.35f);
  KCD2S_CHECK(after_40ms < full * 0.8f);
  KCD2S_CHECK(after_200ms < full * 0.15f);
  // A second later the mouth is shut and the pose inactive.
  feed(analyzer, std::vector<float>(kBlock * 50, 0.0f));
  KCD2S_CHECK(!analyzer.pose().active);
  KCD2S_CHECK(!analyzer.gate_open());
}

KCD2S_TEST(lipsync, reset_forgets_everything) {
  LipsyncAnalyzer analyzer;
  feed(analyzer, vowel_a().samples(kBlock * 10, 0.12f));
  KCD2S_CHECK(analyzer.pose().active);
  analyzer.reset();
  KCD2S_CHECK(!analyzer.pose().active);
  KCD2S_CHECK(!analyzer.gate_open());
  KCD2S_CHECK_EQ(analyzer.pose().weights[viseme::kJawDrop], 0.0f);
}

KCD2S_TEST(lipsync, the_joint_names_are_the_games_speech_poses) {
  KCD2S_CHECK_EQ(kLipsyncJoints.size(), kLipsyncVisemes);
  KCD2S_CHECK_EQ(std::string(kLipsyncJoints[viseme::kJawDrop]), std::string("FA_POSE_C_jawDrop"));
  KCD2S_CHECK_EQ(std::string(kLipsyncJoints[viseme::kCloseMax]), std::string("FA_POSE_C_closeMax"));
  KCD2S_CHECK_EQ(std::string(kLipsyncJoints[viseme::kLeftStretch]),
                 std::string("FA_POSE_L_lipStretcher"));
  KCD2S_CHECK_EQ(std::string(kLipsyncJoints[viseme::kRightStretch]),
                 std::string("FA_POSE_R_lipStretcher"));
}
