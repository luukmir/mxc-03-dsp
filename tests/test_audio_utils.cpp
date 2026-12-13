/**
 * @file test_audio_utils.cpp
 * @brief Unit tests for clampSample, clampGain, AudioMeter, and PitchTuner (YIN).
 */

#include "audio/audio_meter.hpp"
#include "audio/audio_system.hpp"
#include "audio/pitch_tuner.hpp"
#include "test_framework.hpp"
#include <cmath>
#include <cstring>
#include <limits>

TEST_CASE(audio_convert_clamp_sample_handles_bounds_and_nan) {
  CHECK_NEAR(Audio::Convert::clampSample(0.0f), 0.0f, 1e-6);
  CHECK_NEAR(Audio::Convert::clampSample(0.5f), 0.5f, 1e-6);
  CHECK_NEAR(Audio::Convert::clampSample(-0.75f), -0.75f, 1e-6);
  CHECK_NEAR(Audio::Convert::clampSample(1.5f), 1.0f, 1e-6);
  CHECK_NEAR(Audio::Convert::clampSample(-2.0f), -1.0f, 1e-6);

  const float nanVal = std::numeric_limits<float>::quiet_NaN();
  CHECK_NEAR(Audio::Convert::clampSample(nanVal), 0.0f, 1e-6);

  const float posInf = std::numeric_limits<float>::infinity();
  CHECK_NEAR(Audio::Convert::clampSample(posInf), 1.0f, 1e-6);
  CHECK_NEAR(Audio::Convert::clampSample(-posInf), -1.0f, 1e-6);

  CHECK_NEAR(Mixer::clampGain(-0.2f), 0.0f, 1e-6);
  CHECK_NEAR(Mixer::clampGain(0.65f), 0.65f, 1e-6);
  CHECK_NEAR(Mixer::clampGain(1.5f), 1.0f, 1e-6);
}

TEST_CASE(audio_meter_ballistics_peak_hold_and_clip_latch) {
  AudioMeter::initialize();
  AudioMeter::update(0U);

  // Submit 0.5 linear (-6.02 dBFS)
  AudioMeter::submitBlockPeak(AudioMeter::Channel::AdcL, 0.5f);
  AudioMeter::update(20U);
  const auto d1 = AudioMeter::getDisplay(AudioMeter::Channel::AdcL);
  CHECK_NEAR(d1.levelDb, -6.02f, 0.2f);
  CHECK(d1.levelNorm > 0.85f && d1.levelNorm < 0.90f);
  CHECK(!d1.clipping);
  CHECK(!AudioMeter::isAnyClipping());

  // Submit clip sample -> clip latches for 1500 ms
  AudioMeter::submitBlockPeak(AudioMeter::Channel::Master, 1.0f);
  AudioMeter::update(40U);
  CHECK(AudioMeter::getDisplay(AudioMeter::Channel::Master).clipping);
  CHECK(AudioMeter::isAnyClipping());

  // Advance 1600 ms in 100 ms steps with silence -> clip clears & level releases
  for (uint32_t t = 140U; t <= 1640U; t += 100U) {
    AudioMeter::update(t);
  }
  CHECK(!AudioMeter::isAnyClipping());
  CHECK(AudioMeter::getDisplay(AudioMeter::Channel::Master).levelNorm < 0.1f);
}

TEST_CASE(pitch_tuner_detects_5string_bass_b0_g2_and_a4) {
  constexpr double TwoPi = 6.28318530717958647692;
  constexpr double Fs = static_cast<double>(AudioConfig::SampleRate);

  auto feedAndMeasure = [&](double freqHz, const char *expectedNote,
                            int expectedOctave) {
    PitchTuner::initialize();
    PitchTuner::setActive(true, true);

    // Feed 300 ms of 48 kHz sine wave (14,400 samples) and poll every 40 ms
    uint32_t nowMs = 0U;
    for (int s = 0; s < 14400; ++s) {
      const float sample =
          static_cast<float>(0.5 * std::sin(TwoPi * freqHz * s / Fs));
      PitchTuner::pushAdcSample(sample);
      if ((s % 1920) == 1919) {
        nowMs += 40U;
        PitchTuner::process(nowMs);
      }
    }

    const auto r = PitchTuner::getReading();
    CHECK(r.hasReading);
    CHECK(r.inTune);
    CHECK(std::strcmp(r.noteName, expectedNote) == 0);
    CHECK(r.octave == expectedOctave);
    CHECK_NEAR(r.frequencyHz, freqHz, freqHz * 0.005);
    CHECK_NEAR(r.cents, 0.0, 3.0);
  };

  feedAndMeasure(30.8677, "B", 0);  // 5-string bass open B0
  feedAndMeasure(97.9989, "G", 2);  // Bass 1st string open G2
  feedAndMeasure(440.000, "A", 4);  // Reference A4

  // Verify silent tuning mute gating (active + allowMute + mutePref)
  PitchTuner::setMuteEnabled(true);
  PitchTuner::setActive(true, true);
  CHECK(PitchTuner::isOutputMuted());
  PitchTuner::setActive(true, false); // tab preview must NOT mute
  CHECK(!PitchTuner::isOutputMuted());
  PitchTuner::setActive(false, false);
  CHECK(!PitchTuner::isOutputMuted());
}
