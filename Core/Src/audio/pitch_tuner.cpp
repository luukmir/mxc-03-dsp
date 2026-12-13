/**
 * @file pitch_tuner.cpp
 * @brief Bass-capable chromatic YIN pitch detector running in the main loop.
 *
 * Audio ISR decimates 48 kHz ADC dry input by 8x -> 6 kHz into a lock-free
 * ring buffer only while the tuner screen is active. The main loop executes
 * YIN (CMNDF + parabolic interpolation) down to 25 Hz (covers 5-string B0).
 */

#include "audio/pitch_tuner.hpp"
#include "audio/audio_system.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>

namespace PitchTuner {
namespace {
constexpr uint32_t DecimationFactor{8U};
constexpr float DecimatedRateHz{
    static_cast<float>(AudioConfig::SampleRate) /
    static_cast<float>(DecimationFactor)}; // 6000.0 Hz

constexpr size_t WindowSize{384U};      // 64 ms integration window
constexpr size_t MinLag{12U};           // 500 Hz upper bound
constexpr size_t MaxLag{240U};          // 25.0 Hz lower bound (B0 = 30.87 Hz)
constexpr size_t AnalysisSamples{WindowSize + MaxLag}; // 624 samples
constexpr size_t RingCapacity{1024U};
constexpr size_t RingMask{RingCapacity - 1U};
constexpr uint32_t AnalysisHopSamples{240U}; // 40 ms (25 Hz update rate)

constexpr float RmsNoiseGate{0.0020f}; // ~-54 dBFS (works with passive bass)
constexpr float YinThreshold{0.15f};
constexpr float YinFallbackMax{0.28f};
constexpr float InTuneCentsThreshold{3.0f};
constexpr uint32_t ReadingHoldMs{650U};

constexpr uint16_t MinRefA4Hz{438U};
constexpr uint16_t MaxRefA4Hz{445U};

constexpr std::array<const char *, 12> NoteNames{{
    "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B",
}};

// Cross-ISR state
std::atomic<bool> activeFlag{false};
std::atomic<bool> muteAllowedFlag{false};
std::atomic<bool> mutePrefFlag{false};
std::atomic<uint32_t> writeIdx{0U};
std::array<float, RingCapacity> ringBuffer{};

// ISR-only decimation accumulator
float decimAccum{0.0f};
uint32_t decimCount{0U};

// Main-loop analysis state
uint16_t referenceA4Hz{440U};
uint32_t lastAnalyzedWriteIdx{0U};
uint32_t lastValidMs{0U};
std::array<float, AnalysisSamples> frameBuf{};
std::array<float, MaxLag + 1U> cmndfBuf{};
std::array<float, 3> medianHist{{0.0f, 0.0f, 0.0f}};
size_t medianCount{0U};
float smoothedHz{0.0f};
Reading currentReading{};

float median3(float a, float b, float c) {
  if (a > b) {
    std::swap(a, b);
  }
  if (b > c) {
    std::swap(b, c);
  }
  if (a > b) {
    std::swap(a, b);
  }
  return b;
}

void resetMainState() {
  lastAnalyzedWriteIdx = writeIdx.load(std::memory_order_acquire);
  lastValidMs = 0U;
  medianCount = 0U;
  smoothedHz = 0.0f;
  currentReading = Reading{};
}

void updateReadingFromHz(float hz, uint32_t nowMs) {
  // 3-point median filter rejects occasional single-frame octave glitches.
  medianHist[0] = medianHist[1];
  medianHist[1] = medianHist[2];
  medianHist[2] = hz;
  if (medianCount < 3U) {
    ++medianCount;
  }

  const float filteredHz{
      (medianCount >= 3U) ? median3(medianHist[0], medianHist[1], medianHist[2])
                          : hz};

  // Smooth small jitter, but snap immediately on note changes (> ~4% jump).
  if (smoothedHz <= 0.0f ||
      std::fabs(filteredHz - smoothedHz) > (smoothedHz * 0.04f)) {
    smoothedHz = filteredHz;
  } else {
    smoothedHz = smoothedHz * 0.65f + filteredHz * 0.35f;
  }

  const float refHz{static_cast<float>(referenceA4Hz)};
  const float midiFloat{69.0f + 12.0f * std::log2(smoothedHz / refHz)};
  const int nearestMidi{static_cast<int>(std::floor(midiFloat + 0.5f))};
  const float cents{(midiFloat - static_cast<float>(nearestMidi)) * 100.0f};

  int noteIdx{nearestMidi % 12};
  if (noteIdx < 0) {
    noteIdx += 12;
  }
  const int octave{(nearestMidi / 12) - 1};

  currentReading.hasReading = true;
  currentReading.signalActive = true;
  currentReading.frequencyHz = smoothedHz;
  currentReading.cents = std::max(-50.0f, std::min(50.0f, cents));
  currentReading.inTune = (std::fabs(currentReading.cents) <= InTuneCentsThreshold);
  currentReading.noteIndex = static_cast<int8_t>(noteIdx);
  currentReading.octave = static_cast<int8_t>(octave);
  currentReading.noteName = NoteNames[static_cast<size_t>(noteIdx)];
  lastValidMs = nowMs;
}

float detectPitchYin() {
  // Remove DC offset and compute RMS energy.
  float sum{0.0f};
  for (size_t i = 0U; i < AnalysisSamples; ++i) {
    sum += frameBuf[i];
  }
  const float mean{sum / static_cast<float>(AnalysisSamples)};

  float sumSq{0.0f};
  for (size_t i = 0U; i < AnalysisSamples; ++i) {
    const float centered{frameBuf[i] - mean};
    frameBuf[i] = centered;
    sumSq += centered * centered;
  }
  const float rms{std::sqrt(sumSq / static_cast<float>(AnalysisSamples))};
  if (rms < RmsNoiseGate) {
    return 0.0f;
  }

  // YIN difference function + Cumulative Mean Normalized Difference Function.
  cmndfBuf[0] = 1.0f;
  float runningSum{0.0f};
  for (size_t tau = 1U; tau <= MaxLag; ++tau) {
    float diffSum{0.0f};
    for (size_t j = 0U; j < WindowSize; ++j) {
      const float d{frameBuf[j] - frameBuf[j + tau]};
      diffSum += d * d;
    }
    runningSum += diffSum;
    cmndfBuf[tau] = (runningSum > 1e-12f)
                        ? (diffSum * static_cast<float>(tau) / runningSum)
                        : 1.0f;
  }

  // Step 1: find first local minimum below YinThreshold.
  size_t bestTau{0U};
  for (size_t tau = MinLag; tau < MaxLag; ++tau) {
    if (cmndfBuf[tau] < YinThreshold) {
      while ((tau + 1U) < MaxLag && cmndfBuf[tau + 1U] < cmndfBuf[tau]) {
        ++tau;
      }
      bestTau = tau;
      break;
    }
  }

  // Step 2: fallback to global minimum if reasonably periodic.
  if (bestTau == 0U) {
    float minVal{YinFallbackMax};
    for (size_t tau = MinLag; tau < MaxLag; ++tau) {
      if (cmndfBuf[tau] < minVal) {
        minVal = cmndfBuf[tau];
        bestTau = tau;
      }
    }
  }

  if (bestTau == 0U) {
    return 0.0f;
  }

  // Parabolic interpolation around bestTau for sub-sample precision.
  float refinedTau{static_cast<float>(bestTau)};
  if (bestTau > 1U && bestTau < MaxLag) {
    const float s0{cmndfBuf[bestTau - 1U]};
    const float s1{cmndfBuf[bestTau]};
    const float s2{cmndfBuf[bestTau + 1U]};
    const float denom{2.0f * (s0 - 2.0f * s1 + s2)};
    if (std::fabs(denom) > 1e-9f) {
      const float delta{(s0 - s2) / denom};
      if (delta >= -1.0f && delta <= 1.0f) {
        refinedTau += delta;
      }
    }
  }

  if (refinedTau <= 0.0f) {
    return 0.0f;
  }
  return DecimatedRateHz / refinedTau;
}
} // namespace

void initialize() {
  activeFlag.store(false, std::memory_order_relaxed);
  muteAllowedFlag.store(false, std::memory_order_relaxed);
  mutePrefFlag.store(false, std::memory_order_relaxed);
  writeIdx.store(0U, std::memory_order_relaxed);
  ringBuffer.fill(0.0f);
  decimAccum = 0.0f;
  decimCount = 0U;
  referenceA4Hz = 440U;
  resetMainState();
}

void setActive(bool active, bool allowMute) {
  muteAllowedFlag.store(active && allowMute, std::memory_order_relaxed);
  const bool wasActive{activeFlag.load(std::memory_order_relaxed)};
  if (active == wasActive) {
    return;
  }
  if (active) {
    resetMainState();
    activeFlag.store(true, std::memory_order_release);
  } else {
    activeFlag.store(false, std::memory_order_release);
    resetMainState();
  }
}

bool isActive() { return activeFlag.load(std::memory_order_relaxed); }

void setMuteEnabled(bool mute) {
  mutePrefFlag.store(mute, std::memory_order_relaxed);
}

bool isMuteEnabled() { return mutePrefFlag.load(std::memory_order_relaxed); }

bool isOutputMuted() {
  return activeFlag.load(std::memory_order_relaxed) &&
         muteAllowedFlag.load(std::memory_order_relaxed) &&
         mutePrefFlag.load(std::memory_order_relaxed);
}

void setReferenceA4Hz(uint16_t hz) {
  if (hz < MinRefA4Hz) {
    hz = MinRefA4Hz;
  } else if (hz > MaxRefA4Hz) {
    hz = MaxRefA4Hz;
  }
  referenceA4Hz = hz;
}

uint16_t getReferenceA4Hz() { return referenceA4Hz; }

void pushAdcSample(float sample) {
  if (!activeFlag.load(std::memory_order_relaxed)) {
    decimAccum = 0.0f;
    decimCount = 0U;
    return;
  }

  decimAccum += sample;
  ++decimCount;
  if (decimCount >= DecimationFactor) {
    const float decimated{decimAccum * (1.0f / static_cast<float>(DecimationFactor))};
    decimAccum = 0.0f;
    decimCount = 0U;

    const uint32_t w{writeIdx.load(std::memory_order_relaxed)};
    ringBuffer[w & RingMask] = decimated;
    writeIdx.store(w + 1U, std::memory_order_release);
  }
}

void process(uint32_t nowMs) {
  if (!activeFlag.load(std::memory_order_relaxed)) {
    return;
  }

  const uint32_t currentWrite{writeIdx.load(std::memory_order_acquire)};
  if (currentWrite < AnalysisSamples) {
    return;
  }
  if ((currentWrite - lastAnalyzedWriteIdx) < AnalysisHopSamples) {
    return;
  }
  lastAnalyzedWriteIdx = currentWrite;

  const uint32_t startIdx{currentWrite - static_cast<uint32_t>(AnalysisSamples)};
  for (size_t i = 0U; i < AnalysisSamples; ++i) {
    frameBuf[i] = ringBuffer[(startIdx + static_cast<uint32_t>(i)) & RingMask];
  }

  const float hz{detectPitchYin()};
  if (hz >= 25.0f && hz <= 520.0f) {
    updateReadingFromHz(hz, nowMs);
  } else {
    currentReading.signalActive = false;
    if (currentReading.hasReading && (nowMs - lastValidMs) >= ReadingHoldMs) {
      currentReading = Reading{};
      medianCount = 0U;
      smoothedHz = 0.0f;
    }
  }
}

Reading getReading() { return currentReading; }
} // namespace PitchTuner
