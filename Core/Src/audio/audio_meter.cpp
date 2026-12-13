/**
 * @file audio_meter.cpp
 * @brief Lock-free 6-channel audio level meter implementation.
 */

#include "audio/audio_meter.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>

namespace AudioMeter {
namespace {
constexpr float MinDb{-48.0f};
constexpr float FloorDb{-60.0f};
constexpr float ClipThresholdLinear{0.995f};
constexpr float LevelReleaseDbPerSec{38.0f};
constexpr float PeakFallDbPerSec{22.0f};
constexpr uint32_t PeakHoldMs{700U};
constexpr uint32_t ClipHoldMs{1500U};

struct ChannelState {
  std::atomic<uint16_t> isrPeakQ15{0U};
  std::atomic<bool> isrClipped{false};

  float levelDb{FloorDb};
  float peakDb{FloorDb};
  uint32_t peakHoldRemainMs{0U};
  uint32_t clipRemainMs{0U};
};

std::array<ChannelState, ChannelCount> channels{};
uint32_t lastUpdateMs{0U};
bool initialized{false};

float dbToNorm(float db) {
  if (db <= MinDb) {
    return 0.0f;
  }
  if (db >= 0.0f) {
    return 1.0f;
  }
  return (db - MinDb) / (0.0f - MinDb);
}

float linearToDb(float linear) {
  if (linear <= 0.0005f) {
    return FloorDb;
  }
  const float db{20.0f * std::log10(linear)};
  return std::max(FloorDb, std::min(0.0f, db));
}
} // namespace

void initialize() {
  for (auto &ch : channels) {
    ch.isrPeakQ15.store(0U, std::memory_order_relaxed);
    ch.isrClipped.store(false, std::memory_order_relaxed);
    ch.levelDb = FloorDb;
    ch.peakDb = FloorDb;
    ch.peakHoldRemainMs = 0U;
    ch.clipRemainMs = 0U;
  }
  lastUpdateMs = 0U;
  initialized = false;
}

void submitBlockPeak(Channel ch, float peakLinear) {
  const size_t idx{static_cast<size_t>(ch)};
  if (idx >= ChannelCount) {
    return;
  }

  auto &state{channels[idx]};
  if (peakLinear >= ClipThresholdLinear) {
    state.isrClipped.store(true, std::memory_order_relaxed);
  }

  const float clamped{(peakLinear > 1.0f)   ? 1.0f
                      : (peakLinear < 0.0f) ? 0.0f
                                            : peakLinear};
  const uint16_t valQ15{static_cast<uint16_t>(clamped * 32767.0f)};

  uint16_t prev{state.isrPeakQ15.load(std::memory_order_relaxed)};
  while (valQ15 > prev &&
         !state.isrPeakQ15.compare_exchange_weak(
             prev, valQ15, std::memory_order_relaxed)) {
  }
}

void update(uint32_t nowMs) {
  if (!initialized) {
    lastUpdateMs = nowMs;
    initialized = true;
  }

  const uint32_t dtMs{nowMs - lastUpdateMs};
  lastUpdateMs = nowMs;
  const float dtSec{std::min(static_cast<float>(dtMs) * 0.001f, 0.2f)};

  for (auto &state : channels) {
    const uint16_t peakQ15{
        state.isrPeakQ15.exchange(0U, std::memory_order_relaxed)};
    const bool clipped{
        state.isrClipped.exchange(false, std::memory_order_relaxed)};

    const float instantDb{linearToDb(static_cast<float>(peakQ15) / 32767.0f)};

    if (instantDb >= state.levelDb) {
      state.levelDb = instantDb;
    } else {
      state.levelDb =
          std::max(instantDb, state.levelDb - LevelReleaseDbPerSec * dtSec);
      if (state.levelDb < FloorDb) {
        state.levelDb = FloorDb;
      }
    }

    if (instantDb >= state.peakDb) {
      state.peakDb = instantDb;
      state.peakHoldRemainMs = PeakHoldMs;
    } else if (state.peakHoldRemainMs > dtMs) {
      state.peakHoldRemainMs -= dtMs;
    } else {
      state.peakHoldRemainMs = 0U;
      state.peakDb =
          std::max(state.levelDb, state.peakDb - PeakFallDbPerSec * dtSec);
    }

    if (clipped) {
      state.clipRemainMs = ClipHoldMs;
    } else if (state.clipRemainMs > dtMs) {
      state.clipRemainMs -= dtMs;
    } else {
      state.clipRemainMs = 0U;
    }
  }
}

DisplayValue getDisplay(Channel ch) {
  const size_t idx{static_cast<size_t>(ch)};
  if (idx >= ChannelCount) {
    return DisplayValue{};
  }
  const auto &state{channels[idx]};
  DisplayValue out{};
  out.levelNorm = dbToNorm(state.levelDb);
  out.peakNorm = dbToNorm(state.peakDb);
  out.levelDb = state.levelDb;
  out.clipping = (state.clipRemainMs > 0U);
  return out;
}

bool isAnyClipping() {
  for (const auto &state : channels) {
    if (state.clipRemainMs > 0U) {
      return true;
    }
  }
  return false;
}
} // namespace AudioMeter
