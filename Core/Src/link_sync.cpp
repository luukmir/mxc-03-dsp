/**
 * @file link_sync.cpp
 * @brief Dual-channel I2S LinkSync receiver handshake and fade-in implementation.
 */

#include "link_sync.hpp"
#include "main.h"
#include <algorithm>

namespace LinkSync {
State gFrontState{};
State gRearState{};
State &gState{gFrontState};

namespace {
struct ChannelBinding {
  State *state;
  std::array<int32_t, AudioConfig::DMABufferSize> *rxBuffer;
  GPIO_TypeDef *readyOutPort;
  uint16_t readyOutPin;
  GPIO_TypeDef *readyInPort;
  uint16_t readyInPin;
};

ChannelBinding bindingFor(Channel ch) {
  if (ch == Channel::Rear) {
    return ChannelBinding{&gRearState,
                          &rearUSBRxBuffer,
                          H723_REAR_READY_OUT_GPIO_Port,
                          H723_REAR_READY_OUT_Pin,
                          F411_REAR_READY_IN_GPIO_Port,
                          F411_REAR_READY_IN_Pin};
  }
  return ChannelBinding{&gFrontState,
                        &frontUSBRxBuffer,
                        H723_READY_OUT_GPIO_Port,
                        H723_READY_OUT_Pin,
                        F411_READY_IN_GPIO_Port,
                        F411_READY_IN_Pin};
}

void setH723Ready(const ChannelBinding &b, bool active) {
  HAL_GPIO_WritePin(b.readyOutPort, b.readyOutPin,
                    active ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool isF411ReadyAsserted(const ChannelBinding &b) {
  return HAL_GPIO_ReadPin(b.readyInPort, b.readyInPin) == GPIO_PIN_SET;
}

void clearLockState(const ChannelBinding &b) {
  b.state->stableBlocks = 0U;
  b.state->readyWaitBlocks = 0U;
  b.state->readyAsserted = 0U;
  b.state->lockAcquired = 0U;
  b.state->fadeFrameIndex = 0U;
  b.state->fadeActive = 0U;
  setH723Ready(b, false);
}

void clearRxBuffer(const ChannelBinding &b) {
  std::fill(b.rxBuffer->begin(), b.rxBuffer->end(), 0);
}

bool isDummyPatternStable(const ChannelBinding &b, uint32_t start) {
  const uint32_t maxWords = AudioConfig::DMABufferSize - start;
  const uint32_t wordsToCheck =
      (LockCheckWords < maxWords) ? LockCheckWords : maxWords;

  for (uint32_t i = 0U; i + 1U < wordsToCheck; i += 2U) {
    const uint16_t leftSample =
        static_cast<uint16_t>((*b.rxBuffer)[start + i] & 0xFFFF);
    const uint16_t rightSample =
        static_cast<uint16_t>((*b.rxBuffer)[start + i + 1U] & 0xFFFF);
    if (leftSample != DummyPatternLeft || rightSample != DummyPatternRight) {
      return false;
    }
  }

  return true;
}

bool hasAnyDummyPatternPair(const ChannelBinding &b, uint32_t start) {
  const uint32_t maxWords = AudioConfig::DMABufferSize - start;
  const uint32_t wordsToCheck =
      (AudioConfig::SamplesPerBlock < maxWords) ? AudioConfig::SamplesPerBlock
                                                : maxWords;

  for (uint32_t i = 0U; i + 1U < wordsToCheck; i += 2U) {
    const uint16_t leftSample =
        static_cast<uint16_t>((*b.rxBuffer)[start + i] & 0xFFFF);
    const uint16_t rightSample =
        static_cast<uint16_t>((*b.rxBuffer)[start + i + 1U] & 0xFFFF);
    if (leftSample == DummyPatternLeft && rightSample == DummyPatternRight) {
      return true;
    }
  }

  return false;
}

void pollDisconnectChannel(Channel ch) {
  const ChannelBinding b{bindingFor(ch)};
  const bool isReadyNow = isF411ReadyAsserted(b);
  if (!isReadyNow) {
    if (b.state->f411ReadyWasAsserted != 0U) {
      clearRxBuffer(b);
    }

    if (b.state->lockAcquired != 0U || b.state->readyAsserted != 0U ||
        b.state->stableBlocks != 0U) {
      clearLockState(b);
    }
  }
  b.state->f411ReadyWasAsserted = isReadyNow ? 1U : 0U;
}
} // namespace

void initialize() {
  for (Channel ch : {Channel::Front, Channel::Rear}) {
    const ChannelBinding b{bindingFor(ch)};
    clearLockState(b);
    b.state->f411ReadyWasAsserted = 0U;
  }
}

void syncInitialReadyState() {
  for (Channel ch : {Channel::Front, Channel::Rear}) {
    const ChannelBinding b{bindingFor(ch)};
    b.state->f411ReadyWasAsserted = isF411ReadyAsserted(b) ? 1U : 0U;
  }
}

void pollDisconnect() {
  pollDisconnectChannel(Channel::Front);
  pollDisconnectChannel(Channel::Rear);
}

void onBlockReceived(Channel ch, uint32_t start) {
  const ChannelBinding b{bindingFor(ch)};
  if (!isF411ReadyAsserted(b)) {
    clearLockState(b);
    return;
  }

  if (b.state->lockAcquired != 0U) {
    return;
  }

  if (b.state->readyAsserted != 0U) {
    // Wait until F411 has switched out of the dummy sync pattern completely
    // so no dummy DC samples leak into the fade-in start.
    if (!hasAnyDummyPatternPair(b, start)) {
      b.state->readyWaitBlocks = 0U;
      b.state->fadeFrameIndex = 0U;
      b.state->fadeActive = 1U;
      b.state->lockAcquired = 1U;
    } else {
      ++b.state->readyWaitBlocks;
      if (b.state->readyWaitBlocks >= ReadyDrainTimeoutBlocks) {
        // Recover cleanly if peer missed READY edge during reset/hotplug.
        clearLockState(b);
      }
    }
    return;
  }

  if (isDummyPatternStable(b, start)) {
    if (b.state->stableBlocks < StableBlocksRequired) {
      ++b.state->stableBlocks;
    }
  } else {
    b.state->stableBlocks = 0U;
  }

  if (b.state->stableBlocks >= StableBlocksRequired) {
    b.state->readyAsserted = 1U;
    setH723Ready(b, true);
  }
}

void onFrontUsbBlockReceived(uint32_t start) {
  onBlockReceived(Channel::Front, start);
}

void onRearUsbBlockReceived(uint32_t start) {
  onBlockReceived(Channel::Rear, start);
}

bool isLocked(Channel ch) { return bindingFor(ch).state->lockAcquired != 0U; }

bool isFrontUsbLocked() { return isLocked(Channel::Front); }

bool isRearUsbLocked() { return isLocked(Channel::Rear); }

float32_t consumeFadeGain(Channel ch) {
  State &st{*bindingFor(ch).state};
  if (st.fadeActive == 0U) {
    return 1.0f;
  }

  if (st.fadeFrameIndex < UsbFadeInFrames) {
    const float32_t gain = static_cast<float32_t>(st.fadeFrameIndex) /
                           static_cast<float32_t>(UsbFadeInFrames);
    ++st.fadeFrameIndex;
    return gain;
  }

  st.fadeActive = 0U;
  return 1.0f;
}
} // namespace LinkSync
