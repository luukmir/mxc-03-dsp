/**
 * @file test_link_sync.cpp
 * @brief Unit tests for H723 I2S LinkSync receiver handshake and fade-in.
 */

#include "audio_system.hpp"
#include "link_sync.hpp"
#include "main.h"
#include "test_framework.hpp"

namespace {
void fillFrontHalf(uint32_t start, uint16_t leftWord, uint16_t rightWord) {
  for (uint32_t i = 0U; i + 1U < AudioConfig::SamplesPerBlock; i += 2U) {
    frontUSBRxBuffer[start + i] = static_cast<int32_t>(leftWord);
    frontUSBRxBuffer[start + i + 1U] = static_cast<int32_t>(rightWord);
  }
}
} // namespace

TEST_CASE(linksync_locks_after_8_blocks_and_fades_in_cleanly) {
  MockHal::reset();
  frontUSBRxBuffer.fill(0);
  LinkSync::initialize();

  MockHal::f411ReadyIn() = GPIO_PIN_SET;
  LinkSync::syncInitialReadyState();

  fillFrontHalf(0U, LinkSync::DummyPatternLeft, LinkSync::DummyPatternRight);

  // First 7 consecutive valid blocks must not assert H723_READY_OUT yet
  for (uint32_t i = 0U; i < LinkSync::StableBlocksRequired - 1U; ++i) {
    LinkSync::onFrontUsbBlockReceived(0U);
    CHECK(MockHal::h723ReadyOut() == GPIO_PIN_RESET);
    CHECK(!LinkSync::isFrontUsbLocked());
  }

  // 8th valid block asserts H723_READY_OUT, but lock waits until dummy clears
  LinkSync::onFrontUsbBlockReceived(0U);
  CHECK(MockHal::h723ReadyOut() == GPIO_PIN_SET);
  CHECK(!LinkSync::isFrontUsbLocked());

  // Still receiving dummy pattern -> still not locked
  LinkSync::onFrontUsbBlockReceived(0U);
  CHECK(!LinkSync::isFrontUsbLocked());

  // F411 switches to real audio -> lock acquired and 20 ms fade-in starts
  fillFrontHalf(0U, 0x1234U, 0x5678U);
  LinkSync::onFrontUsbBlockReceived(0U);
  CHECK(LinkSync::isFrontUsbLocked());

  float32_t prevGain = -1.0f;
  for (uint32_t f = 0U; f < LinkSync::FrontUsbFadeInFrames; ++f) {
    const float32_t g = LinkSync::consumeFadeGain();
    CHECK(g >= 0.0f && g <= 1.0f);
    CHECK(g > prevGain);
    prevGain = g;
  }
  // After ramp finishes, gain stays unity
  CHECK_NEAR(LinkSync::consumeFadeGain(), 1.0f, 1e-6);
  CHECK_NEAR(LinkSync::consumeFadeGain(), 1.0f, 1e-6);
}

TEST_CASE(linksync_rejects_lr_swap_bit_shift_and_interrupted_patterns) {
  MockHal::reset();
  frontUSBRxBuffer.fill(0);
  LinkSync::initialize();
  MockHal::f411ReadyIn() = GPIO_PIN_SET;

  // L/R swapped pattern must never accumulate stable blocks
  fillFrontHalf(0U, LinkSync::DummyPatternRight, LinkSync::DummyPatternLeft);
  for (int i = 0; i < 12; ++i) {
    LinkSync::onFrontUsbBlockReceived(0U);
  }
  CHECK(MockHal::h723ReadyOut() == GPIO_PIN_RESET);
  CHECK(!LinkSync::isFrontUsbLocked());

  // 1-bit shifted pattern must never lock
  fillFrontHalf(0U, static_cast<uint16_t>(LinkSync::DummyPatternLeft << 1U),
                static_cast<uint16_t>(LinkSync::DummyPatternRight << 1U));
  for (int i = 0; i < 12; ++i) {
    LinkSync::onFrontUsbBlockReceived(0U);
  }
  CHECK(MockHal::h723ReadyOut() == GPIO_PIN_RESET);
  CHECK(!LinkSync::isFrontUsbLocked());

  // 7 valid blocks followed by 1 invalid block resets counter
  fillFrontHalf(0U, LinkSync::DummyPatternLeft, LinkSync::DummyPatternRight);
  for (uint32_t i = 0U; i < LinkSync::StableBlocksRequired - 1U; ++i) {
    LinkSync::onFrontUsbBlockReceived(0U);
  }
  fillFrontHalf(0U, 0x0000U, 0x0000U);
  LinkSync::onFrontUsbBlockReceived(0U);
  fillFrontHalf(0U, LinkSync::DummyPatternLeft, LinkSync::DummyPatternRight);
  LinkSync::onFrontUsbBlockReceived(0U);
  CHECK(MockHal::h723ReadyOut() == GPIO_PIN_RESET);
  CHECK(LinkSync::gState.stableBlocks == 1U);
}

TEST_CASE(linksync_disconnect_clears_buffer_and_unlocks) {
  MockHal::reset();
  frontUSBRxBuffer.fill(0);
  LinkSync::initialize();
  MockHal::f411ReadyIn() = GPIO_PIN_SET;
  LinkSync::syncInitialReadyState();

  fillFrontHalf(0U, LinkSync::DummyPatternLeft, LinkSync::DummyPatternRight);
  for (uint32_t i = 0U; i < LinkSync::StableBlocksRequired; ++i) {
    LinkSync::onFrontUsbBlockReceived(0U);
  }
  fillFrontHalf(0U, 0x4321U, 0x8765U);
  LinkSync::onFrontUsbBlockReceived(0U);
  CHECK(LinkSync::isFrontUsbLocked());

  // Simulate F411 disconnect
  MockHal::f411ReadyIn() = GPIO_PIN_RESET;
  LinkSync::pollDisconnect();

  CHECK(!LinkSync::isFrontUsbLocked());
  CHECK(MockHal::h723ReadyOut() == GPIO_PIN_RESET);
  for (int32_t sample : frontUSBRxBuffer) {
    CHECK(sample == 0);
  }
}
