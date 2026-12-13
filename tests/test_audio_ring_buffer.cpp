/**
 * @file test_audio_ring_buffer.cpp
 * @brief Unit tests for lock-free SPSC AudioRingBuffer.
 */

#include "audio/audio_ring_buffer.hpp"
#include "test_framework.hpp"
#include <array>
#include <cstdint>

TEST_CASE(ring_buffer_prebuffer_and_read_write) {
  AudioRingBuffer<int16_t, 64U> rb;
  std::array<int16_t, 16U> in{};
  std::array<int16_t, 16U> out{};

  // Below Size/2 (32 samples), read must return silence and keep data queued.
  for (size_t i = 0U; i < in.size(); ++i) {
    in[i] = static_cast<int16_t>(100 + i);
  }
  CHECK(rb.write(in.data(), in.size()) == 16U);
  CHECK(!rb.getIsReady());

  out.fill(999);
  rb.read(out.data(), out.size());
  for (int16_t s : out) {
    CHECK(s == 0);
  }
  CHECK(rb.getAvailableSamples() == 16U);
  CHECK(rb.getUnderrunCount() == 0U);

  // Reach pre-buffer threshold (32 samples): read unlocks and returns exact data.
  CHECK(rb.write(in.data(), in.size()) == 16U);
  rb.read(out.data(), out.size());
  CHECK(rb.getIsReady());
  for (size_t i = 0U; i < out.size(); ++i) {
    CHECK(out[i] == static_cast<int16_t>(100 + i));
  }
  CHECK(rb.getAvailableSamples() == 16U);
}

TEST_CASE(ring_buffer_overrun_preserves_stereo_alignment) {
  AudioRingBuffer<int16_t, 16U> rb;
  // Write 13 samples (odd) -> 3 free slots left. Next write of 6 must write
  // only 2 (even-aligned) so L/R pairs stay intact.
  std::array<int16_t, 13U> first{};
  for (size_t i = 0U; i < first.size(); ++i) {
    first[i] = static_cast<int16_t>(i + 1U);
  }
  CHECK(rb.write(first.data(), first.size()) == 13U);

  std::array<int16_t, 6U> second{{100, -100, 200, -200, 300, -300}};
  const size_t written = rb.write(second.data(), second.size());
  CHECK(written == 2U);
  CHECK(rb.getOverrunCount() == 1U);
  CHECK(rb.getAvailableSamples() == 15U);

  // Full capacity check
  AudioRingBuffer<int16_t, 16U> fullRb;
  std::array<int16_t, 16U> fullData{};
  CHECK(fullRb.write(fullData.data(), 16U) == 16U);
  CHECK(fullRb.write(second.data(), 4U) == 0U);
  CHECK(fullRb.getOverrunCount() == 1U);
}

TEST_CASE(ring_buffer_underrun_mutes_and_re_prebuffers) {
  AudioRingBuffer<int16_t, 32U> rb;
  std::array<int16_t, 16U> in{};
  in.fill(1234);
  CHECK(rb.write(in.data(), 16U) == 16U);

  // Drain all 16 samples -> ready, available == 0
  std::array<int16_t, 16U> out{};
  rb.read(out.data(), 16U);
  CHECK(rb.getIsReady());
  CHECK(out[0] == 1234);

  // Write 4 samples and try reading 8 -> underrun: outputs zeros, drops ready
  CHECK(rb.write(in.data(), 4U) == 4U);
  out.fill(777);
  rb.read(out.data(), 8U);
  for (size_t i = 0U; i < 8U; ++i) {
    CHECK(out[i] == 0);
  }
  CHECK(!rb.getIsReady());
  CHECK(rb.getUnderrunCount() == 1U);
  CHECK(rb.getAvailableSamples() == 0U);
}

TEST_CASE(ring_buffer_wraparound_integrity) {
  AudioRingBuffer<int16_t, 32U> rb;
  std::array<int16_t, 16U> block{};
  std::array<int16_t, 16U> out{};

  // Prime to ready threshold (16 samples)
  for (size_t i = 0U; i < 16U; ++i) {
    block[i] = static_cast<int16_t>(i);
  }
  CHECK(rb.write(block.data(), 16U) == 16U);

  // Perform 10 consecutive write/read cycles crossing power-of-2 boundary
  int16_t seq = 16;
  for (int iter = 0; iter < 10; ++iter) {
    rb.read(out.data(), 12U);
    for (size_t i = 0U; i < 12U; ++i) {
      CHECK(out[i] == static_cast<int16_t>(iter * 12 + static_cast<int>(i)));
    }
    for (size_t i = 0U; i < 12U; ++i) {
      block[i] = seq++;
    }
    CHECK(rb.write(block.data(), 12U) == 12U);
  }
  CHECK(rb.getOverrunCount() == 0U);
  CHECK(rb.getUnderrunCount() == 0U);
}
