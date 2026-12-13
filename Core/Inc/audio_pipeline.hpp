/**
 * @file audio_pipeline.hpp
 * @brief Real-time 1 ms audio block processing and mixing pipeline.
 */

#pragma once

#include <cstdint>

namespace AudioPipeline {
/** @brief Selectable audio source routed to the USB Microphone (IN) stream. */
enum class RecordSource : uint8_t {
  AdcPostFx = 0U,     ///< ADC instrument input after FX chain (default)
  MasterLoopback = 1U ///< Post-mix master output (loopback, future option)
};

/** @brief ADC analog input channel routing mode. */
enum class InputMode : uint8_t {
  Mono = 0U,  ///< Independent mono inputs (In 1 + In 2 summed to center)
  Stereo = 1U ///< Linked stereo input (In 1 -> L, In 2 -> R with shared gain)
};

/**
 * @brief Process the first half of the double-buffered SAI4 DMA block.
 */
void onMainAdcHalfComplete();

/**
 * @brief Process the second half of the double-buffered SAI4 DMA block.
 */
void onMainAdcFullComplete();

/** @brief Set the audio source routed to USB Microphone (IN). */
void setRecordSource(RecordSource source);

/** @brief Get the currently selected USB Microphone (IN) source. */
RecordSource getRecordSource();

/** @brief Set analog ADC input routing mode (Mono or Stereo). */
void setInputMode(InputMode mode);

/** @brief Get current analog ADC input routing mode. */
InputMode getInputMode();
} // namespace AudioPipeline
