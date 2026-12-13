/**
 * @file pitch_tuner.hpp
 * @brief Bass-capable chromatic YIN pitch tuner (5-string B0 30.87 Hz+).
 */

#pragma once

#include <cstdint>

namespace PitchTuner {
/** @brief Chromatic tuner readout for the OLED UI. */
struct Reading {
  bool hasReading{false};    ///< True while a valid note is displayed/held
  bool signalActive{false};  ///< True when live input exceeds noise gate
  bool inTune{false};        ///< True when |cents| <= 3.0
  float frequencyHz{0.0f};   ///< Detected fundamental frequency in Hz
  float cents{0.0f};         ///< Deviation from nearest note [-50.0, +50.0]
  int8_t noteIndex{0};       ///< 0=C, 1=C#, ..., 11=B
  int8_t octave{0};          ///< Scientific octave (E1 -> 1, B0 -> 0)
  const char *noteName{"-"}; ///< Short note name ("C", "C#", ...)
};

/** @brief Initialize tuner buffers and defaults (A4 = 440 Hz). */
void initialize();

/**
 * @brief Enable or disable tuner audio capture & processing.
 * @param active True when TUNE screen is active or previewed; false incurs zero CPU.
 * @param allowMute True only when TUNE tab is committed (false during tab preview).
 */
void setActive(bool active, bool allowMute = true);

/** @brief Return true if tuner capture is currently enabled. */
bool isActive();

/**
 * @brief Configure whether entering TUNE mutes the instrument path.
 */
void setMuteEnabled(bool mute);

/** @brief Get configured tune-mute preference. */
bool isMuteEnabled();

/**
 * @brief Return true when the audio pipeline should mute ADC instrument output.
 * Only active when both tuner screen is active and mute is enabled.
 */
bool isOutputMuted();

/** @brief Set reference A4 pitch in Hz (clamped to [438, 445]). */
void setReferenceA4Hz(uint16_t hz);

/** @brief Get reference A4 pitch in Hz. */
uint16_t getReferenceA4Hz();

/**
 * @brief Push one raw 48 kHz ADC sample from the audio ISR (lock-free).
 * Returns immediately in 1 atomic load when tuner is inactive.
 */
void pushAdcSample(float sample);

/**
 * @brief Run YIN pitch detection in the main loop when new samples arrive.
 * @param nowMs Current system tick in milliseconds (HAL_GetTick).
 */
void process(uint32_t nowMs);

/** @brief Get the latest smoothed tuner reading (main loop). */
Reading getReading();
} // namespace PitchTuner
