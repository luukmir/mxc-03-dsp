/**
 * @file settings_storage.cpp
 * @brief STM32H723 internal Flash Sector 7 log-structured settings storage
 *        with 3-second debounced auto-save and boot-time compaction.
 */

#include "settings_storage.hpp"
#include "audio/audio_pipeline.hpp"
#include "audio/audio_system.hpp"
#include "audio/pitch_tuner.hpp"
#include "fx/effects_chain.hpp"
#include "stm32h7xx_hal.h"
#include <cmath>
#include <cstddef>
#include <cstring>

namespace SettingsStorage {
namespace {
constexpr uint32_t StorageBaseAddr{0x080E0000UL};
constexpr uint32_t StorageSectorSize{128UL * 1024UL};
constexpr uint32_t StorageSectorIndex{FLASH_SECTOR_7};
constexpr size_t FlashWordBytes{32U}; // STM32H7 256-bit Flash Word

constexpr uint32_t RecordMagic{0x3343584DUL}; // "MXC3"
constexpr uint16_t RecordVersion{2U};
constexpr size_t MaxSavedFxSlots{5U};
constexpr size_t MaxSavedFxParams{6U};

constexpr uint32_t AutoSaveDebounceMs{3000U};
constexpr uint32_t BootCompactionThreshold{600U};

struct alignas(32) SettingsRecord {
  uint32_t magic;
  uint16_t version;
  uint16_t payloadBytes;
  uint32_t sequence;

  float gainAdcLeft;
  float gainAdcRight;
  float gainMainUsb;
  float gainFrontUsb;
  float gainRearUsb;
  float gainMaster;

  uint8_t inputMode;
  uint8_t recordSource;
  uint8_t tunerMute;
  uint8_t fxBypassMask;
  uint16_t tunerRefA4Hz;
  uint16_t reserved0;

  float fxParams[MaxSavedFxSlots][MaxSavedFxParams];
  uint8_t fxSlotIds[MaxSavedFxSlots];
  uint8_t reserved1[3];
  uint32_t reserved[4];
  uint32_t crc32;
};

static_assert(sizeof(SettingsRecord) == 192U,
              "SettingsRecord must be 192 bytes (6 H7 flash words)");
static_assert((sizeof(SettingsRecord) % FlashWordBytes) == 0U,
              "SettingsRecord must align to 32-byte H7 flash word");
static_assert(MaxSavedFxSlots >= FX::MaxChainCount,
              "MaxSavedFxSlots must cover FX::MaxChainCount");

constexpr uint32_t SlotCount{StorageSectorSize / sizeof(SettingsRecord)}; // 682

uint32_t nextFreeSlot{0U};
uint32_t lastSequence{0U};
bool validSettingsExist{false};
SettingsRecord lastPersistedRecord{};

// Auto-save debounce state (main-loop only)
bool autoSaveDirty{false};
uint32_t autoSaveDeadlineMs{0U};

uint32_t computeCrc32(const uint8_t *data, size_t len) {
  uint32_t crc{0xFFFFFFFFUL};
  for (size_t i = 0U; i < len; ++i) {
    crc ^= static_cast<uint32_t>(data[i]);
    for (int bit = 0; bit < 8; ++bit) {
      const uint32_t mask{
          static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1UL)))};
      crc = (crc >> 1U) ^ (0xEDB88320UL & mask);
    }
  }
  return ~crc;
}

uint32_t computeRecordCrc(const SettingsRecord &rec) {
  return computeCrc32(reinterpret_cast<const uint8_t *>(&rec),
                      sizeof(SettingsRecord) - sizeof(uint32_t));
}

bool sameSettingsPayload(const SettingsRecord &a, const SettingsRecord &b) {
  constexpr size_t PayloadOffset{offsetof(SettingsRecord, gainAdcLeft)};
  constexpr size_t PayloadSize{offsetof(SettingsRecord, crc32) - PayloadOffset};
  const auto *pa{reinterpret_cast<const uint8_t *>(&a) + PayloadOffset};
  const auto *pb{reinterpret_cast<const uint8_t *>(&b) + PayloadOffset};
  return std::memcmp(pa, pb, PayloadSize) == 0;
}

bool isSlotErased(uint32_t slotIndex) {
  const auto *words{reinterpret_cast<const uint32_t *>(
      StorageBaseAddr + slotIndex * sizeof(SettingsRecord))};
  constexpr size_t WordCount{sizeof(SettingsRecord) / sizeof(uint32_t)};
  for (size_t i = 0U; i < WordCount; ++i) {
    if (words[i] != 0xFFFFFFFFUL) {
      return false;
    }
  }
  return true;
}

bool isRecordValid(const SettingsRecord &rec) {
  if (rec.magic != RecordMagic || rec.version != RecordVersion ||
      rec.payloadBytes != static_cast<uint16_t>(sizeof(SettingsRecord))) {
    return false;
  }
  return rec.crc32 == computeRecordCrc(rec);
}

float sanitizeGain(float v, float fallback) {
  if (v != v) {
    return fallback;
  }
  return Mixer::clampGain(v);
}

void captureCurrentState(SettingsRecord &rec, uint32_t seq) {
  std::memset(&rec, 0, sizeof(rec));
  rec.magic = RecordMagic;
  rec.version = RecordVersion;
  rec.payloadBytes = static_cast<uint16_t>(sizeof(SettingsRecord));
  rec.sequence = seq;

  rec.gainAdcLeft = Mixer::clampGain(Mixer::param.gainADCLeft);
  rec.gainAdcRight = Mixer::clampGain(Mixer::param.gainADCRight);
  rec.gainMainUsb = Mixer::clampGain(Mixer::param.gainMainUSB);
  rec.gainFrontUsb = Mixer::clampGain(Mixer::param.gainFrontUSB);
  rec.gainRearUsb = Mixer::clampGain(Mixer::param.gainRearUSB);
  rec.gainMaster = Mixer::clampGain(Mixer::param.gainMaster);

  rec.inputMode = static_cast<uint8_t>(AudioPipeline::getInputMode());
  rec.recordSource = static_cast<uint8_t>(AudioPipeline::getRecordSource());
  rec.tunerMute = PitchTuner::isMuteEnabled() ? 1U : 0U;
  rec.tunerRefA4Hz = PitchTuner::getReferenceA4Hz();

  uint8_t bypassMask{0U};
  for (size_t s = 0U; s < FX::MaxChainCount; ++s) {
    rec.fxSlotIds[s] = static_cast<uint8_t>(FX::getSlotEffectId(s));
    if (FX::isBypassedEffect(s)) {
      bypassMask = static_cast<uint8_t>(bypassMask | (1U << s));
    }
    Effector *fx{FX::getEffect(s)};
    if (fx != nullptr) {
      const size_t pCount{
          (fx->paramCount() < MaxSavedFxParams) ? fx->paramCount()
                                                : MaxSavedFxParams};
      for (size_t p = 0U; p < pCount; ++p) {
        rec.fxParams[s][p] = fx->getParam(p);
      }
    }
  }
  rec.fxBypassMask = bypassMask;
  rec.crc32 = computeRecordCrc(rec);
}

void applyRecord(const SettingsRecord &rec) {
  const Mixer::Parameter defaults{};
  Mixer::param.gainADCLeft = sanitizeGain(rec.gainAdcLeft, defaults.gainADCLeft);
  Mixer::param.gainADCRight =
      sanitizeGain(rec.gainAdcRight, defaults.gainADCRight);
  Mixer::param.gainMainUSB = sanitizeGain(rec.gainMainUsb, defaults.gainMainUSB);
  Mixer::param.gainFrontUSB =
      sanitizeGain(rec.gainFrontUsb, defaults.gainFrontUSB);
  Mixer::param.gainRearUSB = sanitizeGain(rec.gainRearUsb, defaults.gainRearUSB);
  Mixer::param.gainMaster = sanitizeGain(rec.gainMaster, defaults.gainMaster);

  AudioPipeline::setInputMode(
      (rec.inputMode == static_cast<uint8_t>(AudioPipeline::InputMode::Stereo))
          ? AudioPipeline::InputMode::Stereo
          : AudioPipeline::InputMode::Mono);

  AudioPipeline::setRecordSource(
      (rec.recordSource ==
       static_cast<uint8_t>(AudioPipeline::RecordSource::MasterLoopback))
          ? AudioPipeline::RecordSource::MasterLoopback
          : AudioPipeline::RecordSource::AdcPostFx);

  PitchTuner::setReferenceA4Hz(rec.tunerRefA4Hz);
  PitchTuner::setMuteEnabled(rec.tunerMute != 0U);

  // Detach all slots first so reordered effect IDs cannot collide during restore.
  for (size_t s = 0U; s < FX::MaxChainCount; ++s) {
    FX::setSlotEffect(s, FX::EffectId::None);
  }
  for (size_t s = 0U; s < FX::MaxChainCount; ++s) {
    const uint8_t rawId{rec.fxSlotIds[s]};
    if (rawId < static_cast<uint8_t>(FX::EffectId::Count)) {
      FX::setSlotEffect(s, static_cast<FX::EffectId>(rawId));
    }
  }

  for (size_t s = 0U; s < FX::MaxChainCount; ++s) {
    Effector *fx{FX::getEffect(s)};
    if (fx == nullptr) {
      FX::setBypass(s, true);
      continue;
    }

    const size_t pCount{
        (fx->paramCount() < MaxSavedFxParams) ? fx->paramCount()
                                              : MaxSavedFxParams};
    for (size_t p = 0U; p < pCount; ++p) {
      const float val{rec.fxParams[s][p]};
      if (val == val) {
        fx->setParam(p, val);
      }
    }

    const bool bypassed{((rec.fxBypassMask >> s) & 1U) != 0U};
    FX::setBypass(s, bypassed);
  }
}

bool eraseSector7Safe() {
  // Silence monitor DMA output buffer before stalling XIP during 128 KB erase.
  monitorTxBuffer.fill(0);

  if (HAL_FLASH_Unlock() != HAL_OK) {
    return false;
  }
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

  FLASH_EraseInitTypeDef eraseInit{};
  eraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
  eraseInit.Banks = FLASH_BANK_1;
  eraseInit.Sector = StorageSectorIndex;
  eraseInit.NbSectors = 1U;
  eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;

  uint32_t sectorError{0U};
  const HAL_StatusTypeDef status{HAL_FLASHEx_Erase(&eraseInit, &sectorError)};
  HAL_FLASH_Lock();

  if (status != HAL_OK || sectorError != 0xFFFFFFFFUL) {
    return false;
  }

  nextFreeSlot = 0U;
  return true;
}

bool programRecordAtSlot(uint32_t slotIndex, const SettingsRecord &rec) {
  if (slotIndex >= SlotCount) {
    return false;
  }

  const uint32_t dstBase{StorageBaseAddr + slotIndex * sizeof(SettingsRecord)};
  const auto *srcBytes{reinterpret_cast<const uint8_t *>(&rec)};

  if (HAL_FLASH_Unlock() != HAL_OK) {
    return false;
  }
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

  bool ok{true};
  constexpr size_t NumFlashWords{sizeof(SettingsRecord) / FlashWordBytes};
  for (size_t w = 0U; w < NumFlashWords; ++w) {
    const uint32_t dstAddr{dstBase + static_cast<uint32_t>(w * FlashWordBytes)};
    const uint32_t srcAddr{
        reinterpret_cast<uint32_t>(srcBytes + w * FlashWordBytes)};
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, dstAddr, srcAddr) !=
        HAL_OK) {
      ok = false;
      break;
    }
  }

  HAL_FLASH_Lock();
  if (!ok) {
    return false;
  }

  return std::memcmp(reinterpret_cast<const void *>(dstBase), &rec,
                     sizeof(SettingsRecord)) == 0;
}
} // namespace

bool loadAndApply() {
  SettingsRecord newest{};
  bool found{false};
  uint32_t scanEnd{0U};

  for (uint32_t slot = 0U; slot < SlotCount; ++slot) {
    if (isSlotErased(slot)) {
      scanEnd = slot;
      break;
    }
    scanEnd = slot + 1U;

    SettingsRecord candidate{};
    std::memcpy(&candidate,
                reinterpret_cast<const void *>(StorageBaseAddr +
                                               slot * sizeof(SettingsRecord)),
                sizeof(SettingsRecord));
    if (isRecordValid(candidate)) {
      if (!found || candidate.sequence >= newest.sequence) {
        newest = candidate;
        found = true;
      }
    }
  }

  nextFreeSlot = scanEnd;
  autoSaveDirty = false;

  if (found) {
    lastSequence = newest.sequence;
    lastPersistedRecord = newest;
    validSettingsExist = true;
    applyRecord(newest);

    // Compact Sector 7 at boot (before audio DMA starts) so runtime auto-save
    // never needs to trigger a blocking 128 KB sector erase during playback.
    if (nextFreeSlot >= BootCompactionThreshold) {
      if (eraseSector7Safe()) {
        if (programRecordAtSlot(0U, newest)) {
          nextFreeSlot = 1U;
        }
      }
    }
    return true;
  }

  lastSequence = 0U;
  validSettingsExist = false;
  captureCurrentState(lastPersistedRecord, 0U);
  return false;
}

void markDirty(uint32_t nowMs) {
  autoSaveDirty = true;
  autoSaveDeadlineMs = nowMs + AutoSaveDebounceMs;
}

void pollAutoSave(uint32_t nowMs) {
  if (!autoSaveDirty) {
    return;
  }
  if (static_cast<int32_t>(nowMs - autoSaveDeadlineMs) < 0) {
    return;
  }

  autoSaveDirty = false;

  alignas(32) SettingsRecord rec{};
  const uint32_t nextSeq{lastSequence + 1U};
  captureCurrentState(rec, nextSeq);

  // Skip Flash write if user returned settings back to the last saved state.
  if (validSettingsExist && sameSettingsPayload(rec, lastPersistedRecord)) {
    return;
  }

  if (nextFreeSlot >= SlotCount || !isSlotErased(nextFreeSlot)) {
    if (!eraseSector7Safe()) {
      return;
    }
  }

  if (programRecordAtSlot(nextFreeSlot, rec)) {
    lastSequence = nextSeq;
    lastPersistedRecord = rec;
    ++nextFreeSlot;
    validSettingsExist = true;
  }
}

bool saveCurrent() {
  autoSaveDirty = false;

  if (nextFreeSlot >= SlotCount || !isSlotErased(nextFreeSlot)) {
    if (!eraseSector7Safe()) {
      return false;
    }
  }

  alignas(32) SettingsRecord rec{};
  const uint32_t nextSeq{lastSequence + 1U};
  captureCurrentState(rec, nextSeq);

  if (!programRecordAtSlot(nextFreeSlot, rec)) {
    return false;
  }

  lastSequence = nextSeq;
  lastPersistedRecord = rec;
  ++nextFreeSlot;
  validSettingsExist = true;
  return true;
}

bool factoryReset() {
  autoSaveDirty = false;

  Mixer::param = Mixer::Parameter{};
  AudioPipeline::setInputMode(AudioPipeline::InputMode::Mono);
  AudioPipeline::setRecordSource(AudioPipeline::RecordSource::AdcPostFx);
  PitchTuner::setReferenceA4Hz(440U);
  PitchTuner::setMuteEnabled(false);

  FX::initializeChain();

  const bool erased{eraseSector7Safe()};
  lastSequence = 0U;
  validSettingsExist = false;
  captureCurrentState(lastPersistedRecord, 0U);
  return erased;
}

bool hasSavedSettings() { return validSettingsExist; }

bool isAutoSavePending() { return autoSaveDirty; }

uint32_t usedSlotCount() { return nextFreeSlot; }
} // namespace SettingsStorage
