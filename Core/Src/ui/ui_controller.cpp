/**
 * @file ui_controller.cpp
 * @brief 320x172 color UI (1.47" ST7789 target) with high-res proportional fonts.
 */

#include "ui/ui_controller.hpp"
#include "audio/audio_meter.hpp"
#include "audio/audio_pipeline.hpp"
#include "audio/audio_system.hpp"
#include "audio/pitch_tuner.hpp"
#include "fx/effects_chain.hpp"
#include "settings_storage.hpp"
#include "ui/display_engine.hpp"
#include "usb/usb_audio_app.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

namespace UI {
namespace {
using Display::Color;
using Display::Font;

constexpr uint32_t RenderPeriodMs{33U};    // ~30 fps live animation
constexpr uint32_t MasterOverlayMs{1200U}; // Brief Master Vol. badge after turn
constexpr int MixerGainSteps{100};         // 1% precision per base detent
constexpr size_t TabCount{static_cast<size_t>(Tab::Count)};

enum class MixSubMode : uint8_t {
  MasterQuick = 0U,
  SelectChannel = 1U,
  EditChannel = 2U
};

enum class FxSubMode : uint8_t {
  SelectSlot = 0U,
  SelectParam = 1U,
  EditType = 2U,
  EditParam = 3U
};

enum class SysSubMode : uint8_t {
  SelectItem = 0U,
  EditItem = 1U
};

struct ChannelDescriptor {
  const char *fullName;   ///< Header display name
  const char *stripLabel; ///< Bottom strip label
  float32_t Mixer::Parameter::*gainMember;
  AudioMeter::Channel meterChannel;
  bool isMaster;
};

constexpr std::array<ChannelDescriptor, 6> MonoChannels{{
    {"Input 1", "In 1", &Mixer::Parameter::gainADCLeft,
     AudioMeter::Channel::AdcL, false},
    {"Input 2", "In 2", &Mixer::Parameter::gainADCRight,
     AudioMeter::Channel::AdcR, false},
    {"USB 1", "USB 1", &Mixer::Parameter::gainMainUSB,
     AudioMeter::Channel::UsbMain, false},
    {"USB 2", "USB 2", &Mixer::Parameter::gainFrontUSB,
     AudioMeter::Channel::UsbFront, false},
    {"USB 3", "USB 3", &Mixer::Parameter::gainRearUSB,
     AudioMeter::Channel::UsbRear, false},
    {"Master Vol.", "Master", &Mixer::Parameter::gainMaster,
     AudioMeter::Channel::Master, true},
}};

constexpr std::array<ChannelDescriptor, 5> StereoChannels{{
    {"Stereo In", "Stereo In", &Mixer::Parameter::gainADCLeft,
     AudioMeter::Channel::AdcL, false},
    {"USB 1", "USB 1", &Mixer::Parameter::gainMainUSB,
     AudioMeter::Channel::UsbMain, false},
    {"USB 2", "USB 2", &Mixer::Parameter::gainFrontUSB,
     AudioMeter::Channel::UsbFront, false},
    {"USB 3", "USB 3", &Mixer::Parameter::gainRearUSB,
     AudioMeter::Channel::UsbRear, false},
    {"Master Vol.", "Master", &Mixer::Parameter::gainMaster,
     AudioMeter::Channel::Master, true},
}};

int activeChannelCount() {
  return (AudioPipeline::getInputMode() == AudioPipeline::InputMode::Stereo)
             ? static_cast<int>(StereoChannels.size())
             : static_cast<int>(MonoChannels.size());
}

const ChannelDescriptor &activeChannelAt(int index) {
  if (AudioPipeline::getInputMode() == AudioPipeline::InputMode::Stereo) {
    const int clamped{
        std::max(0, std::min(static_cast<int>(StereoChannels.size()) - 1, index))};
    return StereoChannels[static_cast<size_t>(clamped)];
  }
  const int clamped{
      std::max(0, std::min(static_cast<int>(MonoChannels.size()) - 1, index))};
  return MonoChannels[static_cast<size_t>(clamped)];
}

struct TabLayout {
  const char *label;
  int x;
  int w;
};

// Compact high-res tabs (x = 12..182) leave 120 px on the right for full names.
constexpr std::array<TabLayout, TabCount> TabLayouts{{
    {"MIX", 12, 39},
    {"FX", 55, 31},
    {"TUNE", 90, 50},
    {"SYS", 144, 39},
}};

constexpr int SysItemCount{5};
constexpr uint32_t SysStatusToastMs{1500U};

enum class SysFlashStatus : uint8_t {
  None = 0U,
  ResetOk = 1U,
  ResetError = 2U
};

struct ControllerState {
  Tab activeTab{Tab::Mix};
  Tab highlightedTab{Tab::Mix};
  bool isTabSelect{false};

  // MIX state
  MixSubMode mixMode{MixSubMode::MasterQuick};
  int selectedChannel{0}; // 0..5
  uint32_t masterToastUntilMs{0U};

  // TUNE state
  uint32_t tunerRefToastUntilMs{0U};

  // FX state
  FxSubMode fxMode{FxSubMode::SelectSlot};
  int selectedFxSlot{0}; // 0..FX::MaxChainCount-1
  int selectedFxRow{0};  // 0 = TYPE, 1 = STATE toggle, 2.. = parameters
  int fxScrollTop{0};
  uint32_t dspLimitToastUntilMs{0U};

  // SYS state
  SysSubMode sysMode{SysSubMode::SelectItem};
  int selectedSysItem{0}; // 0..SysItemCount-1
  bool resetConfirmPending{false};
  SysFlashStatus flashStatus{SysFlashStatus::None};
  uint32_t flashStatusUntilMs{0U};

  // Timing & dirty-tracking for idle-free rendering on static screens
  uint32_t lastTickMs{0U};
  uint32_t lastRenderMs{0U};
  uint8_t prevCpuLoadPct{0U};
  bool prevFxSleeping{false};
  bool prevAnyClipping{false};
  bool prevMicStreaming{false};
  bool prevToastActive{false};
};

ControllerState uiState{};

// ========================================================================
// Helpers
// ========================================================================
int wrapIndex(int idx, int delta, int count) {
  if (count <= 0) {
    return 0;
  }
  int next{(idx + delta) % count};
  if (next < 0) {
    next += count;
  }
  return next;
}

int gainToSteps(float32_t gain) {
  const float32_t clamped{Mixer::clampGain(gain)};
  return static_cast<int>(clamped * static_cast<float32_t>(MixerGainSteps) +
                          0.5f);
}

float32_t stepsToGain(int steps) {
  if (steps < 0) {
    steps = 0;
  } else if (steps > MixerGainSteps) {
    steps = MixerGainSteps;
  }
  return static_cast<float32_t>(steps) /
         static_cast<float32_t>(MixerGainSteps);
}

void nudgeGain(float32_t &gain, int deltaSteps) {
  gain = stepsToGain(gainToSteps(gain) + deltaSteps);
}

int gainToPercent(float32_t gain) {
  return gainToSteps(gain);
}

Color fxAccentColor(const Effector *fx) {
  if (fx == nullptr) {
    return Color::Muted;
  }
  switch (fx->category()) {
  case EffectCategory::Dynamics:
    return Color::Green;
  case EffectCategory::PitchFilter:
    return Color::Yellow;
  case EffectCategory::Drive:
    return Color::Orange;
  case EffectCategory::PreampEq:
    return Color::BlueFx;
  case EffectCategory::Modulation:
    return Color::PurpleFx;
  case EffectCategory::Spatial:
    return Color::TealFx;
  case EffectCategory::None:
  default:
    return Color::Accent;
  }
}

void syncTunerActivation() {
  const Tab visibleTab{uiState.isTabSelect ? uiState.highlightedTab
                                           : uiState.activeTab};
  const bool shouldRun{visibleTab == Tab::Tune};
  const bool allowMute{!uiState.isTabSelect && (uiState.activeTab == Tab::Tune)};
  PitchTuner::setActive(shouldRun, allowMute);
}

void enterTab(Tab nextTab) {
  uiState.activeTab = nextTab;
  uiState.highlightedTab = nextTab;
  uiState.isTabSelect = false;

  if (nextTab == Tab::Mix) {
    uiState.mixMode = MixSubMode::MasterQuick;
  } else if (nextTab == Tab::Fx) {
    uiState.fxMode = FxSubMode::SelectSlot;
  } else if (nextTab == Tab::Sys) {
    uiState.sysMode = SysSubMode::SelectItem;
    uiState.resetConfirmPending = false;
  }
  syncTunerActivation();
}

void enterTabSelect() {
  uiState.highlightedTab = uiState.activeTab;
  uiState.isTabSelect = true;
  syncTunerActivation();
}

void formatEffectParam(const Effector *fx, size_t paramIdx, char *buf,
                       size_t bufSize, const EffectParamDesc &desc,
                       float32_t val) {
  if (fx != nullptr &&
      fx->formatParamValue(paramIdx, val, buf, bufSize) != nullptr) {
    return;
  }
  if (desc.decimals == 0U) {
    const int rounded{static_cast<int>(std::floor(val + 0.5f))};
    std::snprintf(buf, bufSize, "%d%s", rounded, desc.unit);
  } else {
    const int scaled{static_cast<int>(std::floor(val * 10.0f + 0.5f))};
    const int whole{scaled / 10};
    const int frac{std::abs(scaled % 10)};
    std::snprintf(buf, bufSize, "%d.%d%s", whole, frac, desc.unit);
  }
}

// ========================================================================
// Input Handling
// ========================================================================
void handleMixEvent(Event ev, int8_t accelStep) {
  const int dir{(ev == Event::RotateCw) ? +1 : -1};
  const int step{(accelStep > 1) ? static_cast<int>(accelStep) : 1};

  switch (uiState.mixMode) {
  case MixSubMode::MasterQuick:
    if (ev == Event::RotateCw || ev == Event::RotateCcw) {
      nudgeGain(Mixer::param.gainMaster, dir * step);
      uiState.masterToastUntilMs = uiState.lastTickMs + MasterOverlayMs;
      SettingsStorage::markDirty(uiState.lastTickMs);
    } else if (ev == Event::Click) {
      uiState.mixMode = MixSubMode::SelectChannel;
    } else if (ev == Event::LongPress) {
      enterTabSelect();
    }
    break;

  case MixSubMode::SelectChannel:
    if (ev == Event::RotateCw || ev == Event::RotateCcw) {
      uiState.selectedChannel =
          wrapIndex(uiState.selectedChannel, dir, activeChannelCount());
    } else if (ev == Event::Click) {
      uiState.mixMode = MixSubMode::EditChannel;
    } else if (ev == Event::LongPress) {
      uiState.mixMode = MixSubMode::MasterQuick;
    }
    break;

  case MixSubMode::EditChannel:
    if (ev == Event::RotateCw || ev == Event::RotateCcw) {
      const auto &ch{activeChannelAt(uiState.selectedChannel)};
      nudgeGain(Mixer::param.*(ch.gainMember), dir * step);
      SettingsStorage::markDirty(uiState.lastTickMs);
    } else if (ev == Event::Click) {
      uiState.mixMode = MixSubMode::SelectChannel;
    } else if (ev == Event::LongPress) {
      uiState.mixMode = MixSubMode::MasterQuick;
    }
    break;
  }
}

void handleFxEvent(Event ev, int8_t accelStep) {
  const int dir{(ev == Event::RotateCw) ? +1 : -1};
  const size_t slotIdx{static_cast<size_t>(uiState.selectedFxSlot)};
  Effector *fx{FX::getEffect(slotIdx)};

  switch (uiState.fxMode) {
  case FxSubMode::SelectSlot:
    if (ev == Event::RotateCw || ev == Event::RotateCcw) {
      uiState.selectedFxSlot =
          wrapIndex(uiState.selectedFxSlot, dir,
                    static_cast<int>(FX::MaxChainCount));
    } else if (ev == Event::Click) {
      uiState.fxMode = FxSubMode::SelectParam;
      uiState.selectedFxRow = 0;
      uiState.fxScrollTop = 0;
    } else if (ev == Event::LongPress) {
      enterTabSelect();
    }
    break;

  case FxSubMode::SelectParam: {
    const int totalRows{
        (fx == nullptr) ? 1 : (2 + static_cast<int>(fx->paramCount()))};
    if (uiState.selectedFxRow >= totalRows) {
      uiState.selectedFxRow = totalRows - 1;
    }
    if (ev == Event::RotateCw || ev == Event::RotateCcw) {
      uiState.selectedFxRow = wrapIndex(uiState.selectedFxRow, dir, totalRows);
      if (uiState.selectedFxRow < uiState.fxScrollTop) {
        uiState.fxScrollTop = uiState.selectedFxRow;
      } else if (uiState.selectedFxRow >= uiState.fxScrollTop + 4) {
        uiState.fxScrollTop = uiState.selectedFxRow - 3;
      }
    } else if (ev == Event::Click) {
      if (uiState.selectedFxRow == 0) {
        uiState.fxMode = FxSubMode::EditType;
      } else if (uiState.selectedFxRow == 1 && fx != nullptr) {
        if (FX::toggleBypass(slotIdx)) {
          SettingsStorage::markDirty(uiState.lastTickMs);
        } else {
          uiState.dspLimitToastUntilMs = uiState.lastTickMs + SysStatusToastMs;
        }
      } else if (fx != nullptr) {
        uiState.fxMode = FxSubMode::EditParam;
      }
    } else if (ev == Event::LongPress) {
      uiState.fxMode = FxSubMode::SelectSlot;
    }
    break;
  }

  case FxSubMode::EditType: {
    if (ev == Event::RotateCw || ev == Event::RotateCcw) {
      FX::cycleSlotEffect(slotIdx, dir);
      uiState.selectedFxRow = 0;
      uiState.fxScrollTop = 0;
      SettingsStorage::markDirty(uiState.lastTickMs);
    } else if (ev == Event::Click || ev == Event::LongPress) {
      uiState.fxMode = FxSubMode::SelectParam;
    }
    break;
  }

  case FxSubMode::EditParam: {
    if (fx == nullptr || uiState.selectedFxRow < 2) {
      uiState.fxMode = FxSubMode::SelectParam;
      return;
    }
    const size_t paramIdx{static_cast<size_t>(uiState.selectedFxRow - 2)};
    if (ev == Event::RotateCw || ev == Event::RotateCcw) {
      const EffectParamDesc desc{fx->paramDesc(paramIdx)};
      const float32_t current{fx->getParam(paramIdx)};
      // Cap acceleration based on total parameter step count to avoid overshoot.
      const int totalSteps{
          (desc.step > 0.0f)
              ? static_cast<int>((desc.maxVal - desc.minVal) / desc.step + 0.5f)
              : 1};
      const int maxMult{(totalSteps >= 30) ? 4 : ((totalSteps >= 20) ? 2 : 1)};
      const int effStep{
          std::max(1, std::min(maxMult, static_cast<int>(accelStep)))};
      const float32_t next{std::max(
          desc.minVal,
          std::min(desc.maxVal,
                   current + static_cast<float32_t>(dir * effStep) * desc.step))};
      fx->setParam(paramIdx, next);
      SettingsStorage::markDirty(uiState.lastTickMs);
    } else if (ev == Event::Click || ev == Event::LongPress) {
      uiState.fxMode = FxSubMode::SelectParam;
    }
    break;
  }
  }
}

int fontCapHeight(Font font) {
  switch (font) {
  case Font::Small:
    return 9;
  case Font::Medium:
    return 11;
  case Font::Large:
    return 32;
  }
  return 9;
}

int centerTextY(int boxY, int boxH, Font font) {
  return boxY + (boxH - fontCapHeight(font) + 1) / 2;
}

void handleTuneEvent(Event ev) {
  if (ev == Event::Click) {
    PitchTuner::setMuteEnabled(!PitchTuner::isMuteEnabled());
    SettingsStorage::markDirty(uiState.lastTickMs);
  } else if (ev == Event::RotateCw) {
    PitchTuner::setReferenceA4Hz(
        static_cast<uint16_t>(PitchTuner::getReferenceA4Hz() + 1U));
    uiState.tunerRefToastUntilMs = uiState.lastTickMs + MasterOverlayMs;
    SettingsStorage::markDirty(uiState.lastTickMs);
  } else if (ev == Event::RotateCcw) {
    PitchTuner::setReferenceA4Hz(
        static_cast<uint16_t>(PitchTuner::getReferenceA4Hz() - 1U));
    uiState.tunerRefToastUntilMs = uiState.lastTickMs + MasterOverlayMs;
    SettingsStorage::markDirty(uiState.lastTickMs);
  } else if (ev == Event::LongPress) {
    enterTabSelect();
  }
}

void handleSysEvent(Event ev) {
  const int delta{(ev == Event::RotateCw) ? +1 : -1};

  if (uiState.sysMode == SysSubMode::SelectItem) {
    if (ev == Event::RotateCw || ev == Event::RotateCcw) {
      uiState.resetConfirmPending = false;
      uiState.selectedSysItem =
          wrapIndex(uiState.selectedSysItem, delta, SysItemCount);
    } else if (ev == Event::Click) {
      switch (uiState.selectedSysItem) {
      case 0: {
        const auto nextMode{
            (AudioPipeline::getInputMode() == AudioPipeline::InputMode::Mono)
                ? AudioPipeline::InputMode::Stereo
                : AudioPipeline::InputMode::Mono};
        AudioPipeline::setInputMode(nextMode);
        if (uiState.selectedChannel >= activeChannelCount()) {
          uiState.selectedChannel = activeChannelCount() - 1;
        }
        SettingsStorage::markDirty(uiState.lastTickMs);
        break;
      }
      case 1: {
        const auto nextSrc{
            (AudioPipeline::getRecordSource() ==
             AudioPipeline::RecordSource::AdcPostFx)
                ? AudioPipeline::RecordSource::MasterLoopback
                : AudioPipeline::RecordSource::AdcPostFx};
        AudioPipeline::setRecordSource(nextSrc);
        SettingsStorage::markDirty(uiState.lastTickMs);
        break;
      }
      case 2:
        uiState.sysMode = SysSubMode::EditItem;
        break;
      case 3:
        PitchTuner::setMuteEnabled(!PitchTuner::isMuteEnabled());
        SettingsStorage::markDirty(uiState.lastTickMs);
        break;
      case 4: {
        if (!uiState.resetConfirmPending) {
          uiState.resetConfirmPending = true;
        } else {
          uiState.resetConfirmPending = false;
          const bool ok{SettingsStorage::factoryReset()};
          if (uiState.selectedChannel >= activeChannelCount()) {
            uiState.selectedChannel = 0;
          }
          uiState.flashStatus =
              ok ? SysFlashStatus::ResetOk : SysFlashStatus::ResetError;
          uiState.flashStatusUntilMs = uiState.lastTickMs + SysStatusToastMs;
        }
        break;
      }
      default:
        break;
      }
    } else if (ev == Event::LongPress) {
      if (uiState.resetConfirmPending) {
        uiState.resetConfirmPending = false;
      } else {
        enterTabSelect();
      }
    }
  } else {
    if (ev == Event::RotateCw || ev == Event::RotateCcw) {
      const int nextHz{static_cast<int>(PitchTuner::getReferenceA4Hz()) + delta};
      if (nextHz > 0) {
        PitchTuner::setReferenceA4Hz(static_cast<uint16_t>(nextHz));
        SettingsStorage::markDirty(uiState.lastTickMs);
      }
    } else if (ev == Event::Click || ev == Event::LongPress) {
      uiState.sysMode = SysSubMode::SelectItem;
    }
  }
}

// ========================================================================
// Rendering (320x172 Color, High-Res Proportional Fonts)
// ========================================================================
void renderHeader() {
  Display::fillRect(0, 0, Display::DisplayWidth, 25, Color::Surface);

  for (size_t i = 0U; i < TabCount; ++i) {
    const auto &t{TabLayouts[i]};
    const int centerX{t.x + (t.w / 2)};
    const bool isActive{static_cast<size_t>(uiState.activeTab) == i};
    const bool isHighlighted{uiState.isTabSelect &&
                             (static_cast<size_t>(uiState.highlightedTab) == i)};

    if (isHighlighted) {
      Display::fillRoundedRect(t.x, 3, t.w, 19, 4, Color::Accent);
      Display::drawTextCentered(centerX, centerTextY(3, 19, Font::Medium),
                                t.label, Color::Bg, Font::Medium);
    } else if (isActive && !uiState.isTabSelect) {
      Display::drawTextCentered(centerX, centerTextY(3, 19, Font::Medium),
                                t.label, Color::White, Font::Medium);
      Display::fillRect(t.x + 2, 22, t.w - 4, 3, Color::Accent);
    } else {
      Display::drawTextCentered(centerX, centerTextY(3, 19, Font::Medium),
                                t.label, Color::Muted, Font::Medium);
    }
  }

  // Right-side contextual status area (x = 188 .. 309, width 121 px)
  char badge[32]{};
  Color badgeBg{Color::SurfaceHi};
  Color badgeFg{Color::Text};
  bool drawPill{true};

  if (uiState.isTabSelect) {
    std::snprintf(badge, sizeof(badge), "SELECT TAB");
    badgeBg = Color::SurfaceHi;
    badgeFg = Color::Accent;
  } else if (uiState.activeTab == Tab::Mix &&
             uiState.mixMode == MixSubMode::SelectChannel) {
    std::snprintf(badge, sizeof(badge), "SELECT CHANNEL");
    badgeBg = Color::Text;
    badgeFg = Color::Bg;
  } else if (uiState.activeTab == Tab::Mix &&
             uiState.mixMode == MixSubMode::EditChannel) {
    const auto &ch{activeChannelAt(uiState.selectedChannel)};
    const int pct{gainToPercent(Mixer::param.*(ch.gainMember))};
    if (pct == 0) {
      std::snprintf(badge, sizeof(badge), "%s MUTE", ch.fullName);
      badgeBg = Color::Red;
      badgeFg = Color::White;
    } else {
      std::snprintf(badge, sizeof(badge), "%s %d%%", ch.fullName, pct);
      badgeBg = Color::Accent;
      badgeFg = Color::Bg;
    }
  } else if (uiState.activeTab == Tab::Mix &&
             uiState.mixMode == MixSubMode::MasterQuick &&
             uiState.masterToastUntilMs != 0U &&
             static_cast<int32_t>(uiState.masterToastUntilMs -
                                  uiState.lastTickMs) > 0) {
    const int pct{gainToPercent(Mixer::param.gainMaster)};
    std::snprintf(badge, sizeof(badge), "Master Vol. %d%%", pct);
    badgeBg = Color::Accent;
    badgeFg = Color::Bg;
  } else if (uiState.activeTab == Tab::Tune &&
             uiState.tunerRefToastUntilMs != 0U &&
             static_cast<int32_t>(uiState.tunerRefToastUntilMs -
                                  uiState.lastTickMs) > 0) {
    std::snprintf(badge, sizeof(badge), "A4 = %u Hz",
                  static_cast<unsigned>(PitchTuner::getReferenceA4Hz()));
    badgeBg = Color::Accent;
    badgeFg = Color::Bg;
  } else if (uiState.dspLimitToastUntilMs != 0U &&
             static_cast<int32_t>(uiState.dspLimitToastUntilMs -
                                  uiState.lastTickMs) > 0) {
    std::snprintf(badge, sizeof(badge), "DSP LIMIT");
    badgeBg = Color::Red;
    badgeFg = Color::White;
  } else if (AudioMeter::isAnyClipping()) {
    std::snprintf(badge, sizeof(badge), "CLIP");
    badgeBg = Color::Red;
    badgeFg = Color::White;
  } else if (UsbAudio::isMicStreaming()) {
    std::snprintf(badge, sizeof(badge), "REC");
    badgeBg = Color::Red;
    badgeFg = Color::White;
  } else if (uiState.activeTab == Tab::Fx) {
    const unsigned cpuPct{static_cast<unsigned>(FX::gDspStats.audioLoadPct)};
    const unsigned budPct{static_cast<unsigned>(FX::gDspStats.budgetUsedUnits)};
    if (FX::isSleeping()) {
      std::snprintf(badge, sizeof(badge), "CPU %u%% SLEEP", cpuPct);
      badgeFg = Color::Muted;
    } else {
      std::snprintf(badge, sizeof(badge), "CPU %u%% (%u/%u)", cpuPct, budPct,
                    static_cast<unsigned>(FX::MaxDspBudgetUnits));
      badgeFg = (cpuPct >= 70U || budPct >= FX::MaxDspBudgetUnits)
                    ? Color::Orange
                    : ((cpuPct >= 45U) ? Color::Yellow : Color::Green);
    }
    drawPill = false;
  } else {
    const size_t activeFx{FX::activeEffectCount()};
    std::snprintf(badge, sizeof(badge), "Active FX: %u",
                  static_cast<unsigned>(activeFx));
    badgeFg = (activeFx > 0U) ? Color::Green : Color::Muted;
    drawPill = false;
  }

  if (drawPill) {
    const int textW{Display::measureTextWidth(badge, Font::Small)};
    const int pillW{textW + 12};
    const int pillX{309 - pillW};
    Display::fillRoundedRect(pillX, 4, pillW, 17, 4, badgeBg);
    Display::drawText(pillX + 6, centerTextY(4, 17, Font::Small), badge,
                      badgeFg, Font::Small);
  } else {
    Display::drawTextRight(307, centerTextY(4, 17, Font::Small), badge, badgeFg,
                           Font::Small);
  }

  Display::drawHLine(0, 25, Display::DisplayWidth,
                     uiState.isTabSelect ? Color::Accent : Color::Border);
}

void renderMixScreen() {
  constexpr int LeftMargin{10};
  constexpr int BaseSlotWidth{50};
  const bool isStereo{AudioPipeline::getInputMode() ==
                      AudioPipeline::InputMode::Stereo};
  const int chCount{activeChannelCount()};

  // Left: 15-block stacked LED level meter (4px block + 2px gap = 6px pitch)
  constexpr int SegCount{15};
  constexpr int SegHeight{4};
  constexpr int SegPitch{6};
  constexpr int MeterW{16};
  constexpr int MeterBottomY{131};

  // Right: Framed vertical level gauge + minimal 3px ticks + crisp 4px '<'
  constexpr int GaugeTopY{41};
  constexpr int GaugeH{92}; // y = 41..132 (inner 42..131 = 90 px)
  constexpr int GaugeInnerH{90};
  constexpr int GaugeW{9};

  for (int i = 0; i < chCount; ++i) {
    const auto &ch{activeChannelAt(i)};
    // Keep USB 1..Master locked to the exact same 6-slot coordinates in both
    // Mono and Stereo modes; in Stereo, slot 0 spans the merged In1+In2 width.
    const int colX{(isStereo && i > 0)
                       ? (LeftMargin + (i + 1) * BaseSlotWidth)
                       : (LeftMargin + i * BaseSlotWidth)};
    const int stripWidth{(isStereo && i == 0) ? (BaseSlotWidth * 2)
                                              : BaseSlotWidth};
    const auto meter{AudioMeter::getDisplay(ch.meterChannel)};
    const float32_t gain{Mixer::param.*(ch.gainMember)};

    const bool isSelected{!uiState.isTabSelect &&
                          (uiState.mixMode != MixSubMode::MasterQuick) &&
                          (uiState.selectedChannel == i)};
    const bool isEditing{(uiState.mixMode == MixSubMode::EditChannel) &&
                         isSelected};
    const bool isMasterStrip{ch.isMaster};

    // Strip divider: distinct double-line section separator before Master,
    // subtle hairline between input channels.
    if (i > 0) {
      if (isMasterStrip) {
        Display::drawVLine(colX - 2, 29, 138, Color::Border);
        Display::drawVLine(colX + 1, 29, 138, Color::Border);
      } else if (!isSelected) {
        const bool prevSelected{!uiState.isTabSelect &&
                                (uiState.mixMode != MixSubMode::MasterQuick) &&
                                (uiState.selectedChannel == i - 1)};
        if (!prevSelected) {
          Display::drawVLine(colX, 31, 134, Color::DimSeg);
        }
      }
    }

    // Background panel: inverted highlight for selected/edited channel,
    // subtle dark console surface for Master section when not selected.
    const int cardPadX{isMasterStrip ? 4 : 2};
    const int cardX{colX + cardPadX};
    const int cardW{stripWidth - cardPadX - 2};
    const int centerX{cardX + (cardW / 2)};
    const Color cardBg{
        isEditing ? Color::Accent
                  : (isSelected ? Color::Text
                                : (isMasterStrip ? Color::Surface : Color::Bg))};

    if (isSelected) {
      Display::fillRoundedRect(cardX, 29, cardW, 139, 5, cardBg);
      if (isEditing) {
        Display::drawRoundedRect(cardX, 29, cardW, 139, 5, Color::White);
      }
    } else if (isMasterStrip) {
      Display::fillRoundedRect(cardX, 29, cardW, 139, 5, Color::Surface);
    }

    // 1. Top indicator row: selection cursor or CLIP badge (exact 1px top/bottom padding)
    if (isSelected) {
      Display::fillDownTriangle(centerX, 33, 4, Color::Bg);
    } else if (meter.clipping) {
      Display::fillRoundedRect(centerX - 15, 31, 31, 9, 2, Color::Red);
      Display::drawStringCentered(centerX, 32, "CLIP", Color::White, 1);
    }

    // 2. Left: Stacked block live level meter, balanced symmetrically around centerX
    //    Total visual assembly width = 16 (meter) + 3 (gap) + 9 (gauge) + 1 + 4 (tri) = 33 px
    const int meterX{centerX - 16};
    if (isSelected || isMasterStrip) {
      Display::fillRoundedRect(meterX - 2, GaugeTopY, MeterW + 4, GaugeH, 2,
                               Color::Bg);
    }

    const int litBlocks{
        static_cast<int>(meter.levelNorm * static_cast<float>(SegCount) + 0.5f)};
    const int peakBlock{
        static_cast<int>(meter.peakNorm * static_cast<float>(SegCount) + 0.5f) -
        1};

    for (int seg = 0; seg < SegCount; ++seg) {
      const int segY{MeterBottomY - seg * SegPitch - (SegHeight - 1)};
      Color blockColor{Color::DimSeg};

      if (seg < litBlocks) {
        if (seg >= 13) {
          blockColor = Color::Red;
        } else if (seg >= 9) {
          blockColor = Color::Yellow;
        } else {
          blockColor = Color::Green;
        }
      } else if (seg == peakBlock && peakBlock >= 0) {
        if (seg >= 13) {
          blockColor = Color::Red;
        } else if (seg >= 9) {
          blockColor = Color::White;
        } else {
          blockColor = Color::GreenBright;
        }
      }

      Display::fillRect(meterX, segY, MeterW, SegHeight, blockColor);
    }

    // 3. Right: Framed level gauge + minimal 3px ticks + crisp 4px '<' pointer
    const int gaugeX{meterX + MeterW + 3};
    const int fillH{static_cast<int>(
        Mixer::clampGain(gain) * static_cast<float>(GaugeInnerH) + 0.5f)};

    const Color gaugeEmpty{isSelected ? cardBg : Color::Bg};
    const Color gaugeFill{isSelected
                              ? Color::Bg
                              : (isMasterStrip ? Color::Accent : Color::Text)};
    const Color gaugeFrame{isSelected
                               ? Color::Bg
                               : (isMasterStrip ? Color::White : Color::Border)};

    Display::fillRect(gaugeX + 1, GaugeTopY + 1, GaugeW - 2, GaugeInnerH,
                      gaugeEmpty);
    if (fillH > 0) {
      Display::fillRect(gaugeX + 1, (GaugeTopY + 1 + GaugeInnerH) - fillH,
                        GaugeW - 2, fillH, gaugeFill);
    }
    Display::drawRect(gaugeX, GaugeTopY, GaugeW, GaugeH, gaugeFrame);

    // Minimal 3x1 px ticks (20/40/60/80/100%)
    const int tickX{gaugeX + GaugeW + 1};
    const Color tickColor{isSelected ? Color::Surface : Color::Muted};
    for (int t = 1; t <= 5; ++t) {
      const int tickY{(GaugeTopY + GaugeInnerH) - (t * GaugeInnerH) / 5};
      Display::drawHLine(tickX, tickY, 3, tickColor);
    }

    // Compact crisp 4px wide x 7px tall left-pointing triangle '<'
    const int markerY{(GaugeTopY + GaugeInnerH) - fillH};
    const Color triColor{isSelected
                             ? Color::Bg
                             : (isMasterStrip ? Color::Accent : Color::White)};
    Display::fillLeftTriangle(tickX, markerY, 4, triColor);

    // 4. Bottom channel label & percentage (centered at centerX)
    const Color labelColor{isSelected ? Color::Bg
                                      : (isMasterStrip ? Color::White
                                                       : Color::Text)};
    Display::drawTextCentered(centerX, 138, ch.stripLabel, labelColor,
                              Font::Small);

    char pctStr[8]{};
    const int pct{gainToPercent(gain)};
    if (pct == 0) {
      std::snprintf(pctStr, sizeof(pctStr), "MUTE");
    } else {
      std::snprintf(pctStr, sizeof(pctStr), "%d%%", pct);
    }

    Color pctColor{Color::Muted};
    if (isSelected) {
      pctColor = (pct == 0 && !isEditing) ? Color::Red : Color::Surface;
    } else if (pct == 0) {
      pctColor = Color::Red;
    } else if (isMasterStrip) {
      pctColor = Color::Accent;
    }
    Display::drawTextCentered(centerX, 152, pctStr, pctColor, Font::Small);
  }
}

const char *fxCategoryLabel(EffectCategory cat) {
  switch (cat) {
  case EffectCategory::Dynamics:
    return "DYN";
  case EffectCategory::PitchFilter:
    return "FILTER";
  case EffectCategory::Drive:
    return "DRIVE";
  case EffectCategory::PreampEq:
    return "PRE/EQ";
  case EffectCategory::Modulation:
    return "MOD";
  case EffectCategory::Spatial:
    return "SPACE";
  case EffectCategory::None:
  default:
    return "";
  }
}

void renderFxChainView() {
  constexpr int StartX{13};
  constexpr int SlotW{50};
  constexpr int SlotH{78};
  constexpr int SlotY{37};
  constexpr int SlotPitch{60};

  for (size_t i = 0U; i < FX::MaxChainCount; ++i) {
    const int sx{StartX + static_cast<int>(i) * SlotPitch};
    const int cx{sx + (SlotW / 2)};
    Effector *fx{FX::getEffect(i)};
    const bool bypassed{FX::isBypassedEffect(i)};
    const bool selected{!uiState.isTabSelect &&
                        (uiState.selectedFxSlot == static_cast<int>(i))};
    const Color accent{fxAccentColor(fx)};

    // Patch cable between slots
    if (i + 1U < FX::MaxChainCount) {
      Display::fillRect(sx + SlotW, SlotY + (SlotH / 2) - 1, SlotPitch - SlotW,
                        3, Color::Border);
    }

    if (fx == nullptr) {
      Display::fillRoundedRect(sx, SlotY, SlotW, SlotH, 6, Color::Surface);
      Display::drawDottedRect(sx, SlotY, SlotW, SlotH,
                              selected ? Color::Accent : Color::Border);
      Display::drawTextCentered(cx, SlotY + 34, "---", Color::Muted,
                                Font::Small);
    } else if (!bypassed) {
      char costStr[8]{};
      std::snprintf(costStr, sizeof(costStr), "%u",
                    static_cast<unsigned>(fx->dspCostUnits()));
      Display::fillRoundedRect(sx, SlotY, SlotW, SlotH, 6, Color::SurfaceHi);
      Display::fillRoundedRect(sx + 1, SlotY + 1, SlotW - 2, 16, 5, accent);
      Display::drawRoundedRect(sx, SlotY, SlotW, SlotH, 6,
                               selected ? Color::White : accent);
      Display::drawTextCentered(cx, centerTextY(SlotY + 1, 16, Font::Small),
                                costStr, Color::Bg, Font::Small);
      Display::drawTextCentered(cx, SlotY + 30, fx->shortName(), Color::White,
                                Font::Medium);
      // Stylized pedal knob icons
      Display::fillCircle(sx + 15, SlotY + 60, 5, Color::Border);
      Display::fillCircle(sx + 35, SlotY + 60, 5, Color::Border);
      Display::drawVLine(sx + 15, SlotY + 56, 4, Color::White);
      Display::drawVLine(sx + 35, SlotY + 56, 4, Color::White);
    } else {
      char costStr[8]{};
      std::snprintf(costStr, sizeof(costStr), "%u",
                    static_cast<unsigned>(fx->dspCostUnits()));
      const bool canEnable{FX::canEnableEffect(i)};
      Display::fillRoundedRect(sx, SlotY, SlotW, SlotH, 6, Color::Surface);
      Display::drawRoundedRect(sx, SlotY, SlotW, SlotH, 6,
                               selected ? Color::Accent : Color::Border);
      Display::drawTextCentered(cx, centerTextY(SlotY + 1, 16, Font::Small),
                                costStr,
                                canEnable ? Color::Muted : Color::Orange,
                                Font::Small);
      Display::drawTextCentered(cx, SlotY + 30, fx->shortName(), Color::Muted,
                                Font::Medium);
      Display::drawTextCentered(cx, SlotY + 56, "BYP", Color::Muted,
                                Font::Small);
    }

    if (selected) {
      Display::fillDownTriangle(cx, 29, 5, Color::Accent);
      Display::fillRect(sx + 6, SlotY + SlotH + 3, SlotW - 12, 3,
                        Color::Accent);
    }
  }

  // Bottom parameter preview card (y = 124..166, height 42 px)
  constexpr int CardX{12};
  constexpr int CardY{124};
  constexpr int CardW{296};
  constexpr int CardH{42};
  Display::fillRoundedRect(CardX, CardY, CardW, CardH, 5, Color::Surface);
  Display::drawRoundedRect(CardX, CardY, CardW, CardH, 5, Color::Border);

  const size_t selIdx{static_cast<size_t>(uiState.selectedFxSlot)};
  Effector *selFx{FX::getEffect(selIdx)};
  if (selFx == nullptr) {
    Display::fillRect(CardX + 3, CardY + 5, 3, CardH - 10, Color::Border);
    Display::drawText(24, CardY + 7, "EMPTY SLOT", Color::Muted, Font::Medium);
    Display::drawHLine(24, CardY + 21, 276, Color::DimSeg);
    Display::drawText(24, CardY + 26, "Click to assign an effect", Color::Muted,
                      Font::Small);
    return;
  }

  const bool bypassed{FX::isBypassedEffect(selIdx)};
  const bool canEnable{FX::canEnableEffect(selIdx)};
  const Color accent{fxAccentColor(selFx)};

  Display::fillRect(CardX + 3, CardY + 5, 3, CardH - 10,
                    bypassed ? Color::Border : accent);

  // Row 1: Full effect name (left) + category & DSP cost (right)
  Display::drawText(24, CardY + 6, selFx->name(),
                    bypassed ? Color::Text : Color::White, Font::Medium);

  char metaStr[24]{};
  if (bypassed && !canEnable) {
    std::snprintf(metaStr, sizeof(metaStr), "LIMIT  COST %u",
                  static_cast<unsigned>(selFx->dspCostUnits()));
    Display::drawTextRight(300, CardY + 7, metaStr, Color::Orange, Font::Small);
  } else {
    std::snprintf(metaStr, sizeof(metaStr), "%s  COST %u",
                  fxCategoryLabel(selFx->category()),
                  static_cast<unsigned>(selFx->dspCostUnits()));
    Display::drawTextRight(300, CardY + 7, metaStr,
                           bypassed ? Color::Muted : accent, Font::Small);
  }

  Display::drawHLine(24, CardY + 21, 276, Color::DimSeg);

  // Row 2: Live parameter summary strip (auto-fitted to card width)
  const size_t pCount{selFx->paramCount()};
  int curX{24};
  constexpr int MaxRightX{300};
  constexpr int MoreBadgeReserve{20};
  const Color valColor{bypassed ? Color::Text : Color::White};

  for (size_t p = 0U; p < pCount; ++p) {
    const EffectParamDesc desc{selFx->paramDesc(p)};
    const float32_t val{selFx->getParam(p)};
    char valStr[14]{};
    formatEffectParam(selFx, p, valStr, sizeof(valStr), desc, val);

    const int nameW{Display::measureTextWidth(desc.name, Font::Small)};
    const int valW{Display::measureTextWidth(valStr, Font::Small)};
    const int itemW{nameW + 3 + valW};
    const bool hasMore{(p + 1U) < pCount};
    const int limitX{hasMore ? (MaxRightX - MoreBadgeReserve) : MaxRightX};

    if (curX + itemW > limitX) {
      char moreStr[8]{};
      std::snprintf(moreStr, sizeof(moreStr), "+%u",
                    static_cast<unsigned>(pCount - p));
      Display::drawTextRight(MaxRightX, CardY + 26, moreStr, Color::Muted,
                             Font::Small);
      break;
    }

    Display::drawText(curX, CardY + 26, desc.name, Color::Muted, Font::Small);
    Display::drawText(curX + nameW + 3, CardY + 26, valStr, valColor,
                      Font::Small);
    curX += itemW + 9;
  }
}

void renderFxParamView() {
  const size_t slotIdx{static_cast<size_t>(uiState.selectedFxSlot)};
  Effector *fx{FX::getEffect(slotIdx)};
  const bool bypassed{FX::isBypassedEffect(slotIdx)};
  const Color accent{(fx != nullptr) ? fxAccentColor(fx) : Color::Accent};

  // Sub-header (y = 32..48)
  const int subHdrTextY{centerTextY(32, 17, Font::Medium)};
  Display::drawText(14, subHdrTextY, "<", Color::Muted, Font::Medium);
  char titleBuf[28]{};
  if (fx != nullptr) {
    std::snprintf(titleBuf, sizeof(titleBuf), "S%u: %s",
                  static_cast<unsigned>(slotIdx + 1U), fx->name());
  } else {
    std::snprintf(titleBuf, sizeof(titleBuf), "S%u: EMPTY SLOT",
                  static_cast<unsigned>(slotIdx + 1U));
  }
  Display::drawText(28, subHdrTextY, titleBuf, accent, Font::Medium);

  if (fx != nullptr && !bypassed) {
    Display::fillRoundedRect(244, 32, 62, 17, 4, Color::Green);
    Display::drawTextCentered(275, centerTextY(32, 17, Font::Small), "ACTIVE",
                              Color::Bg, Font::Small);
  } else if (fx != nullptr) {
    Display::fillRoundedRect(244, 32, 62, 17, 4, Color::SurfaceHi);
    Display::drawRoundedRect(244, 32, 62, 17, 4, Color::Border);
    Display::drawTextCentered(275, centerTextY(32, 17, Font::Small), "BYPASS",
                              Color::Muted, Font::Small);
  }
  Display::drawHLine(12, 54, 296, Color::Border);

  // Scrollable 4-row parameter list: Row 0 = TYPE, Row 1 = STATE, Row 2.. = Params
  const int totalRows{
      (fx == nullptr) ? 1 : (2 + static_cast<int>(fx->paramCount()))};
  for (int vis = 0; vis < 4; ++vis) {
    const int rowIdx{uiState.fxScrollTop + vis};
    if (rowIdx >= totalRows) {
      break;
    }

    const int rowY{58 + vis * 27};
    const int rowTextY{centerTextY(rowY, 24, Font::Medium)};
    const bool isSelected{uiState.selectedFxRow == rowIdx};
    const bool isEditing{
        isSelected &&
        ((rowIdx == 0 && uiState.fxMode == FxSubMode::EditType) ||
         (rowIdx >= 2 && uiState.fxMode == FxSubMode::EditParam))};

    if (isEditing) {
      Display::fillRoundedRect(12, rowY, 296, 24, 4, Color::SurfaceHi);
      Display::drawRoundedRect(12, rowY, 296, 24, 4, Color::Accent);
      Display::fillRect(14, rowY + 3, 3, 18, Color::Accent);
    } else if (isSelected) {
      Display::fillRoundedRect(12, rowY, 296, 24, 4, Color::Surface);
      Display::drawRoundedRect(12, rowY, 296, 24, 4, Color::Border);
      Display::fillRect(14, rowY + 3, 3, 18, accent);
    }

    if (rowIdx == 0) {
      Display::drawText(24, rowTextY, "TYPE",
                        isSelected ? Color::White : Color::Text, Font::Medium);
      char typeStr[28]{};
      const char *fxName{(fx != nullptr) ? fx->name() : "EMPTY"};
      if (isEditing) {
        std::snprintf(typeStr, sizeof(typeStr), "< %s >", fxName);
      } else {
        std::snprintf(typeStr, sizeof(typeStr), "%s", fxName);
      }
      Display::drawTextRight(300, rowTextY, typeStr,
                             isEditing ? Color::Accent
                                       : ((fx != nullptr) ? Color::White
                                                          : Color::Muted),
                             Font::Medium);
    } else if (rowIdx == 1) {
      Display::drawText(24, rowTextY, "STATE",
                        isSelected ? Color::White : Color::Text, Font::Medium);
      if (!bypassed) {
        Display::fillRoundedRect(228, rowY + 3, 72, 17, 4, Color::Green);
        Display::drawTextCentered(264, centerTextY(rowY + 3, 17, Font::Small),
                                  "ACTIVE", Color::Bg, Font::Small);
      } else if (!FX::canEnableEffect(slotIdx)) {
        Display::fillRoundedRect(228, rowY + 3, 72, 17, 4, Color::SurfaceHi);
        Display::drawRoundedRect(228, rowY + 3, 72, 17, 4, Color::Orange);
        Display::drawTextCentered(264, centerTextY(rowY + 3, 17, Font::Small),
                                  "LIMIT", Color::Orange, Font::Small);
      } else {
        Display::fillRoundedRect(228, rowY + 3, 72, 17, 4, Color::Bg);
        Display::drawRoundedRect(228, rowY + 3, 72, 17, 4, Color::Border);
        Display::drawTextCentered(264, centerTextY(rowY + 3, 17, Font::Small),
                                  "BYPASS", Color::Muted, Font::Small);
      }
    } else {
      const size_t paramIdx{static_cast<size_t>(rowIdx - 2)};
      const EffectParamDesc desc{fx->paramDesc(paramIdx)};
      const float32_t val{fx->getParam(paramIdx)};
      const float32_t span{desc.maxVal - desc.minVal};
      const float32_t norm{
          (span > 0.0f)
              ? std::max(0.0f, std::min(1.0f, (val - desc.minVal) / span))
              : 0.0f};

      Display::drawText(24, rowTextY, desc.name,
                        isSelected ? Color::White : Color::Text, Font::Medium);

      // Wide color gauge bar (x = 92..234, w = 142, h = 12)
      constexpr int BarX{92};
      constexpr int BarW{142};
      const int barY{rowY + 6};
      Display::fillRoundedRect(BarX, barY, BarW, 12, 3, Color::Bg);
      Display::drawRoundedRect(BarX, barY, BarW, 12, 3,
                               isEditing ? Color::Accent : Color::Border);
      const int fillW{
          static_cast<int>(norm * static_cast<float>(BarW - 4) + 0.5f)};
      if (fillW > 0) {
        Display::fillRect(BarX + 2, barY + 2, fillW, 8,
                          isEditing ? Color::Accent : accent);
      }

      char valStr[12]{};
      formatEffectParam(fx, paramIdx, valStr, sizeof(valStr), desc, val);
      Display::drawTextRight(300, rowTextY, valStr,
                             isEditing ? Color::Accent : Color::White,
                             Font::Medium);
    }
  }
}

void renderFxScreen() {
  if (uiState.isTabSelect || uiState.fxMode == FxSubMode::SelectSlot) {
    renderFxChainView();
  } else {
    renderFxParamView();
  }
}

void renderTuneScreen() {
  const auto reading{PitchTuner::getReading()};
  const bool muteOn{PitchTuner::isMuteEnabled()};
  const uint16_t refA4{PitchTuner::getReferenceA4Hz()};

  Color tuneColor{Color::Muted};
  if (reading.hasReading) {
    if (reading.inTune) {
      tuneColor = Color::GreenBright;
    } else if (std::fabs(reading.cents) <= 15.0f) {
      tuneColor = Color::Yellow;
    } else {
      tuneColor = Color::Orange;
    }
  }

  // Left giant smooth note card (x = 14..148, y = 34..108)
  Display::fillRoundedRect(14, 34, 134, 74, 8, Color::Surface);
  Display::drawRoundedRect(14, 34, 134, 74, 8,
                           reading.inTune ? Color::Green : Color::Border);

  if (reading.hasReading) {
    char letterStr[2]{reading.noteName[0], '\0'};
    const bool hasSharp{reading.noteName[1] == '#'};
    char octStr[8]{};
    std::snprintf(octStr, sizeof(octStr), "%d",
                  static_cast<int>(reading.octave));

    const int letterW{Display::measureTextWidth(letterStr, Font::Large)};
    const int sharpW{hasSharp ? Display::measureTextWidth("#", Font::Medium) : 0};
    const int octW{Display::measureTextWidth(octStr, Font::Medium)};
    const int totalW{letterW + (hasSharp ? (sharpW + 2) : 0) + octW + 4};
    const int startX{81 - (totalW / 2)};

    const int noteY{centerTextY(34, 74, Font::Large)};
    Display::drawText(startX, noteY, letterStr, tuneColor, Font::Large);
    int nextX{startX + letterW + 3};
    if (hasSharp) {
      Display::drawText(nextX, noteY - 2, "#", tuneColor, Font::Medium);
      nextX += sharpW + 2;
    }
    Display::drawText(nextX, noteY + 21, octStr, Color::Text, Font::Medium);
  } else {
    Display::drawTextCentered(81, centerTextY(34, 74, Font::Large), "--",
                              Color::Muted, Font::Large);
  }

  // Right telemetry card (x = 158..306, y = 34..108)
  Display::fillRoundedRect(158, 34, 148, 74, 8, Color::Surface);
  Display::drawRoundedRect(158, 34, 148, 74, 8, Color::Border);

  char freqStr[24]{};
  if (reading.hasReading) {
    const int deciHz{
        static_cast<int>(std::floor(reading.frequencyHz * 10.0f + 0.5f))};
    std::snprintf(freqStr, sizeof(freqStr), "%d.%d Hz", deciHz / 10,
                  deciHz % 10);
  } else {
    std::snprintf(freqStr, sizeof(freqStr), "---.- Hz");
  }
  Display::drawTextRight(296, 42, freqStr, Color::White, Font::Medium);

  if (reading.hasReading && reading.inTune) {
    Display::fillRoundedRect(170, 60, 126, 19, 5, Color::Green);
    Display::drawTextCentered(233, centerTextY(60, 19, Font::Medium), "IN TUNE",
                              Color::Bg, Font::Medium);
  } else if (reading.hasReading) {
    char centStr[12]{};
    const int roundedCents{static_cast<int>(
        std::floor(reading.cents + (reading.cents >= 0.0f ? 0.5f : -0.5f)))};
    std::snprintf(centStr, sizeof(centStr), "%+d c", roundedCents);
    Display::drawTextRight(296, centerTextY(60, 19, Font::Medium), centStr,
                           tuneColor, Font::Medium);
  } else {
    Display::drawTextRight(296, centerTextY(60, 19, Font::Small),
                           "Play a note...", Color::Muted, Font::Small);
  }

  const bool refEditingToast{
      !uiState.isTabSelect && uiState.tunerRefToastUntilMs != 0U &&
      static_cast<int32_t>(uiState.tunerRefToastUntilMs - uiState.lastTickMs) >
          0};
  char refStr[16]{};
  std::snprintf(refStr, sizeof(refStr), "A4=%uHz",
                static_cast<unsigned>(refA4));
  if (refEditingToast) {
    Display::fillRoundedRect(166, 85, 76, 17, 4, Color::Accent);
    Display::drawTextCentered(204, centerTextY(85, 17, Font::Small), refStr,
                              Color::Bg, Font::Small);
  } else {
    Display::drawRoundedRect(166, 85, 76, 17, 4, Color::Border);
    Display::drawTextCentered(204, centerTextY(85, 17, Font::Small), refStr,
                              Color::Muted, Font::Small);
  }

  if (muteOn) {
    Display::fillRoundedRect(248, 85, 48, 17, 4, Color::Red);
    Display::drawTextCentered(272, centerTextY(85, 17, Font::Small), "MUTE",
                              Color::White, Font::Small);
  } else {
    Display::fillRoundedRect(248, 85, 48, 17, 4, Color::SurfaceHi);
    Display::drawRoundedRect(248, 85, 48, 17, 4, Color::Border);
    Display::drawTextCentered(272, centerTextY(85, 17, Font::Small), "THRU",
                              Color::Text, Font::Small);
  }

  // Bottom wide precision cents meter (x = 16..304, y = 118..164)
  constexpr int CenterX{160};
  constexpr int LeftX{24};
  constexpr int RightX{296};
  constexpr int BarY{140};

  Display::fillDownTriangle(CenterX, 118, 6,
                            reading.inTune ? Color::GreenBright : Color::Accent);
  Display::fillUpTriangle(CenterX, 162, 6,
                          reading.inTune ? Color::GreenBright : Color::Accent);

  Display::fillRect(CenterX - 9, BarY - 9, 19, 19, Color::Surface);
  Display::drawHLine(LeftX, BarY, RightX - LeftX + 1, Color::Border);

  constexpr std::array<int, 7> CentTicks{{-50, -25, -10, 0, 10, 25, 50}};
  for (int ct : CentTicks) {
    const int tx{CenterX + static_cast<int>(ct * 2.72f)};
    const int h{(ct == 0) ? 19 : ((ct == -50 || ct == 50) ? 15 : 9)};
    Display::drawVLine(tx, BarY - (h / 2), h,
                       (ct == 0) ? Color::Green : Color::Muted);
  }

  Display::drawText(18, 152, "-50", Color::Muted, Font::Small);
  Display::drawTextRight(302, 152, "+50", Color::Muted, Font::Small);

  if (reading.hasReading) {
    const float clampedCents{std::max(-50.0f, std::min(50.0f, reading.cents))};
    const int offsetPx{static_cast<int>(
        std::floor(clampedCents * 2.72f + (clampedCents >= 0.0f ? 0.5f : -0.5f)))};
    const int needleX{
        std::max(LeftX + 4, std::min(RightX - 4, CenterX + offsetPx))};

    if (reading.inTune) {
      Display::fillRoundedRect(CenterX - 11, BarY - 9, 23, 19, 4,
                               Color::GreenBright);
      Display::drawVLine(CenterX, BarY - 5, 11, Color::Bg);
    } else {
      Display::fillRoundedRect(needleX - 4, BarY - 9, 9, 19, 3, tuneColor);
    }
  }
}

void renderSysScreen() {
  const auto inMode{AudioPipeline::getInputMode()};
  const bool loopbackOn{AudioPipeline::getRecordSource() ==
                        AudioPipeline::RecordSource::MasterLoopback};
  const uint16_t refA4{PitchTuner::getReferenceA4Hz()};
  const bool mutePref{PitchTuner::isMuteEnabled()};
  const bool flashToastActive{
      uiState.flashStatus != SysFlashStatus::None &&
      uiState.flashStatusUntilMs != 0U &&
      static_cast<int32_t>(uiState.flashStatusUntilMs - uiState.lastTickMs) >
          0};

  const std::array<const char *, SysItemCount> labels{{
      "Input Mode",
      "Loopback",
      "Tuner Ref A4",
      "Tuner Mute",
      "Factory Reset",
  }};

  std::array<char[24], SysItemCount> values{};
  std::snprintf(values[0], sizeof(values[0]), "%s",
                (inMode == AudioPipeline::InputMode::Stereo) ? "Stereo"
                                                             : "Mono");
  std::snprintf(values[1], sizeof(values[1]), "%s", loopbackOn ? "ON" : "OFF");
  std::snprintf(values[2], sizeof(values[2]), "%u Hz",
                static_cast<unsigned>(refA4));
  std::snprintf(values[3], sizeof(values[3]), "%s", mutePref ? "ON" : "OFF");

  if (uiState.resetConfirmPending) {
    std::snprintf(values[4], sizeof(values[4]), "Confirm?");
  } else if (flashToastActive &&
             uiState.flashStatus == SysFlashStatus::ResetOk) {
    std::snprintf(values[4], sizeof(values[4]), "RESET!");
  } else if (flashToastActive &&
             uiState.flashStatus == SysFlashStatus::ResetError) {
    std::snprintf(values[4], sizeof(values[4]), "ERROR");
  } else {
    values[4][0] = '\0';
  }

  const std::array<Color, SysItemCount> valColors{{
      Color::White,
      loopbackOn ? Color::Orange : Color::Muted,
      Color::White,
      mutePref ? Color::Red : Color::Muted,
      uiState.resetConfirmPending
          ? Color::Orange
          : ((flashToastActive &&
              uiState.flashStatus == SysFlashStatus::ResetOk)
                 ? Color::GreenBright
                 : ((flashToastActive &&
                     uiState.flashStatus == SysFlashStatus::ResetError)
                        ? Color::Red
                        : Color::Muted)),
  }};

  for (int i = 0; i < SysItemCount; ++i) {
    const int rowY{32 + i * 27};
    const bool isSelected{!uiState.isTabSelect && (uiState.selectedSysItem == i)};
    const bool isEditing{isSelected && (uiState.sysMode == SysSubMode::EditItem)};

    Display::fillRoundedRect(14, rowY, 292, 23, 5,
                             isEditing ? Color::SurfaceHi : Color::Surface);
    Display::drawRoundedRect(14, rowY, 292, 23, 5,
                             isEditing
                                 ? Color::Accent
                                 : (isSelected ? Color::White : Color::Border));
    if (isSelected) {
      Display::fillRect(16, rowY + 4, 3, 15, Color::Accent);
    }

    const int textY{centerTextY(rowY, 23, Font::Medium)};
    Display::drawText(26, textY, labels[static_cast<size_t>(i)],
                      isSelected ? Color::White : Color::Text, Font::Medium);
    if (values[static_cast<size_t>(i)][0] != '\0') {
      Display::drawTextRight(296, textY, values[static_cast<size_t>(i)],
                             isEditing ? Color::Accent
                                       : valColors[static_cast<size_t>(i)],
                             Font::Medium);
    }
  }
}
} // namespace

// ========================================================================
// Public UI Interface
// ========================================================================
volatile bool isRenderNeeded{true};

void initialize() {
  uiState = ControllerState{};
  syncTunerActivation();
  isRenderNeeded = true;
}

void handleEvent(Event event, int8_t accelStep) {
  if (uiState.isTabSelect) {
    if (event == Event::RotateCw) {
      uiState.highlightedTab = static_cast<Tab>(
          wrapIndex(static_cast<int>(uiState.highlightedTab), +1,
                    static_cast<int>(TabCount)));
      syncTunerActivation();
    } else if (event == Event::RotateCcw) {
      uiState.highlightedTab = static_cast<Tab>(
          wrapIndex(static_cast<int>(uiState.highlightedTab), -1,
                    static_cast<int>(TabCount)));
      syncTunerActivation();
    } else if (event == Event::Click) {
      enterTab(uiState.highlightedTab);
    } else if (event == Event::LongPress) {
      uiState.isTabSelect = false;
      syncTunerActivation();
    }
    isRenderNeeded = true;
    return;
  }

  switch (uiState.activeTab) {
  case Tab::Mix:
    handleMixEvent(event, accelStep);
    break;
  case Tab::Fx:
    handleFxEvent(event, accelStep);
    break;
  case Tab::Tune:
    handleTuneEvent(event);
    break;
  case Tab::Sys:
    handleSysEvent(event);
    break;
  case Tab::Count:
    break;
  }

  isRenderNeeded = true;
}

void tick(uint32_t nowMs) {
  uiState.lastTickMs = nowMs;
  AudioMeter::update(nowMs);
  PitchTuner::process(nowMs);
  SettingsStorage::pollAutoSave(nowMs);

  if (FX::consumeOverloadNotice()) {
    uiState.dspLimitToastUntilMs = nowMs + SysStatusToastMs;
    isRenderNeeded = true;
  }

  const Tab viewTab{uiState.isTabSelect ? uiState.highlightedTab
                                        : uiState.activeTab};
  const bool anyClip{AudioMeter::isAnyClipping()};
  const bool micStream{UsbAudio::isMicStreaming()};
  const bool masterToast{
      uiState.masterToastUntilMs != 0U &&
      static_cast<int32_t>(uiState.masterToastUntilMs - nowMs) > 0};
  const bool tunerToast{
      uiState.tunerRefToastUntilMs != 0U &&
      static_cast<int32_t>(uiState.tunerRefToastUntilMs - nowMs) > 0};
  const bool flashToast{
      uiState.flashStatus != SysFlashStatus::None &&
      uiState.flashStatusUntilMs != 0U &&
      static_cast<int32_t>(uiState.flashStatusUntilMs - nowMs) > 0};
  const bool dspLimitToast{
      uiState.dspLimitToastUntilMs != 0U &&
      static_cast<int32_t>(uiState.dspLimitToastUntilMs - nowMs) > 0};
  const bool toastActive{masterToast || tunerToast || flashToast ||
                         dspLimitToast};

  if (anyClip != uiState.prevAnyClipping ||
      micStream != uiState.prevMicStreaming ||
      toastActive != uiState.prevToastActive) {
    uiState.prevAnyClipping = anyClip;
    uiState.prevMicStreaming = micStream;
    uiState.prevToastActive = toastActive;
    isRenderNeeded = true;
  }

  // Gently refresh FX tab header CPU% / SLEEP state when it changes (max ~4 Hz).
  if (viewTab == Tab::Fx && !uiState.isTabSelect &&
      (nowMs - uiState.lastRenderMs) >= 250U) {
    const uint8_t curLoad{FX::gDspStats.audioLoadPct};
    const bool curSleep{FX::isSleeping()};
    if (curLoad != uiState.prevCpuLoadPct ||
        curSleep != uiState.prevFxSleeping) {
      uiState.prevCpuLoadPct = curLoad;
      uiState.prevFxSleeping = curSleep;
      isRenderNeeded = true;
    }
  }

  // Only MIX (live meters) and TUNE (live pitch needle) require 30 fps ticks.
  // Static screens (FX / SYS) stay event-driven so SPI/UART stays quiet at idle.
  const bool needsLiveRefresh{(viewTab == Tab::Mix) || (viewTab == Tab::Tune)};
  const bool periodicDue{needsLiveRefresh &&
                         ((nowMs - uiState.lastRenderMs) >= RenderPeriodMs)};
  const bool shouldDraw{isRenderNeeded || periodicDue};
  if (shouldDraw && !Display::isBusy()) {
    isRenderNeeded = false;
    uiState.lastRenderMs = nowMs;
    render();
  }
}

void render() {
  Display::clear(Color::Bg);
  renderHeader();

  const Tab viewTab{uiState.isTabSelect ? uiState.highlightedTab
                                        : uiState.activeTab};
  switch (viewTab) {
  case Tab::Mix:
    renderMixScreen();
    break;
  case Tab::Fx:
    renderFxScreen();
    break;
  case Tab::Tune:
    renderTuneScreen();
    break;
  case Tab::Sys:
    renderSysScreen();
    break;
  case Tab::Count:
    break;
  }

  Display::updateDisplay();
}
} // namespace UI
