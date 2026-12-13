/**
 * @file ui_input_manager.cpp
 * @brief 1-encoder 1-button debounced input manager with lock-free event queue.
 */

#include "ui/ui_input_manager.hpp"

#include "ui/display_engine.hpp"
#include "ui/ui_controller.hpp"
#include <array>
#include <atomic>
#include <cstdint>

namespace {
constexpr uint32_t ButtonDebounceMs{25U};
constexpr uint32_t ButtonLongPressMs{500U};
constexpr uint32_t AccelResetTimeoutMs{160U};
constexpr uint32_t AccelTier1Ms{95U};
constexpr uint32_t AccelTier2Ms{50U};
constexpr uint32_t AccelTier3Ms{25U};
constexpr size_t EventQueueCapacity{16U};
constexpr size_t EventQueueMask{EventQueueCapacity - 1U};

struct EventQueue {
  std::array<UI::Event, EventQueueCapacity> buffer{};
  std::atomic<uint32_t> writeIdx{0U};
  std::atomic<uint32_t> readIdx{0U};

  void push(UI::Event ev) {
    const uint32_t w{writeIdx.load(std::memory_order_relaxed)};
    const uint32_t r{readIdx.load(std::memory_order_acquire)};
    if ((w - r) >= EventQueueCapacity) {
      return;
    }
    buffer[w & EventQueueMask] = ev;
    writeIdx.store(w + 1U, std::memory_order_release);
  }

  bool pop(UI::Event &out) {
    const uint32_t r{readIdx.load(std::memory_order_relaxed)};
    const uint32_t w{writeIdx.load(std::memory_order_acquire)};
    if (r == w) {
      return false;
    }
    out = buffer[r & EventQueueMask];
    readIdx.store(r + 1U, std::memory_order_release);
    return true;
  }
};

struct ButtonTracker {
  bool isPressed{false};
  bool isLongPressSent{false};
  uint32_t pressStartMs{0U};
  uint32_t lastEdgeMs{0U};
};

struct VelocityAccelerator {
  int8_t lastDir{0};
  uint32_t lastStepMs{0U};
  uint8_t fastStreak{0U};
  bool hasHistory{false};

  int8_t computeStep(int8_t dir, uint32_t nowMs) {
    if (!hasHistory || dir != lastDir) {
      hasHistory = true;
      lastDir = dir;
      lastStepMs = nowMs;
      fastStreak = 0U;
      return 1;
    }

    const uint32_t rawDtMs{nowMs - lastStepMs};
    lastStepMs = nowMs;

    // Guard against same-tick bursts (rawDtMs == 0 when >1 detent lands in one loop)
    const uint32_t dtMs{(rawDtMs == 0U) ? 28U : rawDtMs};

    if (dtMs >= AccelResetTimeoutMs || dtMs >= AccelTier1Ms) {
      fastStreak = 0U;
      return 1;
    }

    if (dtMs < AccelTier3Ms) {
      fastStreak = static_cast<uint8_t>(
          (fastStreak + 3U < 16U) ? (fastStreak + 3U) : 16U);
      return (fastStreak >= 6U) ? 10 : 5;
    }
    if (dtMs < AccelTier2Ms) {
      fastStreak = static_cast<uint8_t>(
          (fastStreak + 2U < 12U) ? (fastStreak + 2U) : 12U);
      return (fastStreak >= 4U) ? 5 : 2;
    }

    fastStreak = static_cast<uint8_t>(
        (fastStreak + 1U < 8U) ? (fastStreak + 1U) : 8U);
    return (fastStreak >= 2U) ? 2 : 1;
  }

  void reset() {
    lastDir = 0;
    fastStreak = 0U;
    hasHistory = false;
  }
};

struct UiInputState {
  TIM_HandleTypeDef *encoderTimer{nullptr};
  UART_HandleTypeDef *uart{nullptr};
  uint8_t uartRxByte{0U};
  std::atomic<bool> buttonIrqPending{false};
  uint16_t prevEncoderRawCount{0U};
  int16_t encoderSubCount{0};
  ButtonTracker button{};
  VelocityAccelerator accel{};
  EventQueue uartQueue{};
};

UiInputState uiInputState{};

void dispatchEvent(UiInputState &state, UI::Event ev, uint32_t nowMs) {
  if (ev == UI::Event::RotateCw) {
    const int8_t step{state.accel.computeStep(+1, nowMs)};
    UI::handleEvent(ev, step);
  } else if (ev == UI::Event::RotateCcw) {
    const int8_t step{state.accel.computeStep(-1, nowMs)};
    UI::handleEvent(ev, step);
  } else {
    state.accel.reset();
    UI::handleEvent(ev, 1);
  }
}

void processEncoder(UiInputState &state, uint32_t nowMs) {
  if (state.encoderTimer == nullptr) {
    return;
  }
  const uint16_t rawCurrentCount{
      static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(state.encoderTimer))};
  const int16_t rawDelta{
      static_cast<int16_t>(rawCurrentCount - state.prevEncoderRawCount)};
  state.prevEncoderRawCount = rawCurrentCount;

  // Keep quadrature x4 decoding and emit one UI step per 4 counts.
  state.encoderSubCount =
      static_cast<int16_t>(state.encoderSubCount + rawDelta);

  while (state.encoderSubCount >= 4) {
    dispatchEvent(state, UI::Event::RotateCw, nowMs);
    state.encoderSubCount = static_cast<int16_t>(state.encoderSubCount - 4);
  }
  while (state.encoderSubCount <= -4) {
    dispatchEvent(state, UI::Event::RotateCcw, nowMs);
    state.encoderSubCount = static_cast<int16_t>(state.encoderSubCount + 4);
  }
}

void processButton(UiInputState &state, uint32_t nowMs) {
  const bool pinHigh{BSP_PB_GetState(BUTTON_USER) == GPIO_PIN_SET};

  if (state.buttonIrqPending.exchange(false, std::memory_order_relaxed)) {
    if (!state.button.isPressed && pinHigh &&
        (nowMs - state.button.lastEdgeMs) >= ButtonDebounceMs) {
      state.button.isPressed = true;
      state.button.isLongPressSent = false;
      state.button.pressStartMs = nowMs;
      state.button.lastEdgeMs = nowMs;
    }
  }

  // Also allow polling-based press detection if EXTI edge was missed.
  if (!state.button.isPressed && pinHigh &&
      (nowMs - state.button.lastEdgeMs) >= ButtonDebounceMs) {
    state.button.isPressed = true;
    state.button.isLongPressSent = false;
    state.button.pressStartMs = nowMs;
    state.button.lastEdgeMs = nowMs;
  }

  if (state.button.isPressed) {
    if (pinHigh) {
      if (!state.button.isLongPressSent &&
          (nowMs - state.button.pressStartMs) >= ButtonLongPressMs) {
        dispatchEvent(state, UI::Event::LongPress, nowMs);
        state.button.isLongPressSent = true;
      }
    } else if ((nowMs - state.button.pressStartMs) >= ButtonDebounceMs) {
      if (!state.button.isLongPressSent) {
        dispatchEvent(state, UI::Event::Click, nowMs);
      }
      state.button.isPressed = false;
      state.button.lastEdgeMs = nowMs;
    }
  }
}

void drainUartEvents(UiInputState &state, uint32_t nowMs) {
  UI::Event ev{};
  while (state.uartQueue.pop(ev)) {
    dispatchEvent(state, ev, nowMs);
  }
}
} // namespace

namespace UiInput {
void initialize(TIM_HandleTypeDef &encoderTimer, UART_HandleTypeDef &uart) {
  uiInputState.encoderTimer = &encoderTimer;
  uiInputState.uart = &uart;
  uiInputState.prevEncoderRawCount =
      static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(uiInputState.encoderTimer));
  uiInputState.encoderSubCount = 0;
  uiInputState.button = ButtonTracker{};
  uiInputState.accel.reset();
  uiInputState.buttonIrqPending.store(false, std::memory_order_relaxed);

  HAL_UART_Receive_IT(uiInputState.uart, &uiInputState.uartRxByte, 1U);
}

void processLoop() {
  const uint32_t nowMs{HAL_GetTick()};
  processEncoder(uiInputState, nowMs);
  processButton(uiInputState, nowMs);
  drainUartEvents(uiInputState, nowMs);
  Display::processPendingTx();
  UI::tick(nowMs);
}

void onUartRxComplete(UART_HandleTypeDef *huart) {
  if (uiInputState.uart == nullptr || huart != uiInputState.uart) {
    return;
  }

  const char cmd{static_cast<char>(uiInputState.uartRxByte)};
  if (cmd == 'D' || cmd == 'd' || cmd == '+') {
    uiInputState.uartQueue.push(UI::Event::RotateCw);
  } else if (cmd == 'A' || cmd == 'a' || cmd == '-') {
    uiInputState.uartQueue.push(UI::Event::RotateCcw);
  } else if (cmd == 'E' || cmd == 'e' || cmd == ' ' || cmd == '\r') {
    uiInputState.uartQueue.push(UI::Event::Click);
  } else if (cmd == 'R' || cmd == 'r' || cmd == '\x1b') {
    uiInputState.uartQueue.push(UI::Event::LongPress);
  } else if (cmd == 'S' || cmd == 's') {
    // Full keyframe sync requested by simulator on connect / reconnect.
    Display::invalidateAll();
    UI::requestRender();
  }

  HAL_UART_Receive_IT(uiInputState.uart, &uiInputState.uartRxByte, 1U);
}

void onUartError(UART_HandleTypeDef *huart) {
  if (uiInputState.uart == nullptr || huart != uiInputState.uart) {
    return;
  }
  __HAL_UART_CLEAR_OREFLAG(huart);
  HAL_UART_Receive_IT(uiInputState.uart, &uiInputState.uartRxByte, 1U);
}

void onUserButtonInterrupt(Button_TypeDef button) {
  if (button == BUTTON_USER) {
    uiInputState.buttonIrqPending.store(true, std::memory_order_relaxed);
  }
}
} // namespace UiInput
