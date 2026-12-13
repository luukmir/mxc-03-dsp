/**
 * @file main.h
 * @brief Minimal HAL GPIO stub for host unit testing of LinkSync.
 */

#pragma once

#include <cstdint>

typedef enum { GPIO_PIN_RESET = 0U, GPIO_PIN_SET = 1U } GPIO_PinState;

struct MockGpioPort {
  uint32_t dummy;
};

using GPIO_TypeDef = MockGpioPort;

namespace MockHal {
inline GPIO_TypeDef &portF() {
  static GPIO_TypeDef port{0U};
  return port;
}

inline GPIO_PinState &h723ReadyOut() {
  static GPIO_PinState state{GPIO_PIN_RESET};
  return state;
}

inline GPIO_PinState &f411ReadyIn() {
  static GPIO_PinState state{GPIO_PIN_RESET};
  return state;
}

inline void reset() {
  h723ReadyOut() = GPIO_PIN_RESET;
  f411ReadyIn() = GPIO_PIN_RESET;
}
} // namespace MockHal

#define H723_READY_OUT_GPIO_Port (&MockHal::portF())
#define H723_READY_OUT_Pin static_cast<uint16_t>(0x0080U)
#define F411_READY_IN_GPIO_Port (&MockHal::portF())
#define F411_READY_IN_Pin static_cast<uint16_t>(0x0100U)

inline void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin,
                              GPIO_PinState state) {
  if (port == H723_READY_OUT_GPIO_Port && pin == H723_READY_OUT_Pin) {
    MockHal::h723ReadyOut() = state;
  }
}

inline GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin) {
  if (port == F411_READY_IN_GPIO_Port && pin == F411_READY_IN_Pin) {
    return MockHal::f411ReadyIn();
  }
  return GPIO_PIN_RESET;
}
