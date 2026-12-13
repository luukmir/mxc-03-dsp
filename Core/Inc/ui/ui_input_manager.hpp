/**
 * @file ui_input_manager.hpp
 * @brief 1-encoder 1-button input manager and UART simulator bridge.
 */

#pragma once

#include "stm32h7xx_nucleo.h"

namespace UiInput {
/**
 * @brief Initialize encoder timer and UART command reception.
 * @param encoderTimer Timer configured in quadrature encoder mode.
 * @param uart UART handle used for OLED simulator input.
 */
void initialize(TIM_HandleTypeDef &encoderTimer, UART_HandleTypeDef &uart);

/**
 * @brief Poll encoder/button, drain event queue, tick live UI, flush display TX.
 */
void processLoop();

/**
 * @brief Handle UART RX complete callback (runs in USART ISR).
 */
void onUartRxComplete(UART_HandleTypeDef *huart);

/**
 * @brief Recover UART RX reception if an overrun/framing error occurs.
 */
void onUartError(UART_HandleTypeDef *huart);

/**
 * @brief Handle USER button interrupt callback (runs in EXTI ISR).
 */
void onUserButtonInterrupt(Button_TypeDef button);
} // namespace UiInput
