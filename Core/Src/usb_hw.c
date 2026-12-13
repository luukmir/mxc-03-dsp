/**
 * @file usb_hw.c
 * @brief STM32H723 USB_OTG_HS (embedded FS PHY) hardware initialization for TinyUSB.
 */

#include "usb_hw.h"
#include "main.h"
#include "tusb.h"

void USB_HW_Init(void) {
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  // Select HSI48 (48 MHz) as USB clock source.
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInitStruct.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
    Error_Handler();
  }

  // Enable CRS (Clock Recovery System) locked to USB1 SOF so internal HSI48
  // stays within USB Full-Speed +/-0.25% tolerance across temperature drift.
  __HAL_RCC_CRS_CLK_ENABLE();
  RCC_CRSInitTypeDef crsInit = {0};
  crsInit.Prescaler = RCC_CRS_SYNC_DIV1;
  crsInit.Source = RCC_CRS_SYNC_SOURCE_USB1;
  crsInit.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  crsInit.ReloadValue = RCC_CRS_RELOADVALUE_DEFAULT;
  crsInit.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;
  crsInit.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
  HAL_RCCEx_CRSConfig(&crsInit);

  // Enable USB VDD33USB voltage level detector.
  HAL_PWREx_EnableUSBVoltageDetector();

  // Configure USB_OTG_HS embedded FS PHY pins: PA11 (DM), PA12 (DP), PA8 (SOF).
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_11 | GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG1_HS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // Enable USB_OTG_HS peripheral clock.
  __HAL_RCC_USB_OTG_HS_CLK_ENABLE();

  // Disable hardware VBUS sensing (PA9 not connected; force B-session valid).
  tud_configure_dwc2_t cfg = CFG_TUD_CONFIGURE_DWC2_DEFAULT;
  cfg.vbus_sensing = false;
  tud_configure(0, TUD_CFGID_DWC2, &cfg);

  // Set USB IRQ priority (enabled inside tusb_init() -> dcd_int_enable(0)).
  // Keep higher priority than BDMA audio DSP/ASRC (2) so ISO framing never slips.
  HAL_NVIC_SetPriority(OTG_HS_IRQn, 1, 0);
}

uint32_t tusb_time_millis_api(void) {
  return HAL_GetTick();
}
