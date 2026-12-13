/**
 * @file usb_hw.h
 * @brief STM32H723 USB_OTG_HS (embedded FS PHY) hardware initialization for TinyUSB.
 */

#ifndef USB_HW_H_
#define USB_HW_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configure USB HSI48 clock, voltage detector, GPIO (PA8/PA11/PA12),
 *        DWC2 VBUS option, and OTG_HS NVIC priority prior to tusb_init().
 */
void USB_HW_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* USB_HW_H_ */
