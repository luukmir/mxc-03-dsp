/**
 * @file tusb_config.h
 * @brief TinyUSB configuration for MXC-03 (STM32H723ZG, UAC 1.0 Full-Duplex on FS PHY).
 */

#ifndef TUSB_CONFIG_H_
#define TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "usb/usb_descriptors.h"

//--------------------------------------------------------------------
// Common Configuration
//--------------------------------------------------------------------
#define CFG_TUSB_MCU              OPT_MCU_STM32H7
#define CFG_TUSB_OS               OPT_OS_NONE
#define CFG_TUSB_DEBUG            0

// STM32H723 has only one USB peripheral (USB_OTG_HS), which TinyUSB maps to rhport 0.
// NUCLEO-H723ZG uses the embedded Full-Speed PHY on PA11/PA12 (no external ULPI PHY).
#define CFG_TUSB_RHPORT0_MODE     (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN        __attribute__((aligned(4)))

//--------------------------------------------------------------------
// Device Configuration
//--------------------------------------------------------------------
#define CFG_TUD_ENABLED           1
#define CFG_TUD_MAX_SPEED         OPT_MODE_FULL_SPEED
#define CFG_TUD_ENDPOINT0_SIZE    64

// VBUS sensing pin (PA9) is not used in MXC-03 hardware configuration.
#define CFG_TUD_VBUS_DETECT_HW    0

//--------------------------------------------------------------------
// Class Configuration
//--------------------------------------------------------------------
#define CFG_TUD_AUDIO             1
#define CFG_TUD_CDC               0
#define CFG_TUD_MSC               0
#define CFG_TUD_HID               0
#define CFG_TUD_MIDI              0
#define CFG_TUD_VENDOR            0

//--------------------------------------------------------------------
// Audio Class Configuration (UAC 1.0 Full-Duplex: Speaker + Mic + Feedback)
//--------------------------------------------------------------------
#define CFG_TUD_AUDIO_CTRL_BUF_SZ                       64

// Speaker (OUT) + Explicit Feedback (IN)
#define CFG_TUD_AUDIO_ENABLE_EP_OUT                     1
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP                1
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX \
  TUD_AUDIO_EP_SIZE(false, MXC_USB_AUDIO_SAMPLE_RATE, \
                    MXC_USB_AUDIO_BYTES_PER_SAMPLE_RX, \
                    MXC_USB_AUDIO_N_CHANNELS_RX)
// At least 4x max packet size for FIFO-based feedback / jitter absorption (784 B).
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ           (4 * CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX)

// Microphone (IN)
// Disable TinyUSB's built-in EP IN flow control (its ctrl_blackout=10 limits
// 48 kHz rate adjustment to +/-0.19%) and instead drive exact 47/48/49-frame
// packets from mainUSBTxBuffer inside tud_audio_tx_done_isr() (+/-2.08% range).
#define CFG_TUD_AUDIO_ENABLE_EP_IN                      1
#define CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL                0
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX \
  TUD_AUDIO_EP_SIZE(false, MXC_USB_AUDIO_SAMPLE_RATE, \
                    MXC_USB_AUDIO_BYTES_PER_SAMPLE_TX, \
                    MXC_USB_AUDIO_N_CHANNELS_TX)
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ            (4 * CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX)

#define CFG_TUD_AUDIO_ENABLE_INTERRUPT_EP               0

#ifdef __cplusplus
}
#endif

#endif /* TUSB_CONFIG_H_ */
