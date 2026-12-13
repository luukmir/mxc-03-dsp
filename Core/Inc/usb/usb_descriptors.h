/**
 * @file usb_descriptors.h
 * @brief UAC 1.0 Full-Duplex (Speaker + Mic + Feedback) descriptor definitions for MXC-03.
 */

#ifndef USB_DESCRIPTORS_H_
#define USB_DESCRIPTORS_H_

#ifdef __cplusplus
extern "C" {
#endif

//--------------------------------------------------------------------+
// Interface & Endpoint Assignments
//--------------------------------------------------------------------+
enum {
  ITF_NUM_AUDIO_CONTROL = 0,
  ITF_NUM_AUDIO_STREAMING_SPK,
  ITF_NUM_AUDIO_STREAMING_MIC,
  ITF_NUM_TOTAL
};

#define EPNUM_AUDIO_OUT   0x01U // Speaker ISO OUT
#define EPNUM_AUDIO_FB    0x81U // Speaker Explicit Feedback ISO IN (10.14, 3 bytes)
#define EPNUM_AUDIO_IN    0x82U // Microphone ISO IN

//--------------------------------------------------------------------+
// UAC 1.0 Audio Control Entity IDs
//--------------------------------------------------------------------+
// Speaker (Playback: Host -> MXC-03)
#define UAC1_ENTITY_SPK_INPUT_TERMINAL   0x01U
#define UAC1_ENTITY_SPK_FEATURE_UNIT     0x02U
#define UAC1_ENTITY_SPK_OUTPUT_TERMINAL  0x03U

// Microphone (Recording: MXC-03 -> Host)
#define UAC1_ENTITY_MIC_INPUT_TERMINAL   0x04U
#define UAC1_ENTITY_MIC_FEATURE_UNIT     0x05U
#define UAC1_ENTITY_MIC_OUTPUT_TERMINAL  0x06U

//--------------------------------------------------------------------+
// Audio Format Constants (48 kHz / 16-bit / Stereo Full-Duplex)
//--------------------------------------------------------------------+
#define MXC_USB_AUDIO_SAMPLE_RATE        48000U
#define MXC_USB_AUDIO_N_CHANNELS_RX      2U
#define MXC_USB_AUDIO_BYTES_PER_SAMPLE_RX 2U
#define MXC_USB_AUDIO_BITS_PER_SAMPLE_RX 16U

#define MXC_USB_AUDIO_N_CHANNELS_TX      2U
#define MXC_USB_AUDIO_BYTES_PER_SAMPLE_TX 2U
#define MXC_USB_AUDIO_BITS_PER_SAMPLE_TX 16U

#ifdef __cplusplus
}
#endif

#endif /* USB_DESCRIPTORS_H_ */
