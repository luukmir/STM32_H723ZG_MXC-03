/**
 * @file tusb_config.h
 * @brief TinyUSB configuration for MXC-03 (STM32H723ZG, USB_OTG_HS embedded FS PHY).
 */

#ifndef TUSB_CONFIG_H_
#define TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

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
// Step 1: Minimal bring-up (Audio class will be enabled in Step 2).
#define CFG_TUD_AUDIO             0
#define CFG_TUD_CDC               0
#define CFG_TUD_MSC               0
#define CFG_TUD_HID               0
#define CFG_TUD_MIDI              0
#define CFG_TUD_VENDOR            0

#ifdef __cplusplus
}
#endif

#endif /* TUSB_CONFIG_H_ */
