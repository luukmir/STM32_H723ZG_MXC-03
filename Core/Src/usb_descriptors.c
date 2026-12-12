/**
 * @file usb_descriptors.c
 * @brief USB descriptors for MXC-03 (Step 1 minimal stub; UAC 1.0 Full-Duplex in Step 2).
 */

#include "tusb.h"
#include <string.h>

//--------------------------------------------------------------------+
// Device Descriptor
//--------------------------------------------------------------------+
static tusb_desc_device_t const desc_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0x00,
    .bDeviceSubClass = 0x00,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,

    .idVendor = 0x0483,  // STMicroelectronics VID (development)
    .idProduct = 0x5731, // MXC-03 TinyUSB PID (distinct from legacy ST stack)
    .bcdDevice = 0x0100,

    .iManufacturer = 0x01,
    .iProduct = 0x02,
    .iSerialNumber = 0x03,

    .bNumConfigurations = 0x01,
};

uint8_t const *tud_descriptor_device_cb(void) {
  return (uint8_t const *)&desc_device;
}

//--------------------------------------------------------------------+
// Configuration Descriptor (Step 1 minimal placeholder)
//--------------------------------------------------------------------+
static uint8_t const desc_configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, 0, 0, TUD_CONFIG_DESC_LEN, 0x00, 100),
};

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
  (void)index;
  return desc_configuration;
}

//--------------------------------------------------------------------+
// String Descriptors
//--------------------------------------------------------------------+
static char const *string_desc_arr[] = {
    (const char[]){0x09, 0x04}, // 0: English (0x0409)
    "MXC Project",              // 1: Manufacturer
    "MXC-03",                   // 2: Product
    "MXC03-0001",               // 3: Serial
};

static uint16_t desc_str[32 + 1];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
  (void)langid;
  size_t chr_count;

  if (index == 0U) {
    memcpy(&desc_str[1], string_desc_arr[0], 2);
    chr_count = 1U;
  } else {
    if (index >= (sizeof(string_desc_arr) / sizeof(string_desc_arr[0]))) {
      return NULL;
    }

    const char *str = string_desc_arr[index];
    chr_count = strlen(str);
    size_t const max_count = (sizeof(desc_str) / sizeof(desc_str[0])) - 1U;
    if (chr_count > max_count) {
      chr_count = max_count;
    }

    for (size_t i = 0; i < chr_count; ++i) {
      desc_str[1 + i] = (uint16_t)str[i];
    }
  }

  desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2U * chr_count + 2U));
  return desc_str;
}
