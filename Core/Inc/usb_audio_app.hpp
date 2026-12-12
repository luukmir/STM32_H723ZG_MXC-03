/**
 * @file usb_audio_app.hpp
 * @brief TinyUSB UAC 1.0 Full-Duplex control state and Live Expressions diagnostics.
 */

#pragma once

#include <cstdint>

namespace UsbAudio {
constexpr int16_t VolumeMinDb256{-20480}; // -80.0 dB (1/256 dB units)
constexpr int16_t VolumeMaxDb256{1536};   //  +6.0 dB
constexpr int16_t VolumeResDb256{128};    //   0.5 dB

/** @brief Diagnostic snapshot for STM32CubeIDE Live Expressions. */
struct DebugState {
  volatile uint32_t mounted{0U};
  volatile uint32_t suspended{0U};
  volatile uint32_t mountCnt{0U};
  volatile uint32_t umountCnt{0U};
  volatile uint32_t spkAlt{0U};
  volatile uint32_t micAlt{0U};
  volatile uint32_t setItfCnt{0U};
  volatile uint32_t closeEpCnt{0U};
  volatile uint32_t ctrlGetCnt{0U};
  volatile uint32_t ctrlSetCnt{0U};
  volatile uint32_t ctrlUnsupportedCnt{0U};
  volatile uint8_t lastUnsupportedEntity{0U};
  volatile uint8_t lastUnsupportedSel{0U};
  volatile uint8_t lastUnsupportedReq{0U};
  volatile uint8_t spkMuteMaster{0U};
  volatile int16_t spkVolMasterDb256{0};
  volatile uint8_t micMuteMaster{0U};
  volatile int16_t micVolMasterDb256{0};
  volatile uint32_t currentSampleRate{48000U};
};

/** @brief Query whether Speaker (OUT) interface is active (Alt 1). */
bool isSpeakerStreaming();

/** @brief Query whether Microphone (IN) interface is active (Alt 1). */
bool isMicStreaming();

/** @brief Query effective Speaker mute state (master or both channels muted). */
bool isSpeakerMuted();

/** @brief Query effective Microphone mute state (master or both channels muted). */
bool isMicMuted();

/** @brief Get Speaker master volume in 1/256 dB units. */
int16_t getSpeakerVolumeDb256();

/** @brief Get Microphone master volume in 1/256 dB units. */
int16_t getMicVolumeDb256();
} // namespace UsbAudio

/** @brief Global diagnostic variable for STM32CubeIDE Live Expressions. */
extern UsbAudio::DebugState gUsbAudioDbg;
