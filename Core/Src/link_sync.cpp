/**
 * @file link_sync.cpp
 * @brief I2S LinkSync receiver handshake and fade-in implementation.
 */

#include "link_sync.hpp"
#include "main.h"
#include <algorithm>

namespace LinkSync {
State gState{};

namespace {
void setH723Ready(bool active) {
  HAL_GPIO_WritePin(H723_READY_OUT_GPIO_Port, H723_READY_OUT_Pin,
                    active ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool isF411ReadyAsserted() {
  return HAL_GPIO_ReadPin(F411_READY_IN_GPIO_Port, F411_READY_IN_Pin) ==
         GPIO_PIN_SET;
}

void clearLockState() {
  gState.stableBlocks = 0U;
  gState.readyAsserted = 0U;
  gState.lockAcquired = 0U;
  gState.fadeFrameIndex = 0U;
  gState.fadeActive = 0U;
  setH723Ready(false);
}

void clearFrontUsbRxBuffer() {
  std::fill(frontUSBRxBuffer.begin(), frontUSBRxBuffer.end(), 0);
}

bool isDummyPatternStable(uint32_t start) {
  const uint32_t maxWords = AudioConfig::DMABufferSize - start;
  const uint32_t wordsToCheck =
      (LockCheckWords < maxWords) ? LockCheckWords : maxWords;

  for (uint32_t i = 0U; i + 1U < wordsToCheck; i += 2U) {
    const uint16_t leftSample =
        static_cast<uint16_t>(frontUSBRxBuffer[start + i] & 0xFFFF);
    const uint16_t rightSample =
        static_cast<uint16_t>(frontUSBRxBuffer[start + i + 1U] & 0xFFFF);
    if (leftSample != DummyPatternLeft || rightSample != DummyPatternRight) {
      return false;
    }
  }

  return true;
}

bool hasAnyDummyPatternPair(uint32_t start) {
  const uint32_t maxWords = AudioConfig::DMABufferSize - start;
  const uint32_t wordsToCheck =
      (AudioConfig::SamplesPerBlock < maxWords) ? AudioConfig::SamplesPerBlock
                                                : maxWords;

  for (uint32_t i = 0U; i + 1U < wordsToCheck; i += 2U) {
    const uint16_t leftSample =
        static_cast<uint16_t>(frontUSBRxBuffer[start + i] & 0xFFFF);
    const uint16_t rightSample =
        static_cast<uint16_t>(frontUSBRxBuffer[start + i + 1U] & 0xFFFF);
    if (leftSample == DummyPatternLeft && rightSample == DummyPatternRight) {
      return true;
    }
  }

  return false;
}
} // namespace

void initialize() {
  clearLockState();
  gState.f411ReadyWasAsserted = 0U;
}

void syncInitialReadyState() {
  gState.f411ReadyWasAsserted = isF411ReadyAsserted() ? 1U : 0U;
}

void pollDisconnect() {
  const bool isReadyNow = isF411ReadyAsserted();
  if (!isReadyNow) {
    if (gState.f411ReadyWasAsserted != 0U) {
      clearFrontUsbRxBuffer();
    }

    if (gState.lockAcquired != 0U || gState.readyAsserted != 0U ||
        gState.stableBlocks != 0U) {
      clearLockState();
    }
  }
  gState.f411ReadyWasAsserted = isReadyNow ? 1U : 0U;
}

void onFrontUsbBlockReceived(uint32_t start) {
  if (!isF411ReadyAsserted()) {
    clearLockState();
    return;
  }

  if (gState.lockAcquired != 0U) {
    return;
  }

  if (gState.readyAsserted != 0U) {
    // Wait until F411 has switched out of the dummy sync pattern completely
    // so no dummy DC samples leak into the fade-in start.
    if (!hasAnyDummyPatternPair(start)) {
      gState.fadeFrameIndex = 0U;
      gState.fadeActive = 1U;
      gState.lockAcquired = 1U;
    }
    return;
  }

  if (isDummyPatternStable(start)) {
    if (gState.stableBlocks < StableBlocksRequired) {
      ++gState.stableBlocks;
    }
  } else {
    gState.stableBlocks = 0U;
  }

  if (gState.stableBlocks >= StableBlocksRequired) {
    gState.readyAsserted = 1U;
    setH723Ready(true);
  }
}

bool isFrontUsbLocked() { return gState.lockAcquired != 0U; }

float32_t consumeFadeGain() {
  if (gState.fadeActive == 0U) {
    return 1.0f;
  }

  if (gState.fadeFrameIndex < FrontUsbFadeInFrames) {
    const float32_t gain =
        static_cast<float32_t>(gState.fadeFrameIndex) /
        static_cast<float32_t>(FrontUsbFadeInFrames);
    ++gState.fadeFrameIndex;
    return gain;
  }

  gState.fadeActive = 0U;
  return 1.0f;
}
} // namespace LinkSync
