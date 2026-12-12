/**
 * @file link_sync.hpp
 * @brief I2S LinkSync receiver handshake and fade-in control for Front USB (F411).
 */

#pragma once

#include "arm_math.h"
#include "audio_system.hpp"
#include <cstdint>

namespace LinkSync {
constexpr uint16_t DummyPatternLeft{0x96A5};
constexpr uint16_t DummyPatternRight{0x5A69};
constexpr uint32_t StableBlocksRequired{8};
constexpr uint32_t LockCheckWords{32};
constexpr uint32_t FrontUsbFadeInFrames{AudioConfig::SampleRate / 50U};

/** @brief Runtime LinkSync state (visible to debugger Live Expressions). */
struct State {
  volatile uint32_t stableBlocks{0U};
  volatile uint32_t readyAsserted{0U};
  volatile uint32_t lockAcquired{0U};
  volatile uint32_t f411ReadyWasAsserted{0U};
  volatile uint32_t fadeFrameIndex{0U};
  volatile uint32_t fadeActive{0U};
};

/** @brief Global LinkSync state instance. */
extern State gState;

/** @brief Initialize LinkSync GPIO output and state before starting SAI DMA. */
void initialize();

/** @brief Sync initial F411_READY_IN state after peripheral startup. */
void syncInitialReadyState();

/** @brief Poll F411_READY_IN in main loop and clear buffers/state on disconnect. */
void pollDisconnect();

/**
 * @brief Analyze a received Front USB SAI1_A half-buffer and advance handshake.
 * @param start Start sample index in frontUSBRxBuffer.
 */
void onFrontUsbBlockReceived(uint32_t start);

/** @brief Query whether Front USB stream lock is currently acquired. */
bool isFrontUsbLocked();

/**
 * @brief Return per-frame fade-in multiplier in [0.0f, 1.0f] and advance ramp.
 * @return Linear fade gain.
 */
float32_t consumeFadeGain();
} // namespace LinkSync
