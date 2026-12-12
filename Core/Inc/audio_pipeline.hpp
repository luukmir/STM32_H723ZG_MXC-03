/**
 * @file audio_pipeline.hpp
 * @brief Real-time 1 ms audio block processing and mixing pipeline.
 */

#pragma once

#include <cstdint>

namespace AudioPipeline {
/**
 * @brief Process the first half of the double-buffered SAI4 DMA block.
 */
void onMainAdcHalfComplete();

/**
 * @brief Process the second half of the double-buffered SAI4 DMA block.
 */
void onMainAdcFullComplete();
} // namespace AudioPipeline
