/**
 * @file audio_pipeline.cpp
 * @brief Real-time 1 ms audio block processing and mixing pipeline.
 */

#include "audio_pipeline.hpp"
#include "audio_system.hpp"
#include "effects_chain.hpp"
#include "link_sync.hpp"
#include "usb_audio_app.hpp"
#include <array>
#include <atomic>

// C-linkage diagnostic counters referenced by usbd_audio.c / usbd_audio_if.c.
extern "C" {
volatile uint32_t g_debug_samples_in = 0U;
volatile uint32_t g_debug_samples_out = 0U;
volatile uint32_t g_debug_dma_half_callbacks = 0U;
volatile uint32_t g_debug_dma_full_callbacks = 0U;
}

namespace AudioPipeline {
namespace {
std::atomic<RecordSource> currentRecordSource{RecordSource::AdcPostFx};

void processADCMonoLeftChannelInput(uint32_t start, uint32_t numFrames) {
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const float32_t leftSample{static_cast<float32_t>(ADCRxBuffer[i]) *
                               Audio::Convert::Int32ToFloat};
    Mixer::chLeft[j] = leftSample * Mixer::param.gainADCLeft;
    Mixer::chRight[j] = leftSample * Mixer::param.gainADCLeft;
  }
}

void processADCMonoRightChannelInput(uint32_t start, uint32_t numFrames) {
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const float32_t rightSample{static_cast<float32_t>(ADCRxBuffer[i + 1U]) *
                                Audio::Convert::Int32ToFloat};
    Mixer::chLeft[j] += rightSample * Mixer::param.gainADCRight;
    Mixer::chRight[j] += rightSample * Mixer::param.gainADCRight;
  }
}

void mixMainUSBAudio(uint32_t numFrames, uint32_t numSamples) {
  if (!UsbAudio::isSpeakerStreaming()) {
    return;
  }

  static std::array<int16_t, AudioConfig::FramesPerBlock * 2U> usbTemp{};

  // Always drain the ring buffer while streaming (even if muted) so feedback
  // stays locked and the buffer never overruns.
  mainUSBRxBuffer.read(usbTemp.data(), numSamples);
  g_debug_samples_out += numSamples;

  const float32_t gainLeft{Mixer::param.gainMainUSB *
                           UsbAudio::getSpeakerGainLeft()};
  const float32_t gainRight{Mixer::param.gainMainUSB *
                            UsbAudio::getSpeakerGainRight()};
  if (gainLeft == 0.0f && gainRight == 0.0f) {
    return;
  }

  for (uint32_t j = 0U; j < numFrames; ++j) {
    const float32_t usbLeft{static_cast<float32_t>(usbTemp[j * 2U]) *
                            Audio::Convert::Int16ToFloat};
    const float32_t usbRight{static_cast<float32_t>(usbTemp[j * 2U + 1U]) *
                             Audio::Convert::Int16ToFloat};
    Mixer::chLeft[j] += usbLeft * gainLeft;
    Mixer::chRight[j] += usbRight * gainRight;
  }
}

void mixFrontUSBAudio(uint32_t start, uint32_t numFrames) {
  if (!LinkSync::isFrontUsbLocked()) {
    return;
  }

  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const int16_t usbLeftRaw{
        static_cast<int16_t>(frontUSBRxBuffer[i] & 0xFFFF)};
    const int16_t usbRightRaw{
        static_cast<int16_t>(frontUSBRxBuffer[i + 1U] & 0xFFFF)};
    const float32_t usbLeft{static_cast<float32_t>(usbLeftRaw) *
                            Audio::Convert::Int16ToFloat};
    const float32_t usbRight{static_cast<float32_t>(usbRightRaw) *
                             Audio::Convert::Int16ToFloat};
    const float32_t fadeGain{LinkSync::consumeFadeGain()};

    Mixer::chLeft[j] += usbLeft * Mixer::param.gainFrontUSB * fadeGain;
    Mixer::chRight[j] += usbRight * Mixer::param.gainFrontUSB * fadeGain;
  }
}

void mixRearUSBAudio(uint32_t start, uint32_t numFrames) {
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const int16_t usbLeftRaw{static_cast<int16_t>(rearUSBRxBuffer[i] & 0xFFFF)};
    const int16_t usbRightRaw{
        static_cast<int16_t>(rearUSBRxBuffer[i + 1U] & 0xFFFF)};
    const float32_t usbLeft{static_cast<float32_t>(usbLeftRaw) *
                            Audio::Convert::Int16ToFloat};
    const float32_t usbRight{static_cast<float32_t>(usbRightRaw) *
                             Audio::Convert::Int16ToFloat};

    Mixer::chLeft[j] += usbLeft * Mixer::param.gainRearUSB;
    Mixer::chRight[j] += usbRight * Mixer::param.gainRearUSB;
  }
}

void captureMainUSBAudio(uint32_t numFrames, float32_t masterScale) {
  if (!UsbAudio::isMicStreaming()) {
    return;
  }

  static std::array<int16_t, AudioConfig::FramesPerBlock * 2U> usbTxTemp{};

  const float32_t gainLeft{masterScale * UsbAudio::getMicGainLeft()};
  const float32_t gainRight{masterScale * UsbAudio::getMicGainRight()};

  for (uint32_t j = 0U; j < numFrames; ++j) {
    const float32_t leftSample{
        Audio::Convert::clampSample(Mixer::chLeft[j] * gainLeft)};
    const float32_t rightSample{
        Audio::Convert::clampSample(Mixer::chRight[j] * gainRight)};

    usbTxTemp[j * 2U] =
        static_cast<int16_t>(leftSample * Audio::Convert::FloatToInt16);
    usbTxTemp[j * 2U + 1U] =
        static_cast<int16_t>(rightSample * Audio::Convert::FloatToInt16);
  }

  mainUSBTxBuffer.write(usbTxTemp.data(), numFrames * 2U);
}

void processOutput(uint32_t start, uint32_t numFrames) {
  for (uint32_t i = start, j = 0U; j < numFrames; ++j, i += 2U) {
    const float32_t leftOut{
        Audio::Convert::clampSample(Mixer::chLeft[j] * Mixer::param.gainMaster)};
    const float32_t rightOut{
        Audio::Convert::clampSample(Mixer::chRight[j] * Mixer::param.gainMaster)};

    monitorTxBuffer[i] =
        static_cast<int32_t>(leftOut * Audio::Convert::FloatToInt32);
    monitorTxBuffer[i + 1U] =
        static_cast<int32_t>(rightOut * Audio::Convert::FloatToInt32);
  }
}

void processBlock(uint32_t start, uint32_t end) {
  const uint32_t numSamples{end - start};
  const uint32_t numFrames{numSamples / 2U};
  const RecordSource recSrc{
      currentRecordSource.load(std::memory_order_relaxed)};

  processADCMonoLeftChannelInput(start, numFrames);
  processADCMonoRightChannelInput(start, numFrames);
  FX::processChain(Mixer::chLeft.data(), Mixer::chRight.data(), numFrames);
  if (recSrc == RecordSource::AdcPostFx) {
    captureMainUSBAudio(numFrames, 1.0f);
  }
  mixMainUSBAudio(numFrames, numSamples);
  mixFrontUSBAudio(start, numFrames);
  mixRearUSBAudio(start, numFrames);
  if (recSrc == RecordSource::MasterLoopback) {
    captureMainUSBAudio(numFrames, Mixer::param.gainMaster);
  }
  processOutput(start, numFrames);
}
} // namespace

void onMainAdcHalfComplete() {
  ++g_debug_dma_half_callbacks;
  processBlock(0U, AudioConfig::DMABufferSize / 2U);
}

void onMainAdcFullComplete() {
  ++g_debug_dma_full_callbacks;
  processBlock(AudioConfig::DMABufferSize / 2U, AudioConfig::DMABufferSize);
}

void setRecordSource(RecordSource source) {
  currentRecordSource.store(source, std::memory_order_relaxed);
  gUsbAudioDbg.recordSource = static_cast<uint8_t>(source);
}

RecordSource getRecordSource() {
  return currentRecordSource.load(std::memory_order_relaxed);
}
} // namespace AudioPipeline
