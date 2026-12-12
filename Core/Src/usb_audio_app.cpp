/**
 * @file usb_audio_app.cpp
 * @brief TinyUSB UAC 1.0 Full-Duplex control callbacks and runtime state (Step 2).
 */

#include "usb_audio_app.hpp"
#include "tusb.h"
#include "usb_descriptors.h"

UsbAudio::DebugState gUsbAudioDbg{};

namespace {
constexpr uint8_t ChannelCountWithMaster{3U}; // 0: Master, 1: Left, 2: Right

struct FeatureUnitState {
  uint8_t mute[ChannelCountWithMaster]{0U, 0U, 0U};
  int16_t volumeDb256[ChannelCountWithMaster]{0, 0, 0};
};

FeatureUnitState spkFeature{};
FeatureUnitState micFeature{};
uint32_t currentSampleRate{MXC_USB_AUDIO_SAMPLE_RATE};

int16_t clampVolumeDb256(int16_t vol) {
  if (vol < UsbAudio::VolumeMinDb256) {
    return UsbAudio::VolumeMinDb256;
  }
  if (vol > UsbAudio::VolumeMaxDb256) {
    return UsbAudio::VolumeMaxDb256;
  }
  return vol;
}

FeatureUnitState *findFeatureUnit(uint8_t entityId) {
  if (entityId == UAC1_ENTITY_SPK_FEATURE_UNIT) {
    return &spkFeature;
  }
  if (entityId == UAC1_ENTITY_MIC_FEATURE_UNIT) {
    return &micFeature;
  }
  return nullptr;
}

void syncDebugMirror() {
  gUsbAudioDbg.spkMuteMaster = spkFeature.mute[0];
  gUsbAudioDbg.spkVolMasterDb256 = spkFeature.volumeDb256[0];
  gUsbAudioDbg.micMuteMaster = micFeature.mute[0];
  gUsbAudioDbg.micVolMasterDb256 = micFeature.volumeDb256[0];
  gUsbAudioDbg.currentSampleRate = currentSampleRate;
}

void recordUnsupported(uint8_t entityOrEp, uint8_t ctrlSel, uint8_t bRequest) {
  ++gUsbAudioDbg.ctrlUnsupportedCnt;
  gUsbAudioDbg.lastUnsupportedEntity = entityOrEp;
  gUsbAudioDbg.lastUnsupportedSel = ctrlSel;
  gUsbAudioDbg.lastUnsupportedReq = bRequest;
}

bool handleFeatureUnitGet(uint8_t rhport,
                          tusb_control_request_t const *pRequest,
                          FeatureUnitState &fu) {
  const uint8_t channelNum = TU_U16_LOW(pRequest->wValue);
  const uint8_t ctrlSel = TU_U16_HIGH(pRequest->wValue);

  if (channelNum >= ChannelCountWithMaster) {
    return false;
  }

  switch (ctrlSel) {
  case AUDIO10_FU_CTRL_MUTE:
    if (pRequest->bRequest == AUDIO10_CS_REQ_GET_CUR) {
      uint8_t muteVal = fu.mute[channelNum];
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &muteVal,
                                                        sizeof(muteVal));
    }
    return false;

  case AUDIO10_FU_CTRL_VOLUME:
    switch (pRequest->bRequest) {
    case AUDIO10_CS_REQ_GET_CUR: {
      int16_t cur = fu.volumeDb256[channelNum];
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest, &cur,
                                                        sizeof(cur));
    }
    case AUDIO10_CS_REQ_GET_MIN: {
      int16_t minVol = UsbAudio::VolumeMinDb256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &minVol,
                                                        sizeof(minVol));
    }
    case AUDIO10_CS_REQ_GET_MAX: {
      int16_t maxVol = UsbAudio::VolumeMaxDb256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &maxVol,
                                                        sizeof(maxVol));
    }
    case AUDIO10_CS_REQ_GET_RES: {
      int16_t resVol = UsbAudio::VolumeResDb256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &resVol,
                                                        sizeof(resVol));
    }
    default:
      return false;
    }

  default:
    return false;
  }
}

bool handleFeatureUnitSet(tusb_control_request_t const *pRequest,
                          uint8_t const *pBuff, FeatureUnitState &fu) {
  const uint8_t channelNum = TU_U16_LOW(pRequest->wValue);
  const uint8_t ctrlSel = TU_U16_HIGH(pRequest->wValue);

  if (channelNum >= ChannelCountWithMaster ||
      pRequest->bRequest != AUDIO10_CS_REQ_SET_CUR) {
    return false;
  }

  switch (ctrlSel) {
  case AUDIO10_FU_CTRL_MUTE:
    if (pRequest->wLength != 1U) {
      return false;
    }
    fu.mute[channelNum] = (pBuff[0] != 0U) ? 1U : 0U;
    syncDebugMirror();
    return true;

  case AUDIO10_FU_CTRL_VOLUME:
    if (pRequest->wLength != 2U) {
      return false;
    }
    fu.volumeDb256[channelNum] =
        clampVolumeDb256(static_cast<int16_t>(tu_unaligned_read16(pBuff)));
    syncDebugMirror();
    return true;

  default:
    return false;
  }
}
} // namespace

namespace UsbAudio {
bool isSpeakerStreaming() { return gUsbAudioDbg.spkAlt != 0U; }

bool isMicStreaming() { return gUsbAudioDbg.micAlt != 0U; }

bool isSpeakerMuted() {
  return (spkFeature.mute[0] != 0U) ||
         (spkFeature.mute[1] != 0U && spkFeature.mute[2] != 0U);
}

bool isMicMuted() {
  return (micFeature.mute[0] != 0U) ||
         (micFeature.mute[1] != 0U && micFeature.mute[2] != 0U);
}

int16_t getSpeakerVolumeDb256() { return spkFeature.volumeDb256[0]; }

int16_t getMicVolumeDb256() { return micFeature.volumeDb256[0]; }
} // namespace UsbAudio

//--------------------------------------------------------------------+
// TinyUSB Device & Audio Class Callbacks (C Linkage)
//--------------------------------------------------------------------+
extern "C" {

void tud_mount_cb(void) {
  gUsbAudioDbg.mounted = 1U;
  gUsbAudioDbg.suspended = 0U;
  ++gUsbAudioDbg.mountCnt;
}

void tud_umount_cb(void) {
  gUsbAudioDbg.mounted = 0U;
  gUsbAudioDbg.spkAlt = 0U;
  gUsbAudioDbg.micAlt = 0U;
  ++gUsbAudioDbg.umountCnt;
}

void tud_suspend_cb(bool remote_wakeup_en) {
  (void)remote_wakeup_en;
  gUsbAudioDbg.suspended = 1U;
}

void tud_resume_cb(void) { gUsbAudioDbg.suspended = 0U; }

bool tud_audio_set_itf_cb(uint8_t rhport,
                          tusb_control_request_t const *p_request) {
  (void)rhport;
  const uint8_t itf = tu_u16_low(p_request->wIndex);
  const uint8_t alt = tu_u16_low(p_request->wValue);

  ++gUsbAudioDbg.setItfCnt;
  if (itf == ITF_NUM_AUDIO_STREAMING_SPK) {
    gUsbAudioDbg.spkAlt = alt;
  } else if (itf == ITF_NUM_AUDIO_STREAMING_MIC) {
    gUsbAudioDbg.micAlt = alt;
  }
  return true;
}

bool tud_audio_set_itf_close_ep_cb(uint8_t rhport,
                                   tusb_control_request_t const *p_request) {
  (void)rhport;
  const uint8_t itf = tu_u16_low(p_request->wIndex);
  const uint8_t alt = tu_u16_low(p_request->wValue);

  ++gUsbAudioDbg.closeEpCnt;
  if (itf == ITF_NUM_AUDIO_STREAMING_SPK) {
    gUsbAudioDbg.spkAlt = alt;
  } else if (itf == ITF_NUM_AUDIO_STREAMING_MIC) {
    gUsbAudioDbg.micAlt = alt;
  }
  return true;
}

bool tud_audio_set_req_ep_cb(uint8_t rhport,
                             tusb_control_request_t const *p_request,
                             uint8_t *pBuff) {
  (void)rhport;
  ++gUsbAudioDbg.ctrlSetCnt;

  const uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
  if (ctrlSel == AUDIO10_EP_CTRL_SAMPLING_FREQ &&
      p_request->bRequest == AUDIO10_CS_REQ_SET_CUR &&
      p_request->wLength == 3U) {
    const uint32_t requestedRate =
        static_cast<uint32_t>(pBuff[0]) |
        (static_cast<uint32_t>(pBuff[1]) << 8) |
        (static_cast<uint32_t>(pBuff[2]) << 16);
    if (requestedRate == MXC_USB_AUDIO_SAMPLE_RATE) {
      currentSampleRate = requestedRate;
      syncDebugMirror();
      return true;
    }
  }

  recordUnsupported(TU_U16_LOW(p_request->wIndex), ctrlSel,
                    p_request->bRequest);
  return false;
}

bool tud_audio_get_req_ep_cb(uint8_t rhport,
                             tusb_control_request_t const *p_request) {
  ++gUsbAudioDbg.ctrlGetCnt;

  const uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
  if (ctrlSel == AUDIO10_EP_CTRL_SAMPLING_FREQ &&
      p_request->bRequest == AUDIO10_CS_REQ_GET_CUR) {
    uint8_t freq[3] = {
        static_cast<uint8_t>(currentSampleRate & 0xFFU),
        static_cast<uint8_t>((currentSampleRate >> 8) & 0xFFU),
        static_cast<uint8_t>((currentSampleRate >> 16) & 0xFFU),
    };
    return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, freq,
                                                      sizeof(freq));
  }

  recordUnsupported(TU_U16_LOW(p_request->wIndex), ctrlSel,
                    p_request->bRequest);
  return false;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport,
                                 tusb_control_request_t const *p_request,
                                 uint8_t *pBuff) {
  (void)rhport;
  ++gUsbAudioDbg.ctrlSetCnt;

  const uint8_t entityId = TU_U16_HIGH(p_request->wIndex);
  FeatureUnitState *fu = findFeatureUnit(entityId);
  if (fu != nullptr && handleFeatureUnitSet(p_request, pBuff, *fu)) {
    return true;
  }

  recordUnsupported(entityId, TU_U16_HIGH(p_request->wValue),
                    p_request->bRequest);
  return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport,
                                 tusb_control_request_t const *p_request) {
  ++gUsbAudioDbg.ctrlGetCnt;

  const uint8_t entityId = TU_U16_HIGH(p_request->wIndex);
  FeatureUnitState *fu = findFeatureUnit(entityId);
  if (fu != nullptr && handleFeatureUnitGet(rhport, p_request, *fu)) {
    return true;
  }

  recordUnsupported(entityId, TU_U16_HIGH(p_request->wValue),
                    p_request->bRequest);
  return false;
}

void tud_audio_feedback_params_cb(uint8_t func_id, uint8_t alt_itf,
                                  audio_feedback_params_t *feedback_param) {
  (void)func_id;
  (void)alt_itf;
  feedback_param->method = AUDIO_FEEDBACK_METHOD_FIFO_COUNT;
  feedback_param->sample_freq = currentSampleRate;
}

} // extern "C"
