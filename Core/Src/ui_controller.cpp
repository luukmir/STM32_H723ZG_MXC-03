/*
 * ui_controller.cpp
 *
 *  UI controller implementation
 */

#include "ui_controller.hpp"
#include "audio_system.hpp"
#include "display_engine.hpp"
#include <array>
#include <cstddef>

namespace UI {
namespace {
constexpr int GainSteps{20};
constexpr int PixelsPerStep{2};
constexpr int BarWidth{9};
constexpr int BarSpacing{11};
constexpr int LabelY{5};
constexpr int BarBottomY{55};
constexpr int CursorY{60};

struct ChannelDescriptor {
  const char *label;
  float32_t Mixer::Parameter::*gainMember;
};

constexpr std::array<ChannelDescriptor, 6> Channels{{
    {"I1", &Mixer::Parameter::gainADCLeft},
    {"I2", &Mixer::Parameter::gainADCRight},
    {"UM", &Mixer::Parameter::gainMainUSB},
    {"UF", &Mixer::Parameter::gainFrontUSB},
    {"UR", &Mixer::Parameter::gainRearUSB},
    {"MN", &Mixer::Parameter::gainMaster},
}};
constexpr int32_t SelectableChannelCount{5};

int channelBarX(size_t index) {
  return BarSpacing + static_cast<int>(index) * (BarSpacing + BarWidth);
}

int gainToSteps(float32_t gain) {
  const float32_t clamped{Mixer::clampGain(gain)};
  return static_cast<int>(clamped * static_cast<float32_t>(GainSteps) + 0.5f);
}

float32_t stepsToGain(int steps) {
  if (steps < 0) {
    steps = 0;
  } else if (steps > GainSteps) {
    steps = GainSteps;
  }
  return static_cast<float32_t>(steps) / static_cast<float32_t>(GainSteps);
}

void nudgeGain(float32_t &gain, int deltaSteps) {
  int steps{gainToSteps(gain) + deltaSteps};
  if (steps < 0) {
    steps = 0;
  } else if (steps > GainSteps) {
    steps = GainSteps;
  }
  gain = stepsToGain(steps);
}

int gainToBarHeight(float32_t gain) {
  return gainToSteps(gain) * PixelsPerStep;
}
} // namespace

// ========================================================================
// UI State (Definition)
// ========================================================================
State state;
volatile bool isRenderNeeded{true};

// ========================================================================
// UI Implementation
// ========================================================================
void initialize() {
  state.currentMode = Mode::HomeAdjustMasterVol;
  state.selectedIdx = 0;
  state.pressStartTime = 0;
  state.isPressed = false;
  isRenderNeeded = true;
}

void render() {
  Display::clear();

  for (size_t i = 0U; i < Channels.size(); ++i) {
    const int x{channelBarX(i)};
    const float32_t gain{Mixer::param.*(Channels[i].gainMember)};
    Display::drawString(x - 1, LabelY, Channels[i].label);
    Display::drawBar(x, BarBottomY, BarWidth, gainToBarHeight(gain));
  }

  if (state.currentMode != Mode::HomeAdjustMasterVol &&
      state.selectedIdx >= 0 && state.selectedIdx < SelectableChannelCount) {
    const int cursorX{channelBarX(static_cast<size_t>(state.selectedIdx))};
    Display::drawBar(cursorX, CursorY, BarWidth, 1);
  }

  Display::updateDisplay();
}

void processCommand(char cmd) {
  if (cmd == 'R') {
    state.currentMode = Mode::HomeAdjustMasterVol;
    state.selectedIdx = 0;
    isRenderNeeded = true;
    return;
  }

  switch (state.currentMode) {
  case Mode::HomeAdjustMasterVol:
    if (cmd == 'D') {
      nudgeGain(Mixer::param.gainMaster, +1);
    } else if (cmd == 'A') {
      nudgeGain(Mixer::param.gainMaster, -1);
    } else if (cmd == 'E') {
      state.currentMode = Mode::SelectChannel;
    }
    break;

  case Mode::SelectChannel:
    if (cmd == 'D') {
      state.selectedIdx = (state.selectedIdx + 1) % SelectableChannelCount;
    } else if (cmd == 'A') {
      state.selectedIdx =
          (state.selectedIdx - 1 + SelectableChannelCount) %
          SelectableChannelCount;
    } else if (cmd == 'E') {
      state.currentMode = Mode::AdjustChannelVol;
    }
    break;

  case Mode::AdjustChannelVol:
    if (state.selectedIdx >= 0 && state.selectedIdx < SelectableChannelCount) {
      float32_t &targetGain{
          Mixer::param.*(Channels[static_cast<size_t>(state.selectedIdx)].gainMember)};
      if (cmd == 'D') {
        nudgeGain(targetGain, +1);
      } else if (cmd == 'A') {
        nudgeGain(targetGain, -1);
      }
    }
    if (cmd == 'E') {
      state.currentMode = Mode::SelectChannel;
    }
    break;
  }

  isRenderNeeded = true;
}
} // namespace UI
