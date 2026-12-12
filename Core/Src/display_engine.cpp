/*
 * display_engine.cpp
 *
 *  Display engine implementation
 */

#include "display_engine.hpp"
#include "font5x7_ascii.hpp"
#include "stm32h7xx_nucleo.h"
#include <algorithm>

// External UART handle from BSP
extern UART_HandleTypeDef hcom_uart[];

namespace Display {
// ========================================================================
// Display State (Definition)
// ========================================================================
std::array<uint8_t, VramSize> vram{};

namespace {
constexpr uint8_t SyncHeader0{0xFFU};
constexpr uint8_t SyncHeader1{0xAAU};
constexpr size_t TxFrameSize{2U + VramSize};

std::array<uint8_t, TxFrameSize> txFrameBuffer{};
volatile bool txInProgress{false};
volatile bool pendingRefresh{false};

void startNonBlockingTransfer() {
  UART_HandleTypeDef &uart = hcom_uart[COM1];
  if (uart.Instance == nullptr) {
    pendingRefresh = true;
    return;
  }

  if (txInProgress) {
    pendingRefresh = true;
    return;
  }

  txFrameBuffer[0] = SyncHeader0;
  txFrameBuffer[1] = SyncHeader1;
  std::copy(vram.begin(), vram.end(), txFrameBuffer.begin() + 2);

  pendingRefresh = false;
  txInProgress = true;

  if (HAL_UART_Transmit_IT(&uart, txFrameBuffer.data(),
                           static_cast<uint16_t>(txFrameBuffer.size())) !=
      HAL_OK) {
    txInProgress = false;
    pendingRefresh = true;
  }
}
} // namespace

// ========================================================================
// Graphics Implementation
// ========================================================================
void clear() { vram.fill(0); }

void drawPixel(int x, int y) {
  if (x < 0 || x >= DisplayWidth || y < 0 || y >= DisplayHeight)
    return;
  vram[(y / 8) * DisplayWidth + x] |= (1 << (y % 8));
}

void drawBar(int x, int y, int width, int height) {
  for (int i = 0; i < width; ++i) {
    for (int j = 0; j < height; ++j) {
      const int yPos{y - j};

      if ((yPos & 1) == 0) {
        drawPixel(x + i, yPos);
      }
    }
  }
}

void drawChar(int x, int y, char c) {
  const uint8_t uc{static_cast<uint8_t>(c)};
  if (uc < Font5x7::FirstChar || uc > Font5x7::LastChar) {
    return;
  }

  const auto &bitmap{Font5x7::Glyphs[uc - Font5x7::FirstChar]};

  for (int i = 0; i < 5; i++) {
    for (int j = 0; j < 7; j++) {
      if (bitmap[i] & (1 << j)) {
        drawPixel(x + i, y + j);
      }
    }
  }
}

void drawString(int x, int y, const char *str) {
  while (*str) {
    drawChar(x, y, *str++);
    x += 6;
  }
}

void updateDisplay() { startNonBlockingTransfer(); }

void processPendingTx() {
  if (pendingRefresh && !txInProgress) {
    startNonBlockingTransfer();
  }
}

void onUartTxComplete(UART_HandleTypeDef *huart) {
  if (huart == &hcom_uart[COM1]) {
    txInProgress = false;
  }
}

void onUartError(UART_HandleTypeDef *huart) {
  if (huart == &hcom_uart[COM1]) {
    txInProgress = false;
    pendingRefresh = true;
  }
}
} // namespace Display
