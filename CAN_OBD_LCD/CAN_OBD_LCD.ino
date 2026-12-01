#include <Arduino_CAN.h>
#include <Wire.h>
#include <math.h>
#include <string.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>
#include <Arduino_GFX_Library.h>

hd44780_I2Cexp lcd;

// GC9A01 240x240 round TFT, driven over software (bit-banged) SPI.
// NOTE: hardware SPI is NOT used here because its SCK pin is fixed to D13 on
// this board, which collides with the onboard CAN controller's fixed RX pin
// (PIN_CAN0_RX = 13, PIN_CAN0_TX = 10 - see pins_arduino.h). Software SPI
// just bit-bangs plain GPIO, so these pins can be anything free.
//   SCL (SCK)  -> D7     RES (RST) -> D5     CS  -> D3
//   SDA (MOSI) -> D6     DC        -> D4     BLK -> D2
constexpr uint8_t TFT_SCLK = 7;
constexpr uint8_t TFT_MOSI = 6;
constexpr uint8_t TFT_RST = 5;
constexpr uint8_t TFT_DC = 4;
constexpr uint8_t TFT_CS = 3;
constexpr uint8_t TFT_BLK = 2;

Arduino_DataBus *tftBus = new Arduino_SWSPI(TFT_DC, TFT_CS, TFT_SCLK, TFT_MOSI);
Arduino_GFX *tft = new Arduino_GC9A01(tftBus, TFT_RST, /*rotation=*/0, /*ips=*/true);
bool tftReady = false;

// Gauge layout: a square region centered on the round screen, sized to stay
// clear of the circular bezel (240x240 panel, usable square ~170x170).
constexpr int16_t GAUGE_CENTER_X = 120;
constexpr int16_t GAUGE_CENTER_Y = 120;
constexpr int16_t GAUGE_RECT_X = 30;
constexpr int16_t GAUGE_RECT_Y = 50;
constexpr int16_t GAUGE_RECT_W = 180;
constexpr int16_t GAUGE_RECT_H = 140;
constexpr int16_t GAUGE_LABEL_Y = 65;
constexpr int16_t GAUGE_VALUE_Y = 105;
constexpr int16_t GAUGE_UNIT_Y = 165;
constexpr uint8_t GAUGE_TICK_COUNT = 13;
constexpr int16_t GAUGE_TICK_INNER_RADIUS = 114;
constexpr int16_t GAUGE_TICK_OUTER_RADIUS = 119;
constexpr int16_t GAUGE_INDICATOR_RADIUS = 113;
constexpr int16_t GAUGE_INDICATOR_DOT_RADIUS = 5;
constexpr float GAUGE_SWEEP_START_DEG = 135.0f;
constexpr float GAUGE_SWEEP_DEG = 270.0f;
constexpr float PI_F = 3.14159265f;
constexpr float KMH_TO_MPH = 0.621371f;
constexpr uint32_t GAUGE_ANIM_FRAME_MS = 20;
constexpr float GAUGE_ANIM_EASE = 0.25f;
constexpr float GAUGE_ANIM_MIN_STEP = 0.004f;
// While no valid reading is available (CAN not connected/initialized, or no
// response yet), the needle sweeps on its own so the round screen always has
// something to show, like a dashboard's power-on gauge sweep.
constexpr uint32_t GAUGE_DEMO_SWEEP_PERIOD_MS = 3000;
constexpr uint8_t GAUGE_BUTTON_PIN = 8;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;

// Rotary encoder (e.g. KY-040): rotating changes the displayed reading, same
// as GAUGE_BUTTON_PIN. SW is wired but currently unused. D11/D12 are
// otherwise-unused plain GPIO here since the TFT uses software SPI; avoid
// D10/D13, which are this board's fixed CAN TX/RX pins.
constexpr uint8_t ENCODER_SW_PIN = 9;
constexpr uint8_t ENCODER_DT_PIN = 11;
constexpr uint8_t ENCODER_CLK_PIN = 12;
constexpr uint32_t ENCODER_DEBOUNCE_MS = 2;

constexpr uint32_t REQUEST_ID = 0x7DF;
constexpr uint8_t PID_RPM = 0x0C;
constexpr uint8_t PID_RUNTIME = 0x1F;
constexpr uint32_t GAUGE_POLL_INTERVAL_MS = 500;
constexpr uint32_t POLL_INTERVAL_MS = 1000;
constexpr uint32_t RESPONSE_TIMEOUT_MS = 750;
constexpr uint32_t VALUE_TIMEOUT_MS = 15000;
constexpr uint32_t SCROLL_INTERVAL_MS = 2000;

// Supported-PID scan (encoder SW press): Mode 01 PIDs 0x00, 0x20, 0x40, ...
// 0xE0 each return a 32-bit bitmap of which of the next 32 PIDs the vehicle
// supports; the bitmap's last bit says whether to continue to the next
// block. Walking the chain and summing the set bits gives the total count.
constexpr uint8_t PID_SCAN_BLOCK_COUNT = 8;
constexpr uint32_t PID_SCAN_RESULT_DISPLAY_MS = 5000;

enum class ValueFormat {
  Rpm,
  AirFlow,
  Runtime,
  Speed,
  Temperature,
  Percent
};

struct Reading {
  uint8_t pid;
  const char *label;
  const char *unit;
  ValueFormat format;
  int value;
  uint32_t updatedAt;
  bool valid;
};

Reading readings[] = {
  {PID_RPM, "RPM", "", ValueFormat::Rpm, 0, 0, false},
  {0x10, "MAF", " g/s", ValueFormat::AirFlow, 0, 0, false},
  {PID_RUNTIME, "Runtime", " s", ValueFormat::Runtime, 0, 0, false},
  {0x0D, "Speed", " km/h", ValueFormat::Speed, 0, 0, false},
  {0x05, "Coolant", " C", ValueFormat::Temperature, 0, 0, false},
  {0x04, "Load", "%", ValueFormat::Percent, 0, 0, false},
  {0x11, "Throttle", "%", ValueFormat::Percent, 0, 0, false},
  {0x0F, "Intake", " C", ValueFormat::Temperature, 0, 0, false},
  {0x2F, "Fuel", "%", ValueFormat::Percent, 0, 0, false}
};
constexpr size_t READING_COUNT = sizeof(readings) / sizeof(readings[0]);
size_t nextReading = 0;
size_t pendingReading = 0;
size_t topRow = 0;
size_t gaugeReadingIndex = 3;
uint32_t requestAt = 0;
uint32_t lastPollAt = 0;
uint32_t lastGaugePollAt = 0;
bool awaitingResponse = false;
bool txError = false;
bool canReady = false;
uint32_t demoAnimStartAt = 0;

enum class PidScanState {
  Idle,
  Requesting,
  ShowingResult
};
PidScanState pidScanState = PidScanState::Idle;
uint8_t pidScanBlock = 0;
uint16_t pidScanSupportedCount = 0;
bool pidScanAwaitingResponse = false;
uint32_t pidScanRequestAt = 0;
uint32_t pidScanResultShownAt = 0;
// Raw per-block supported-PID bitmaps from the last scan, so the encoder
// can later tell which of readings[] the vehicle actually confirmed it
// supports. pidScanBlocksCompleted is how many of these are valid/current.
uint32_t pidSupportBitmap[PID_SCAN_BLOCK_COUNT] = {0};
uint8_t pidScanBlocksCompleted = 0;
bool pidScanHasResults = false;

// Tracks what the gauge last rendered so it only redraws when something
// actually changes, since a full-rect TFT redraw is much slower than an LCD
// row update.
size_t lastGaugeIndex = READING_COUNT;
int lastGaugeValue = 0;
bool lastGaugeValid = false;
int16_t lastIndicatorX = 0;
int16_t lastIndicatorY = 0;
bool gaugeIndicatorDrawn = false;
float gaugeShownFraction = 0.0f;
float gaugeTargetFraction = 0.0f;
bool gaugeTargetValid = false;

// Laser tail: a full-rainbow streak behind the moving indicator (red head,
// then the tail completes ROYGBIV: orange, yellow, green, blue, indigo,
// violet), fading from full brightness near the head down to dim near the
// end, right before it's erased. Index 0 is the newest segment (right
// behind the head), the last index is the oldest.
// NOTE: tail dots must use the SAME radius as the head (not smaller) -
// every recolor/erase at a given spot only repaints that exact radius, so a
// smaller tail radius would leave a permanent ring of the larger head's old
// paint around it.
constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return (static_cast<uint16_t>(r >> 3) << 11) |
         (static_cast<uint16_t>(g >> 2) << 5) | (b >> 3);
}

// Scales a base color's brightness (0..1) before converting to RGB565.
constexpr uint16_t fadeColor(uint8_t r, uint8_t g, uint8_t b, float brightness) {
  return rgb565(static_cast<uint8_t>(r * brightness),
                static_cast<uint8_t>(g * brightness),
                static_cast<uint8_t>(b * brightness));
}

constexpr uint8_t GAUGE_TAIL_LENGTH = 6;
constexpr uint16_t GAUGE_TAIL_COLORS[GAUGE_TAIL_LENGTH] = {
    fadeColor(255, 140, 0, 1.00f),   // orange
    fadeColor(255, 255, 0, 0.85f),   // yellow
    fadeColor(0, 255, 60, 0.70f),    // green
    fadeColor(0, 60, 255, 0.55f),    // blue
    fadeColor(75, 0, 180, 0.40f),    // indigo
    fadeColor(180, 0, 211, 0.25f),   // violet
};
int16_t tailX[GAUGE_TAIL_LENGTH];
int16_t tailY[GAUGE_TAIL_LENGTH];
uint8_t tailLength = 0;

void printLine(uint8_t row, const char *text) {
  lcd.setCursor(0, row);
  uint8_t count = 0;
  while (*text && count < 16) {
    lcd.print(*text++);
    ++count;
  }
  while (count++ < 16) {
    lcd.print(' ');
  }
}

void refreshDisplay(uint32_t now) {
  if (!canReady) {
    printLine(0, "CAN init failed");
    printLine(1, "TFT demo mode");
    return;
  }
  if (pidScanState == PidScanState::Requesting) {
    char line[17];
    snprintf(line, sizeof(line), "Scanning PID %02X", pidScanBlock * 0x20);
    printLine(0, line);
    printLine(1, "Please wait...");
    return;
  }
  if (pidScanState == PidScanState::ShowingResult) {
    char line[17];
    snprintf(line, sizeof(line), "PIDs found: %u", pidScanSupportedCount);
    printLine(0, line);
    printLine(1, "");
    return;
  }
  for (uint8_t row = 0; row < 2; ++row) {
    if (row == 1 && txError) {
      printLine(row, "CAN TX error");
      continue;
    }
    const Reading &reading = readings[(topRow + row) % READING_COUNT];
    char line[17];
    if (reading.valid && now - reading.updatedAt <= VALUE_TIMEOUT_MS) {
      if (reading.format == ValueFormat::AirFlow) {
        snprintf(line, sizeof(line), "%s: %d.%02d%s", reading.label,
                 reading.value / 100, reading.value % 100, reading.unit);
      } else {
        snprintf(line, sizeof(line), "%s: %d%s", reading.label, reading.value,
                 reading.unit);
      }
    } else {
      snprintf(line, sizeof(line), "%s: --%s", reading.label, reading.unit);
    }
    printLine(row, line);
  }
}

void gaugeCenterPrint(const char *text, int16_t y) {
  int16_t x1, y1;
  uint16_t w, h;
  tft->getTextBounds(text, 0, 0, &x1, &y1, &w, &h);
  tft->setCursor(GAUGE_CENTER_X - w / 2, y);
  tft->print(text);
}

// Low-level draw (no implicit CS/transaction wrapping) so callers can batch
// many of these plus dot fills into a single SPI transaction - see the
// per-frame callers below for why that matters.
void drawGaugeTick(uint8_t tick) {
  const float fraction = static_cast<float>(tick) / (GAUGE_TICK_COUNT - 1);
  const float angle =
      (GAUGE_SWEEP_START_DEG + fraction * GAUGE_SWEEP_DEG) * PI_F / 180.0f;
  const int16_t innerX = GAUGE_CENTER_X +
      static_cast<int16_t>(lroundf(cosf(angle) * GAUGE_TICK_INNER_RADIUS));
  const int16_t innerY = GAUGE_CENTER_Y +
      static_cast<int16_t>(lroundf(sinf(angle) * GAUGE_TICK_INNER_RADIUS));
  const int16_t outerX = GAUGE_CENTER_X +
      static_cast<int16_t>(lroundf(cosf(angle) * GAUGE_TICK_OUTER_RADIUS));
  const int16_t outerY = GAUGE_CENTER_Y +
      static_cast<int16_t>(lroundf(sinf(angle) * GAUGE_TICK_OUTER_RADIUS));
  tft->writeLine(innerX, innerY, outerX, outerY, 0x7BEF);
}

void drawGaugeScale() {
  tft->startWrite();
  for (uint8_t tick = 0; tick < GAUGE_TICK_COUNT; ++tick) {
    drawGaugeTick(tick);
  }
  tft->endWrite();
}

// Redraws any tick whose endpoint actually lies within reach of a dot that
// was just erased/recolored at (cx, cy). This checks real geometry against
// the dot's own radius instead of guessing "the nearest tick by fraction",
// which could point at the wrong tick if a dot's tracked position ever
// drifted even slightly from its true on-screen spot.
void repairTicksNear(int16_t cx, int16_t cy) {
  constexpr int32_t reach = GAUGE_INDICATOR_DOT_RADIUS + 2;
  constexpr int32_t reachSq = reach * reach;
  for (uint8_t tick = 0; tick < GAUGE_TICK_COUNT; ++tick) {
    const float fraction = static_cast<float>(tick) / (GAUGE_TICK_COUNT - 1);
    const float angle =
        (GAUGE_SWEEP_START_DEG + fraction * GAUGE_SWEEP_DEG) * PI_F / 180.0f;
    const int16_t innerX = GAUGE_CENTER_X +
        static_cast<int16_t>(lroundf(cosf(angle) * GAUGE_TICK_INNER_RADIUS));
    const int16_t innerY = GAUGE_CENTER_Y +
        static_cast<int16_t>(lroundf(sinf(angle) * GAUGE_TICK_INNER_RADIUS));
    const int16_t outerX = GAUGE_CENTER_X +
        static_cast<int16_t>(lroundf(cosf(angle) * GAUGE_TICK_OUTER_RADIUS));
    const int16_t outerY = GAUGE_CENTER_Y +
        static_cast<int16_t>(lroundf(sinf(angle) * GAUGE_TICK_OUTER_RADIUS));
    const int32_t dInnerX = innerX - cx;
    const int32_t dInnerY = innerY - cy;
    const int32_t dOuterX = outerX - cx;
    const int32_t dOuterY = outerY - cy;
    const bool innerClose = dInnerX * dInnerX + dInnerY * dInnerY <= reachSq;
    const bool outerClose = dOuterX * dOuterX + dOuterY * dOuterY <= reachSq;
    if (innerClose || outerClose) {
      drawGaugeTick(tick);
    }
  }
}

float gaugeFraction(const Reading &reading) {
  float minimum;
  float maximum;
  switch (reading.format) {
    case ValueFormat::Rpm:
      minimum = 0.0f;
      maximum = 8000.0f;
      break;
    case ValueFormat::AirFlow:
      minimum = 0.0f;
      maximum = 65535.0f;
      break;
    case ValueFormat::Runtime:
      minimum = 0.0f;
      maximum = 65535.0f;
      break;
    case ValueFormat::Speed:
      minimum = 0.0f;
      maximum = 255.0f;
      break;
    case ValueFormat::Temperature:
      minimum = -40.0f;
      maximum = 215.0f;
      break;
    case ValueFormat::Percent:
      minimum = 0.0f;
      maximum = 100.0f;
      break;
  }
  const float fraction = (reading.value - minimum) / (maximum - minimum);
  return fraction < 0.0f ? 0.0f : (fraction > 1.0f ? 1.0f : fraction);
}

// The indicator eases toward its target a little each frame instead of
// jumping, so it glides between the 500 ms readings.
void updateGaugeIndicator(const Reading &reading, bool valid) {
  gaugeTargetValid = valid;
  if (valid) {
    gaugeTargetFraction = gaugeFraction(reading);
  }
}

// A smooth 0..1..0 sweep used whenever there's no valid reading to show, so
// the needle keeps moving (CAN not wired, not initialized, or no response
// yet) instead of sitting idle.
float demoGaugeFraction(uint32_t now) {
  const float phase = fmodf(static_cast<float>(now - demoAnimStartAt),
                             static_cast<float>(GAUGE_DEMO_SWEEP_PERIOD_MS)) /
      static_cast<float>(GAUGE_DEMO_SWEEP_PERIOD_MS);
  return (sinf(phase * 2.0f * PI_F) + 1.0f) * 0.5f;
}

void animateGaugeIndicator(uint32_t now) {
  static uint32_t lastFrameAt = 0;
  if (!tftReady || now - lastFrameAt < GAUGE_ANIM_FRAME_MS) {
    return;
  }
  lastFrameAt = now;

  const float targetFraction =
      gaugeTargetValid ? gaugeTargetFraction : demoGaugeFraction(now);

  float delta = targetFraction - gaugeShownFraction;
  if (gaugeIndicatorDrawn && fabsf(delta) < 0.0005f) {
    return;
  }
  if (fabsf(delta) < GAUGE_ANIM_MIN_STEP) {
    gaugeShownFraction = targetFraction;
  } else {
    gaugeShownFraction += delta * GAUGE_ANIM_EASE;
  }

  const float angle =
      (GAUGE_SWEEP_START_DEG + gaugeShownFraction * GAUGE_SWEEP_DEG) *
      PI_F / 180.0f;
  const int16_t x = GAUGE_CENTER_X +
      static_cast<int16_t>(lroundf(cosf(angle) * GAUGE_INDICATOR_RADIUS));
  const int16_t y = GAUGE_CENTER_Y +
      static_cast<int16_t>(lroundf(sinf(angle) * GAUGE_INDICATOR_RADIUS));
  if (gaugeIndicatorDrawn && x == lastIndicatorX && y == lastIndicatorY) {
    return;
  }

  if (gaugeIndicatorDrawn) {
    // Batch every circle/line for this frame into a single SPI transaction
    // (one CS assert/release) instead of one per shape - with a bigger dot
    // there's more data per frame, so per-call CS-toggle overhead was
    // becoming a real source of visible flicker.
    tft->startWrite();
    // Instead of erasing the head's old spot outright, it becomes the
    // newest (brightest) tail segment, producing a fading comet trail.
    if (tailLength == GAUGE_TAIL_LENGTH) {
      // The oldest tail dot is about to be bumped off the end - that one
      // really is erased, patching any tick its actual erased position
      // could have touched (same trick used for the head, to avoid flicker).
      const uint8_t oldestIndex = GAUGE_TAIL_LENGTH - 1;
      tft->writeFillEllipseHelper(tailX[oldestIndex], tailY[oldestIndex],
                                  GAUGE_INDICATOR_DOT_RADIUS,
                                  GAUGE_INDICATOR_DOT_RADIUS, 3, 0, RGB565_BLACK);
      repairTicksNear(tailX[oldestIndex], tailY[oldestIndex]);
    } else {
      ++tailLength;
    }
    // Shift every existing tail dot back one slot, recoloring it to the
    // next dimmer tier in place - same pixels, so no erase/flicker risk.
    for (uint8_t i = tailLength - 1; i > 0; --i) {
      tailX[i] = tailX[i - 1];
      tailY[i] = tailY[i - 1];
      tft->writeFillEllipseHelper(tailX[i], tailY[i], GAUGE_INDICATOR_DOT_RADIUS,
                                  GAUGE_INDICATOR_DOT_RADIUS, 3, 0,
                                  GAUGE_TAIL_COLORS[i]);
    }
    tailX[0] = lastIndicatorX;
    tailY[0] = lastIndicatorY;
    tft->writeFillEllipseHelper(tailX[0], tailY[0], GAUGE_INDICATOR_DOT_RADIUS,
                                GAUGE_INDICATOR_DOT_RADIUS, 3, 0,
                                GAUGE_TAIL_COLORS[0]);
    lastIndicatorX = x;
    lastIndicatorY = y;
    tft->writeFillEllipseHelper(x, y, GAUGE_INDICATOR_DOT_RADIUS,
                                GAUGE_INDICATOR_DOT_RADIUS, 3, 0, RGB565_RED);
    tft->endWrite();
  } else {
    lastIndicatorX = x;
    lastIndicatorY = y;
    tft->fillCircle(x, y, GAUGE_INDICATOR_DOT_RADIUS, RGB565_RED);
  }
  gaugeIndicatorDrawn = true;
}

void drawGauge(const Reading &reading, bool valid, bool fullRedraw) {
  static size_t lastValueLen = 0;
  updateGaugeIndicator(reading, valid);

  int displayValue = reading.value;
  const char *displayUnit = reading.unit;
  if (reading.format == ValueFormat::Speed) {
    displayValue = static_cast<int>(lroundf(reading.value * KMH_TO_MPH));
    displayUnit = " mph";
  }

  char valueText[12];
  if (valid) {
    if (reading.format == ValueFormat::AirFlow) {
      snprintf(valueText, sizeof(valueText), "%d.%02d", reading.value / 100,
               reading.value % 100);
    } else {
      snprintf(valueText, sizeof(valueText), "%d", displayValue);
    }
  } else {
    snprintf(valueText, sizeof(valueText), "--");
  }

  // Only the static label/unit need a full clear, and only when the selected
  // gauge changes. Value updates overwrite text with a background color so
  // nothing is blanked first, avoiding flicker.
  if (fullRedraw) {
    // The needle's path dips into this rectangle in a few spots (ticks
    // never do, but the dot's radius carries it slightly inside at some
    // angles), so clearing it here could disturb a needle/tail dot the
    // per-frame animation doesn't know was touched. Explicitly erase any
    // currently-tracked needle/tail paint first and restart them from
    // scratch, so nothing is left half-erased or inconsistent afterward.
    if (gaugeIndicatorDrawn) {
      tft->startWrite();
      tft->writeFillEllipseHelper(lastIndicatorX, lastIndicatorY,
                                  GAUGE_INDICATOR_DOT_RADIUS,
                                  GAUGE_INDICATOR_DOT_RADIUS, 3, 0, RGB565_BLACK);
      repairTicksNear(lastIndicatorX, lastIndicatorY);
      for (uint8_t i = 0; i < tailLength; ++i) {
        tft->writeFillEllipseHelper(tailX[i], tailY[i], GAUGE_INDICATOR_DOT_RADIUS,
                                    GAUGE_INDICATOR_DOT_RADIUS, 3, 0, RGB565_BLACK);
        repairTicksNear(tailX[i], tailY[i]);
      }
      tft->endWrite();
      gaugeIndicatorDrawn = false;
      tailLength = 0;
    }
    tft->fillRect(GAUGE_RECT_X, GAUGE_RECT_Y, GAUGE_RECT_W, GAUGE_RECT_H, RGB565_BLACK);
    tft->setTextColor(RGB565_WHITE, RGB565_BLACK);
    tft->setTextSize(2);
    gaugeCenterPrint(reading.label, GAUGE_LABEL_Y);
    if (displayUnit[0] != '\0') {
      gaugeCenterPrint(displayUnit, GAUGE_UNIT_Y);
    }
    lastValueLen = 0;
  }

  const size_t valueLen = strlen(valueText);
  if (valueLen != lastValueLen) {
    // Width changed (e.g. 99 -> 100): clear just the value band.
    tft->fillRect(GAUGE_RECT_X, GAUGE_VALUE_Y, GAUGE_RECT_W, 40, RGB565_BLACK);
    lastValueLen = valueLen;
  }
  tft->setTextColor(RGB565_WHITE, RGB565_BLACK);
  tft->setTextSize(5);
  gaugeCenterPrint(valueText, GAUGE_VALUE_Y);
}

void updateGauge(uint32_t now) {
  if (!tftReady) {
    return;
  }

  const Reading &reading = readings[gaugeReadingIndex];
  const bool valid = reading.valid && now - reading.updatedAt <= VALUE_TIMEOUT_MS;

  if (gaugeReadingIndex == lastGaugeIndex && valid == lastGaugeValid &&
      (!valid || reading.value == lastGaugeValue)) {
    return;
  }

  drawGauge(reading, valid, gaugeReadingIndex != lastGaugeIndex);
  lastGaugeIndex = gaugeReadingIndex;
  lastGaugeValid = valid;
  lastGaugeValue = reading.value;
}

void updateGaugeButton(uint32_t now) {
  static bool lastReading = HIGH;
  static bool buttonState = HIGH;
  static uint32_t lastChangeAt = 0;
  const bool reading = digitalRead(GAUGE_BUTTON_PIN);

  if (reading != lastReading) {
    lastChangeAt = now;
    lastReading = reading;
  }

  if (now - lastChangeAt >= BUTTON_DEBOUNCE_MS && reading != buttonState) {
    buttonState = reading;
    if (buttonState == LOW) {
      gaugeReadingIndex = (gaugeReadingIndex + 1) % READING_COUNT;
    }
  }
}

// Tells whether a PID was confirmed supported by the last completed scan.
// Before any scan has run, everything is treated as supported so behavior
// is unchanged (the encoder/button simply step through all of readings[]).
bool isPidSupported(uint8_t pid) {
  if (!pidScanHasResults) {
    return true;
  }
  const uint8_t block = (pid - 1) / 32;
  if (block >= pidScanBlocksCompleted) {
    // The scan stopped before reaching this PID's block, so there's no
    // evidence either way; treat it as unsupported rather than guessing.
    return false;
  }
  const uint8_t posWithinBlock = (pid - 1) % 32;
  const uint32_t mask = static_cast<uint32_t>(1) << (31 - posWithinBlock);
  return (pidSupportBitmap[block] & mask) != 0;
}

// Moves gaugeReadingIndex to the next (or previous) entry that the last scan
// confirmed as supported, wrapping around and skipping unsupported ones. If
// none qualify (or no scan has run), this just steps by one as before.
void stepGaugeReading(bool forward) {
  size_t index = gaugeReadingIndex;
  for (size_t attempts = 0; attempts < READING_COUNT; ++attempts) {
    index = forward ? (index + 1) % READING_COUNT
                     : (index + READING_COUNT - 1) % READING_COUNT;
    if (isPidSupported(readings[index].pid)) {
      gaugeReadingIndex = index;
      return;
    }
  }
  gaugeReadingIndex = forward ? (gaugeReadingIndex + 1) % READING_COUNT
                              : (gaugeReadingIndex + READING_COUNT - 1) % READING_COUNT;
}

// Decodes quadrature steps on the falling edge of CLK: DT's level at that
// moment indicates rotation direction.
void updateEncoder(uint32_t now) {
  static uint8_t lastClkState = HIGH;
  static uint32_t lastStepAt = 0;
  const uint8_t clkState = digitalRead(ENCODER_CLK_PIN);

  if (clkState != lastClkState) {
    lastClkState = clkState;
    if (clkState == LOW && now - lastStepAt >= ENCODER_DEBOUNCE_MS) {
      lastStepAt = now;
      stepGaugeReading(digitalRead(ENCODER_DT_PIN) == HIGH);
    }
  }
}

// Pressing the encoder's switch starts a supported-PID scan (ignored if one
// is already running, or CAN isn't ready).
void updateEncoderSwitch(uint32_t now) {
  static bool lastReading = HIGH;
  static bool buttonState = HIGH;
  static uint32_t lastChangeAt = 0;
  const bool reading = digitalRead(ENCODER_SW_PIN);

  if (reading != lastReading) {
    lastChangeAt = now;
    lastReading = reading;
  }

  if (now - lastChangeAt >= BUTTON_DEBOUNCE_MS && reading != buttonState) {
    buttonState = reading;
    if (buttonState == LOW && canReady && pidScanState == PidScanState::Idle) {
      pidScanState = PidScanState::Requesting;
      pidScanBlock = 0;
      pidScanSupportedCount = 0;
      pidScanAwaitingResponse = false;
      Serial.println("Starting OBD-II supported-PID scan");
    }
  }
}

uint8_t countSetBits(uint32_t value) {
  uint8_t count = 0;
  while (value) {
    value &= value - 1;
    ++count;
  }
  return count;
}

void requestPidSupportBlock(uint32_t now) {
  const uint8_t pid = pidScanBlock * 0x20;
  const uint8_t data[8] = {0x02, 0x01, pid, 0, 0, 0, 0, 0};
  const CanMsg message(CanStandardId(REQUEST_ID), sizeof(data), data);
  const int result = CAN.write(message);
  if (result < 0) {
    Serial.print("PID scan request failed: ");
    Serial.println(result);
    pidScanState = PidScanState::ShowingResult;
    pidScanResultShownAt = now;
    return;
  }
  pidScanRequestAt = now;
  pidScanAwaitingResponse = true;
}

void processPidScanResponse(const CanMsg &message, uint32_t now) {
  if (!message.isStandardId() || message.getStandardId() < 0x7E8 ||
      message.getStandardId() > 0x7EF || message.data_length < 4) {
    return;
  }

  const uint8_t expectedPid = pidScanBlock * 0x20;
  const uint8_t payloadLength = message.data[0];
  if (payloadLength < 6 || message.data_length < payloadLength + 1 ||
      message.data[1] != 0x41 || message.data[2] != expectedPid) {
    return;
  }

  pidScanAwaitingResponse = false;
  const uint32_t bitmap = (static_cast<uint32_t>(message.data[3]) << 24) |
                           (static_cast<uint32_t>(message.data[4]) << 16) |
                           (static_cast<uint32_t>(message.data[5]) << 8) |
                           message.data[6];
  pidScanSupportedCount += countSetBits(bitmap);
  pidSupportBitmap[pidScanBlock] = bitmap;

  // The bitmap's last bit says whether the *next* block's query PID
  // (0x20, 0x40, ...) is itself supported; if not, there's nothing further.
  const bool hasNextBlock = (bitmap & 0x01) != 0;
  ++pidScanBlock;
  pidScanBlocksCompleted = pidScanBlock;
  pidScanHasResults = true;
  if (!hasNextBlock || pidScanBlock >= PID_SCAN_BLOCK_COUNT) {
    pidScanState = PidScanState::ShowingResult;
    pidScanResultShownAt = now;
  }
}

void updatePidScan(uint32_t now) {
  if (pidScanState == PidScanState::Requesting) {
    if (pidScanAwaitingResponse) {
      if (now - pidScanRequestAt > RESPONSE_TIMEOUT_MS) {
        Serial.println("PID scan response timeout, stopping scan");
        pidScanAwaitingResponse = false;
        pidScanState = PidScanState::ShowingResult;
        pidScanResultShownAt = now;
      }
    } else if (!awaitingResponse) {
      // Wait for any in-flight normal reading request to finish first so
      // its response can't be mistaken for a scan response.
      requestPidSupportBlock(now);
    }
  } else if (pidScanState == PidScanState::ShowingResult) {
    if (now - pidScanResultShownAt >= PID_SCAN_RESULT_DISPLAY_MS) {
      pidScanState = PidScanState::Idle;
    }
  }
}

void requestPid(size_t readingIndex, uint32_t now) {
  const uint8_t data[8] = {0x02, 0x01, readings[readingIndex].pid, 0, 0, 0, 0, 0};
  const CanMsg message(CanStandardId(REQUEST_ID), sizeof(data), data);
  const int result = CAN.write(message);
  if (result < 0) {
    txError = true;
    Serial.print("CAN write failed: ");
    Serial.println(result);
    return;
  }
  txError = false;
  pendingReading = readingIndex;
  requestAt = now;
  awaitingResponse = true;
}

void processResponse(const CanMsg &message, uint32_t now) {
  if (!awaitingResponse || !message.isStandardId() ||
      message.getStandardId() < 0x7E8 || message.getStandardId() > 0x7EF ||
      message.data_length < 4) {
    return;
  }

  const uint8_t payloadLength = message.data[0];
  if (payloadLength < 3 || payloadLength > 7 ||
      message.data_length < payloadLength + 1 ||
      message.data[1] != 0x41 ||
      message.data[2] != readings[pendingReading].pid) {
    return;
  }

  Reading &reading = readings[pendingReading];
  switch (reading.format) {
    case ValueFormat::Rpm:
      if (payloadLength < 4) {
        return;
      }
      reading.value = (static_cast<unsigned int>(message.data[3]) * 256U +
                       message.data[4]) / 4U;
      break;
    case ValueFormat::AirFlow:
      if (payloadLength < 4) {
        return;
      }
      reading.value = static_cast<unsigned int>(message.data[3]) * 256U +
                      message.data[4];
      break;
    case ValueFormat::Runtime:
      if (payloadLength < 4) {
        return;
      }
      reading.value = static_cast<unsigned int>(message.data[3]) * 256U +
                      message.data[4];
      break;
    case ValueFormat::Speed:
      reading.value = message.data[3];
      break;
    case ValueFormat::Temperature:
      reading.value = static_cast<int>(message.data[3]) - 40;
      break;
    case ValueFormat::Percent:
      reading.value = static_cast<unsigned int>(message.data[3]) * 100U / 255U;
      break;
  }
  reading.updatedAt = now;
  reading.valid = true;
  awaitingResponse = false;
}

void setup() {
  Serial.begin(115200);
  pinMode(GAUGE_BUTTON_PIN, INPUT_PULLUP);
  pinMode(ENCODER_CLK_PIN, INPUT_PULLUP);
  pinMode(ENCODER_DT_PIN, INPUT_PULLUP);
  pinMode(ENCODER_SW_PIN, INPUT_PULLUP);
  const int lcdStatus = lcd.begin(16, 2);
  if (lcdStatus != 0) {
    Serial.print("LCD initialization failed: ");
    Serial.println(lcdStatus);
    while (true) {
      delay(1000);
    }
  }
  lcd.backlight();
  printLine(0, "OBD-II starting");
  printLine(1, "");

  // GC9A01 is a supplemental gauge display; failure here doesn't stop OBD
  // polling or the primary LCD, so it's non-fatal.
  pinMode(TFT_BLK, OUTPUT);
  digitalWrite(TFT_BLK, HIGH);
  tftReady = tft->begin();
  if (!tftReady) {
    Serial.println("GC9A01 initialization failed");
  } else {
    tft->fillScreen(RGB565_BLACK);
    drawGaugeScale();
  }

  // A failed CAN init no longer halts the sketch: the TFT still runs its
  // demo sweep and the LCD reports the failure, so the gauge display is
  // useful even on a bench with no vehicle/transceiver attached.
  canReady = CAN.begin(CanBitRate::BR_500k);
  if (!canReady) {
    printLine(0, "CAN init failed");
    printLine(1, "TFT demo mode");
    Serial.println("CAN initialization failed");
  }

  // Start both schedules immediately, including when millis() is near zero.
  const uint32_t now = millis();
  lastPollAt = now - POLL_INTERVAL_MS;
  lastGaugePollAt = now - GAUGE_POLL_INTERVAL_MS;
  demoAnimStartAt = now;
}

void loop() {
  const uint32_t now = millis();
  updateGaugeButton(now);
  updateEncoder(now);
  updateEncoderSwitch(now);

  if (canReady) {
    // Bound the work per loop even on a busy vehicle network.
    for (uint8_t count = 0; count < 32 && CAN.available(); ++count) {
      const CanMsg message = CAN.read();
      if (pidScanAwaitingResponse && now - pidScanRequestAt <= RESPONSE_TIMEOUT_MS) {
        processPidScanResponse(message, now);
      } else if (awaitingResponse && now - requestAt <= RESPONSE_TIMEOUT_MS) {
        processResponse(message, now);
      }
    }

    if (awaitingResponse && now - requestAt > RESPONSE_TIMEOUT_MS) {
      Serial.print("OBD response timeout, PID 0x");
      Serial.println(readings[pendingReading].pid, HEX);
      awaitingResponse = false;
    }

    updatePidScan(now);

    // Normal reading polls are paused while a PID scan is in progress (or
    // its result is being shown), so they don't contend with the scan's
    // own requests/responses on the bus.
    if (pidScanState == PidScanState::Idle) {
      if (!awaitingResponse && now - lastGaugePollAt >= GAUGE_POLL_INTERVAL_MS) {
        lastGaugePollAt = now;
        requestPid(gaugeReadingIndex, now);
      } else if (!awaitingResponse && now - lastPollAt >= POLL_INTERVAL_MS) {
        lastPollAt = now;
        while (nextReading == gaugeReadingIndex) {
          nextReading = (nextReading + 1) % READING_COUNT;
        }
        requestPid(nextReading, now);
        nextReading = (nextReading + 1) % READING_COUNT;
      }
    }
  }

  static uint32_t lastScrollAt = 0;
  if (now - lastScrollAt >= SCROLL_INTERVAL_MS) {
    lastScrollAt = now;
    topRow = (topRow + 1) % READING_COUNT;
  }

  animateGaugeIndicator(now);

  static uint32_t lastDisplayAt = 0;
  if (now - lastDisplayAt >= 250) {
    lastDisplayAt = now;
    refreshDisplay(now);
    updateGauge(now);
  }
}
