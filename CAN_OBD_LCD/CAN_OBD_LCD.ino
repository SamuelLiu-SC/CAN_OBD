#include <Arduino_CAN.h>
#include <EEPROM.h>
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
// The tick sweep (135 deg start, 270 deg sweep) leaves a gap centered on
// straight-down (90 deg) with no ticks or needle travel, right below the
// gauge rect - an uncluttered spot for the "n/N" selected-PID indicator.
constexpr int16_t GAUGE_PID_INDEX_X = 60;
constexpr int16_t GAUGE_PID_INDEX_Y = 200;
constexpr int16_t GAUGE_PID_INDEX_W = 120;
constexpr int16_t GAUGE_PID_INDEX_H = 20;
// Reading-picker menu: rotating the encoder swaps the gauge for a vertical,
// up/down-scrolling list of reading names (an odd count so one lands dead
// center), then reverts to the normal value view a bit after the last turn.
constexpr uint8_t GAUGE_MENU_VISIBLE_COUNT = 5;
constexpr int16_t GAUGE_MENU_ROW_HEIGHT = GAUGE_RECT_H / GAUGE_MENU_VISIBLE_COUNT;
constexpr uint32_t GAUGE_MENU_TIMEOUT_MS = 1500;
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
constexpr uint32_t GAUGE_POLL_INTERVAL_MS = 250;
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
// Scan results are persisted in the RA4M1's data flash (via the EEPROM API)
// so the round display keeps looping only supported PIDs after a power cycle.
constexpr int PID_SCAN_FLASH_ADDRESS = 0;
constexpr uint32_t PID_SCAN_FLASH_MAGIC = 0x4F424453;  // "OBDS"

// How a PID's data bytes (A, B, C, D, big-endian, `bytes` of them) become a
// number: Unsigned/Signed apply  value = raw * mul / div + offset, where
// value is stored scaled by 10^decimals (e.g. decimals=2 stores 12.34 as
// 1234). Hex PIDs (bit-encoded status values) show the raw bytes in hex.
// minimum/maximum are in the same scaled units and set the gauge needle's
// range.
enum class PidKind {
  Unsigned,
  Signed,
  Hex
};

struct Reading {
  uint8_t pid;
  const char *label;
  const char *unit;
  PidKind kind;
  uint8_t bytes;
  uint8_t decimals;
  int32_t mul;
  int32_t div;
  int32_t offset;
  int32_t minimum;
  int32_t maximum;
  int value;
  uint32_t updatedAt;
  bool valid;
};

#define PID_VAL(pid, label, unit, bytes, mul, div, offset, decimals, minimum, maximum) \
  {pid, label, unit, PidKind::Unsigned, bytes, decimals, mul, div, offset, minimum, maximum, 0, 0, false}
#define PID_SIGNED(pid, label, unit, bytes, mul, div, offset, decimals, minimum, maximum) \
  {pid, label, unit, PidKind::Signed, bytes, decimals, mul, div, offset, minimum, maximum, 0, 0, false}
#define PID_HEX(pid, label, bytes) \
  {pid, label, "", PidKind::Hex, bytes, 0, 1, 1, 0, 0, 1, 0, 0, false}
#define PID_PERCENT(pid, label) PID_VAL(pid, label, "%", 1, 100, 255, 0, 0, 0, 100)
#define PID_TEMP(pid, label) PID_VAL(pid, label, " C", 1, 1, 1, -40, 0, -40, 215)
// (A - 128) * 100 / 128 percent, shown with one decimal.
#define PID_TRIM(pid, label) PID_VAL(pid, label, "%", 1, 1000, 128, -1000, 1, -1000, 992)
// Wide-range O2 sensor: lambda = (A*256 + B) * 2 / 65536.
#define PID_LAMBDA(pid, label) PID_VAL(pid, label, "", 2, 2000, 65536, 0, 3, 0, 2000)
// O2 sensor voltage = A / 200 volts.
#define PID_O2VOLT(pid, label) PID_VAL(pid, label, " V", 1, 5, 1, 0, 3, 0, 1275)
// Catalyst temperature = (A*256 + B) / 10 - 40 degrees C.
#define PID_CATTEMP(pid, label) PID_VAL(pid, label, " C", 2, 1, 1, -400, 1, -400, 65135)

// The first LCD_READING_COUNT entries are the ones the 1602 LCD scrolls
// through and the background poller cycles; the rest are only polled while
// selected on the round display. Mode 01 PIDs that need multi-frame (ISO-TP)
// responses are not included.
Reading readings[] = {
  PID_VAL(PID_RPM, "RPM", "", 2, 1, 4, 0, 0, 0, 8000),
  PID_VAL(0x10, "MAF", " g/s", 2, 1, 1, 0, 2, 0, 65535),
  PID_VAL(PID_RUNTIME, "Runtime", " s", 2, 1, 1, 0, 0, 0, 65535),
  PID_VAL(0x0D, "Speed", " km/h", 1, 1, 1, 0, 0, 0, 255),
  PID_TEMP(0x05, "Coolant"),
  PID_PERCENT(0x04, "Load"),
  PID_PERCENT(0x11, "Throttle"),
  PID_TEMP(0x0F, "Intake"),
  PID_PERCENT(0x2F, "Fuel"),

  PID_HEX(0x01, "Monitor", 4),
  PID_HEX(0x03, "Fuel Sys", 2),
  PID_TRIM(0x06, "STFT B1"),
  PID_TRIM(0x07, "LTFT B1"),
  PID_TRIM(0x08, "STFT B2"),
  PID_TRIM(0x09, "LTFT B2"),
  PID_VAL(0x0A, "Fuel Press", " kPa", 1, 3, 1, 0, 0, 0, 765),
  PID_VAL(0x0B, "MAP", " kPa", 1, 1, 1, 0, 0, 0, 255),
  PID_VAL(0x0E, "Timing Adv", " deg", 1, 5, 1, -640, 1, -640, 635),
  PID_HEX(0x12, "Sec Air", 1),
  PID_HEX(0x13, "O2 Present", 1),
  PID_O2VOLT(0x14, "O2 B1S1"),
  PID_O2VOLT(0x15, "O2 B1S2"),
  PID_O2VOLT(0x16, "O2 B1S3"),
  PID_O2VOLT(0x17, "O2 B1S4"),
  PID_O2VOLT(0x18, "O2 B2S1"),
  PID_O2VOLT(0x19, "O2 B2S2"),
  PID_O2VOLT(0x1A, "O2 B2S3"),
  PID_O2VOLT(0x1B, "O2 B2S4"),
  PID_HEX(0x1C, "OBD Std", 1),
  PID_HEX(0x1D, "O2 Present 2", 1),
  PID_HEX(0x1E, "Aux Input", 1),
  PID_VAL(0x21, "MIL Dist", " mi", 2, 621371, 100000, 0, 1, 0, 407215),
  PID_VAL(0x22, "Rail Press", " kPa", 2, 79, 1, 0, 3, 0, 5177265),
  PID_VAL(0x23, "Rail Gauge", " kPa", 2, 10, 1, 0, 0, 0, 655350),
  PID_LAMBDA(0x24, "Lam B1S1"),
  PID_LAMBDA(0x25, "Lam B1S2"),
  PID_LAMBDA(0x26, "Lam B1S3"),
  PID_LAMBDA(0x27, "Lam B1S4"),
  PID_LAMBDA(0x28, "Lam B2S1"),
  PID_LAMBDA(0x29, "Lam B2S2"),
  PID_LAMBDA(0x2A, "Lam B2S3"),
  PID_LAMBDA(0x2B, "Lam B2S4"),
  PID_PERCENT(0x2C, "EGR Cmd"),
  PID_TRIM(0x2D, "EGR Error"),
  PID_PERCENT(0x2E, "Purge Cmd"),
  PID_VAL(0x30, "Warm-ups", "", 1, 1, 1, 0, 0, 0, 255),
  PID_VAL(0x31, "Clr Dist", " mi", 2, 621371, 100000, 0, 1, 0, 407215),
  PID_SIGNED(0x32, "Evap Press", " Pa", 2, 25, 1, 0, 2, -819200, 819175),
  PID_VAL(0x33, "Baro", " kPa", 1, 1, 1, 0, 0, 0, 255),
  PID_LAMBDA(0x34, "Lam2 B1S1"),
  PID_LAMBDA(0x35, "Lam2 B1S2"),
  PID_LAMBDA(0x36, "Lam2 B1S3"),
  PID_LAMBDA(0x37, "Lam2 B1S4"),
  PID_LAMBDA(0x38, "Lam2 B2S1"),
  PID_LAMBDA(0x39, "Lam2 B2S2"),
  PID_LAMBDA(0x3A, "Lam2 B2S3"),
  PID_LAMBDA(0x3B, "Lam2 B2S4"),
  PID_CATTEMP(0x3C, "Cat B1S1"),
  PID_CATTEMP(0x3D, "Cat B2S1"),
  PID_CATTEMP(0x3E, "Cat B1S2"),
  PID_CATTEMP(0x3F, "Cat B2S2"),
  PID_HEX(0x41, "Monitor DC", 4),
  PID_VAL(0x42, "Ctrl Volt", " V", 2, 1, 1, 0, 3, 0, 16000),
  PID_VAL(0x43, "Abs Load", "%", 2, 100, 255, 0, 0, 0, 200),
  PID_VAL(0x44, "Cmd Equiv", "", 2, 2000, 65536, 0, 3, 0, 2000),
  PID_PERCENT(0x45, "Rel Throttle"),
  PID_TEMP(0x46, "Ambient"),
  PID_PERCENT(0x47, "Abs Thr B"),
  PID_PERCENT(0x48, "Abs Thr C"),
  PID_PERCENT(0x49, "Pedal D"),
  PID_PERCENT(0x4A, "Pedal E"),
  PID_PERCENT(0x4B, "Pedal F"),
  PID_PERCENT(0x4C, "Thr Cmd"),
  PID_VAL(0x4D, "MIL Time", " min", 2, 1, 1, 0, 0, 0, 65535),
  PID_VAL(0x4E, "Clr Time", " min", 2, 1, 1, 0, 0, 0, 65535),
  PID_VAL(0x50, "Max MAF", " g/s", 1, 10, 1, 0, 0, 0, 2550),
  PID_HEX(0x51, "Fuel Type", 1),
  PID_PERCENT(0x52, "Ethanol"),
  PID_VAL(0x53, "Abs Evap", " kPa", 2, 5, 1, 0, 3, 0, 327675),
  PID_SIGNED(0x54, "Evap Press 2", " Pa", 2, 1, 1, 0, 0, -32767, 32768),
  PID_TRIM(0x55, "O2 ST B1B3"),
  PID_TRIM(0x56, "O2 LT B1B3"),
  PID_TRIM(0x57, "O2 ST B2B4"),
  PID_TRIM(0x58, "O2 LT B2B4"),
  PID_VAL(0x59, "Rail Abs", " kPa", 2, 10, 1, 0, 0, 0, 655350),
  PID_PERCENT(0x5A, "Pedal Rel"),
  PID_PERCENT(0x5B, "Hybrid Batt"),
  PID_TEMP(0x5C, "Oil Temp"),
  PID_VAL(0x5D, "Inj Timing", " deg", 2, 100, 128, -21000, 2, -21000, 30163),
  PID_VAL(0x5E, "Fuel Rate", " L/h", 2, 5, 1, 0, 2, 0, 327675),
  PID_HEX(0x5F, "Emissions", 1),
  PID_VAL(0x61, "Drv Torque", "%", 1, 1, 1, -125, 0, -125, 130),
  PID_VAL(0x62, "Act Torque", "%", 1, 1, 1, -125, 0, -125, 130),
  PID_VAL(0x63, "Ref Torque", " Nm", 2, 1, 1, 0, 0, 0, 65535),
  PID_VAL(0xA2, "Cyl Fuel", " mg", 2, 100, 32, 0, 2, 0, 204797),
  PID_VAL(0xA6, "Odometer", " mi", 4, 621371, 1000000, 0, 1, 0, 10000000)
};
constexpr size_t READING_COUNT = sizeof(readings) / sizeof(readings[0]);
constexpr size_t LCD_READING_COUNT = 9;
uint8_t lcdPollRow = 0;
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

struct PidScanFlashRecord {
  uint32_t magic;
  uint32_t bitmaps[PID_SCAN_BLOCK_COUNT];
  uint8_t blocksCompleted;
  uint8_t reserved[3];
  uint32_t checksum;
};

// The round screen alternates between showing the selected reading's value
// (the normal gauge) and, briefly while the encoder is being turned, the
// reading-picker menu (see GAUGE_MENU_TIMEOUT_MS / drawGaugeMenu()).
enum class GaugeMode : uint8_t {
  Value,
  Menu
};
GaugeMode gaugeMode = GaugeMode::Value;
uint32_t gaugeMenuLastActivityAt = 0;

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

// Formats a reading's stored value as text. The gauge shows speed in mph
// (convertSpeed); the LCD keeps km/h.
void formatValue(const Reading &reading, char *out, size_t size,
                 bool convertSpeed) {
  if (reading.kind == PidKind::Hex) {
    snprintf(out, size, "%0*lX", reading.bytes * 2,
             static_cast<unsigned long>(static_cast<uint32_t>(reading.value)));
    return;
  }
  if (convertSpeed && reading.pid == 0x0D) {
    snprintf(out, size, "%ld",
             static_cast<long>(lroundf(reading.value * KMH_TO_MPH)));
    return;
  }
  if (reading.decimals == 0) {
    snprintf(out, size, "%ld", static_cast<long>(reading.value));
    return;
  }
  int32_t scale = 1;
  for (uint8_t i = 0; i < reading.decimals; ++i) {
    scale *= 10;
  }
  const int64_t magnitude = reading.value < 0 ? -static_cast<int64_t>(reading.value)
                                              : reading.value;
  snprintf(out, size, "%s%ld.%0*ld", reading.value < 0 ? "-" : "",
           static_cast<long>(magnitude / scale), reading.decimals,
           static_cast<long>(magnitude % scale));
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
    const Reading &reading = readings[(topRow + row) % LCD_READING_COUNT];
    char line[17];
    if (reading.valid && now - reading.updatedAt <= VALUE_TIMEOUT_MS) {
      char valueText[16];
      formatValue(reading, valueText, sizeof(valueText), false);
      snprintf(line, sizeof(line), "%s: %s%s", reading.label, valueText,
               reading.unit);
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
  if (reading.kind == PidKind::Hex) {
    return 0.0f;
  }
  const float minimum = static_cast<float>(reading.minimum);
  const float maximum = static_cast<float>(reading.maximum);
  const float fraction = (reading.value - minimum) / (maximum - minimum);
  return fraction < 0.0f ? 0.0f : (fraction > 1.0f ? 1.0f : fraction);
}

// The indicator eases toward its target a little each frame instead of
// jumping, so it glides between the 250 ms readings.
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

// Erases the needle dot and its whole comet tail (if drawn), patching any
// tick that erase touched. Shared by the gauge-switch full redraw and by
// entering the reading-picker menu, so the needle never sits frozen in view
// (or half-erased) while something else is being drawn over the gauge.
void eraseGaugeIndicator() {
  if (!gaugeIndicatorDrawn) {
    return;
  }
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

void animateGaugeIndicator(uint32_t now) {
  static uint32_t lastFrameAt = 0;
  // Frozen while the reading-picker menu is up: there's no "current value"
  // sweep to show, and the needle's ring mostly sits outside the menu's
  // text area anyway, so letting it keep animating underneath would just be
  // a distraction (and a pointless redraw) while the user is picking.
  if (!tftReady || gaugeMode != GaugeMode::Value ||
      now - lastFrameAt < GAUGE_ANIM_FRAME_MS) {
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

  char valueText[16];
  if (valid) {
    formatValue(reading, valueText, sizeof(valueText), true);
  } else {
    snprintf(valueText, sizeof(valueText), "--");
  }
  const char *displayUnit = reading.pid == 0x0D ? " mph" : reading.unit;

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
    eraseGaugeIndicator();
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
  // Longer values (e.g. an odometer or hex status bytes) drop to a smaller
  // font so they still fit the 180 px wide gauge area; the width change
  // already triggers the band clear above.
  tft->setTextSize(valueLen <= 6 ? 5 : (valueLen <= 10 ? 3 : 2));
  gaugeCenterPrint(valueText, GAUGE_VALUE_Y);
}

void updateGauge(uint32_t now) {
  if (!tftReady || gaugeMode != GaugeMode::Value) {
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
      stepGaugeReading(true, now);
    }
  }
}

// Tells whether a PID was confirmed supported by the last completed scan.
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

// What the encoder/button can select on the round display: every scanned
// PID that readings[] knows how to decode, or, before any scan has run,
// just the original LCD_READING_COUNT readings.
bool isGaugeSelectable(size_t index) {
  if (!pidScanHasResults) {
    return index < LCD_READING_COUNT;
  }
  return isPidSupported(readings[index].pid);
}

// Draws the reading-picker menu: GAUGE_MENU_VISIBLE_COUNT labels stacked in
// the gauge rect, centered on the currently selected reading, wrapping
// around the selectable list in both directions so it scrolls endlessly.
void drawGaugeMenu() {
  if (!tftReady) {
    return;
  }
  size_t selectable[READING_COUNT];
  size_t total = 0;
  for (size_t i = 0; i < READING_COUNT; ++i) {
    if (isGaugeSelectable(i)) {
      selectable[total++] = i;
    }
  }
  if (total == 0) {
    return;
  }
  size_t currentPos = 0;
  for (size_t i = 0; i < total; ++i) {
    if (selectable[i] == gaugeReadingIndex) {
      currentPos = i;
      break;
    }
  }

  tft->fillRect(GAUGE_RECT_X, GAUGE_RECT_Y, GAUGE_RECT_W, GAUGE_RECT_H, RGB565_BLACK);

  constexpr int32_t half = GAUGE_MENU_VISIBLE_COUNT / 2;
  for (int32_t row = -half; row <= half; ++row) {
    int32_t pos = (static_cast<int32_t>(currentPos) + row) % static_cast<int32_t>(total);
    if (pos < 0) {
      pos += static_cast<int32_t>(total);
    }
    const char *label = readings[selectable[pos]].label;
    const int16_t rowTop =
        static_cast<int16_t>(GAUGE_RECT_Y + (row + half) * GAUGE_MENU_ROW_HEIGHT);

    if (row == 0) {
      // Highlight band behind the centered, selected entry.
      tft->fillRect(GAUGE_RECT_X, rowTop, GAUGE_RECT_W, GAUGE_MENU_ROW_HEIGHT,
                    RGB565_DARKSLATEGRAY);
      tft->setTextColor(RGB565_WHITE, RGB565_DARKSLATEGRAY);
      tft->setTextSize(2);
      gaugeCenterPrint(label, rowTop + (GAUGE_MENU_ROW_HEIGHT - 16) / 2);
    } else {
      tft->setTextColor(
          (row == 1 || row == -1) ? RGB565_LIGHTGRAY : RGB565_GRAY, RGB565_BLACK);
      tft->setTextSize(1);
      gaugeCenterPrint(label, rowTop + (GAUGE_MENU_ROW_HEIGHT - 8) / 2);
    }
  }
}

// Moves gaugeReadingIndex to the next (or previous) selectable entry,
// wrapping around and skipping the rest. If none qualify, it cycles through
// the LCD readings instead. Also (re)shows the reading-picker menu and
// restarts its on-screen timeout, since this is what the encoder/button
// call on every turn/press.
void stepGaugeReading(bool forward, uint32_t now) {
  size_t index = gaugeReadingIndex;
  bool found = false;
  for (size_t attempts = 0; attempts < READING_COUNT; ++attempts) {
    index = forward ? (index + 1) % READING_COUNT
                     : (index + READING_COUNT - 1) % READING_COUNT;
    if (isGaugeSelectable(index)) {
      found = true;
      break;
    }
  }
  gaugeReadingIndex = found ? index
      : (forward ? (gaugeReadingIndex + 1) % LCD_READING_COUNT
                 : (gaugeReadingIndex + LCD_READING_COUNT - 1) % LCD_READING_COUNT);

  if (gaugeMode == GaugeMode::Value) {
    // Entering the menu: clear away the needle/tail first so it doesn't
    // just sit there frozen, half-hidden behind the menu text.
    eraseGaugeIndicator();
    gaugeMode = GaugeMode::Menu;
  }
  gaugeMenuLastActivityAt = now;
  drawGaugeMenu();
}

// Switches the round screen back from the reading-picker menu to the
// normal gauge once it's been idle (no encoder turns/button presses) for
// GAUGE_MENU_TIMEOUT_MS. Invalidating lastGaugeIndex forces updateGauge()'s
// next call to treat this like a fresh reading selection, fully redrawing
// the gauge (label/unit/value) instead of assuming it's still on screen.
void updateGaugeMenuTimeout(uint32_t now) {
  if (gaugeMode == GaugeMode::Menu &&
      now - gaugeMenuLastActivityAt >= GAUGE_MENU_TIMEOUT_MS) {
    gaugeMode = GaugeMode::Value;
    lastGaugeIndex = READING_COUNT;
  }
}

// Makes sure the gauge is showing a selectable reading once scan results
// exist, without disturbing it when nothing in readings[] qualifies.
void ensureGaugeReadingSupported() {
  for (size_t i = 0; i < READING_COUNT; ++i) {
    if (isGaugeSelectable(i)) {
      if (!isGaugeSelectable(gaugeReadingIndex)) {
        gaugeReadingIndex = i;
      }
      return;
    }
  }
}

// Draws "n/N" (n = 1-based position of the current gauge PID among all
// currently selectable PIDs, in readings[] order; N = how many are
// selectable) in the gap the tick sweep leaves below the gauge. Redraws
// only when either number changes, and only re-clears the band when the
// printed text's width (character count) changes, matching the
// flicker-avoidance approach used for the gauge value band.
void updateGaugePidIndicator() {
  if (!tftReady) {
    return;
  }
  static size_t lastOrdinal = 0;
  static size_t lastTotal = 0;
  static size_t lastTextLen = 0;
  static bool initialized = false;

  size_t ordinal = 0;
  size_t total = 0;
  for (size_t i = 0; i < READING_COUNT; ++i) {
    if (!isGaugeSelectable(i)) {
      continue;
    }
    ++total;
    if (i <= gaugeReadingIndex) {
      ordinal = total;
    }
  }

  if (initialized && ordinal == lastOrdinal && total == lastTotal) {
    return;
  }
  initialized = true;
  lastOrdinal = ordinal;
  lastTotal = total;

  char text[12];
  snprintf(text, sizeof(text), "%u/%u", static_cast<unsigned>(ordinal),
           static_cast<unsigned>(total));
  const size_t textLen = strlen(text);
  if (textLen != lastTextLen) {
    tft->fillRect(GAUGE_PID_INDEX_X, GAUGE_PID_INDEX_Y, GAUGE_PID_INDEX_W,
                  GAUGE_PID_INDEX_H, RGB565_BLACK);
    lastTextLen = textLen;
  }
  tft->setTextColor(RGB565_WHITE, RGB565_BLACK);
  tft->setTextSize(2);
  gaugeCenterPrint(text, GAUGE_PID_INDEX_Y);
}

uint32_t pidScanRecordChecksum(const PidScanFlashRecord &record) {
  uint32_t sum = record.magic ^ record.blocksCompleted;
  for (uint8_t i = 0; i < PID_SCAN_BLOCK_COUNT; ++i) {
    sum = (sum * 31U) + record.bitmaps[i];
  }
  return sum;
}

void savePidScanResults() {
  PidScanFlashRecord record = {};
  record.magic = PID_SCAN_FLASH_MAGIC;
  memcpy(record.bitmaps, pidSupportBitmap, sizeof(record.bitmaps));
  record.blocksCompleted = pidScanBlocksCompleted;
  record.checksum = pidScanRecordChecksum(record);
  EEPROM.put(PID_SCAN_FLASH_ADDRESS, record);
  Serial.println("PID scan results saved to flash");
}

void loadPidScanResults() {
  PidScanFlashRecord record;
  EEPROM.get(PID_SCAN_FLASH_ADDRESS, record);
  if (record.magic != PID_SCAN_FLASH_MAGIC ||
      record.blocksCompleted == 0 ||
      record.blocksCompleted > PID_SCAN_BLOCK_COUNT ||
      record.checksum != pidScanRecordChecksum(record)) {
    return;
  }
  memcpy(pidSupportBitmap, record.bitmaps, sizeof(pidSupportBitmap));
  pidScanBlocksCompleted = record.blocksCompleted;
  pidScanHasResults = true;
  ensureGaugeReadingSupported();
  Serial.println("Loaded PID scan results from flash");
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
      stepGaugeReading(digitalRead(ENCODER_DT_PIN) == HIGH, now);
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

void finishPidScan(uint32_t now) {
  pidScanAwaitingResponse = false;
  pidScanState = PidScanState::ShowingResult;
  pidScanResultShownAt = now;
  // Only persist if this scan got at least one block; a scan that got no
  // response at all must not wipe previously saved results.
  if (pidScanBlock > 0) {
    ensureGaugeReadingSupported();
    savePidScanResults();
  }
}

void requestPidSupportBlock(uint32_t now) {
  const uint8_t pid = pidScanBlock * 0x20;
  const uint8_t data[8] = {0x02, 0x01, pid, 0, 0, 0, 0, 0};
  const CanMsg message(CanStandardId(REQUEST_ID), sizeof(data), data);
  const int result = CAN.write(message);
  if (result < 0) {
    Serial.print("PID scan request failed: ");
    Serial.println(result);
    finishPidScan(now);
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
    finishPidScan(now);
  }
}

void updatePidScan(uint32_t now) {
  if (pidScanState == PidScanState::Requesting) {
    if (pidScanAwaitingResponse) {
      if (now - pidScanRequestAt > RESPONSE_TIMEOUT_MS) {
        Serial.println("PID scan response timeout, stopping scan");
        finishPidScan(now);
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
  if (payloadLength < 2 + reading.bytes) {
    return;
  }

  uint32_t raw = 0;
  for (uint8_t i = 0; i < reading.bytes; ++i) {
    raw = (raw << 8) | message.data[3 + i];
  }
  if (reading.kind == PidKind::Hex) {
    reading.value = static_cast<int>(raw);
  } else {
    int64_t signedRaw = raw;
    if (reading.kind == PidKind::Signed) {
      if (reading.bytes == 1) {
        signedRaw = static_cast<int8_t>(raw);
      } else if (reading.bytes == 2) {
        signedRaw = static_cast<int16_t>(raw);
      } else {
        signedRaw = static_cast<int32_t>(raw);
      }
    }
    int64_t scaled = signedRaw * reading.mul / reading.div + reading.offset;
    if (scaled > INT32_MAX) {
      scaled = INT32_MAX;
    } else if (scaled < INT32_MIN) {
      scaled = INT32_MIN;
    }
    reading.value = static_cast<int>(scaled);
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
  loadPidScanResults();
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
  updateGaugeMenuTimeout(now);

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
    // Only PIDs that are currently on screen are requested: the gauge's PID
    // (when the TFT is working) and the two PIDs on the LCD rows.
    if (pidScanState == PidScanState::Idle) {
      if (tftReady && !awaitingResponse &&
          now - lastGaugePollAt >= GAUGE_POLL_INTERVAL_MS) {
        lastGaugePollAt = now;
        requestPid(gaugeReadingIndex, now);
      } else if (!awaitingResponse && now - lastPollAt >= POLL_INTERVAL_MS) {
        lastPollAt = now;
        // Alternate between the two visible LCD rows, skipping a row the
        // gauge is already polling more often.
        for (uint8_t attempt = 0; attempt < 2; ++attempt) {
          const size_t index = (topRow + lcdPollRow) % LCD_READING_COUNT;
          lcdPollRow ^= 1;
          if (!(tftReady && index == gaugeReadingIndex)) {
            requestPid(index, now);
            break;
          }
        }
      }
    }
  }

  static uint32_t lastScrollAt = 0;
  if (now - lastScrollAt >= SCROLL_INTERVAL_MS) {
    lastScrollAt = now;
    topRow = (topRow + 1) % LCD_READING_COUNT;
  }

  animateGaugeIndicator(now);

  static uint32_t lastDisplayAt = 0;
  if (now - lastDisplayAt >= 250) {
    lastDisplayAt = now;
    refreshDisplay(now);
    updateGauge(now);
    updateGaugePidIndicator();
  }
}
