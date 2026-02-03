/**
 * Teensy 4.1 Goldenmate UPS Display Decoder
 * 
 * Reads segment display via Holtek SPI interface (CS, DIN, SCK pins).
 * Decodes into upsData struct updated in real-time via interrupts.
 * No network, no config, no dependencies—just pure display reading.
 * 
 * Wiring:
 * - SCK_PIN (6)  -> Holtek clock line
 * - DIN_PIN (7)  -> Holtek data line  
 * - CS_PIN (5)   -> Holtek chip-select line
 * 
 * Access display state via global 'binPayload' struct.
 */

#include <Arduino.h>

// Pin mappings (adjust to your wiring)
#define CS_PIN 10
#define DIN_PIN 11
#define SCK_PIN 13

#define BATTERY_WH 226

// ============================================================================
// Display Data Struct (16 bytes)
// ============================================================================

struct flagBits {
  uint16_t OnUPS : 1;
  uint16_t OnAC : 1;
  uint16_t error : 1;
  uint16_t charging : 1;
  uint16_t noData : 1;
  uint16_t battLevel : 3;       // 0-7 (battery level indicator)
  uint16_t battDisplay : 5;     // Raw segment bits (0-4 blink)
  uint16_t needCycle : 1;
  uint16_t shuttingOff : 1;
  uint16_t reserved : 1;
};

struct upsData {
  uint8_t  head[2];             // 0xAB, 0xCD
  flagBits b;
  uint8_t  VoltsIn;
  uint8_t  VoltsOut;
  uint16_t WattsIn;
  uint16_t WattsOut;
  uint16_t Capacity;
  uint8_t  battPercent;
  uint8_t  Health;
  uint8_t  reserved;
  uint8_t  sum;
};

upsData binPayload;

// ============================================================================
// Holtek SPI Decoding (ISR-driven)
// ============================================================================

struct holtekBits {
  uint16_t data : 4;
  uint16_t addr : 6;
  uint16_t cmd : 3;
};

union holtek {
  uint16_t w;
  holtekBits h;
};

volatile holtek hx;
volatile uint8_t ups_nibble[32];
volatile bool bReady = false;

void CLK_ISR() {
  hx.w <<= 1UL;
  hx.w |= digitalRead(DIN_PIN);
}

void CS_ISR() {
  if (hx.h.cmd != 5) {
    hx.w = 0;
    return;
  }
  if (hx.h.addr & 0x20) {
    hx.w = 0;
    return;
  }

  ups_nibble[hx.h.addr] = hx.h.data;
  if (hx.h.addr == 28 || hx.h.addr == 29) {
    bReady = true;
  }
  hx.w = 0;
}

// ============================================================================
// 7-Segment Decoders
// ============================================================================

uint8_t convertVDig(uint8_t n) {
  uint8_t dig = ((ups_nibble[n + 1] << 4) | ups_nibble[n]) & 0x7F;

  switch (dig) {
    case 0b0000000: return 0;
    case 0b1011111: return 0;
    case 0b0000110: return 1;
    case 0b0111101: return 2;
    case 0b0101111: return 3;
    case 0b1100110: return 4;
    case 0b1101011: return 5;
    case 0b1111011: return 6;
    case 0b0001110: return 7;
    case 0b1111111: return 8;
    case 0b1101111: return 9;
  }
  return 0xFF;
}

uint8_t convertWDig(uint8_t n) {
  uint8_t dig = ups_nibble[n + 1] | ((ups_nibble[n] << 3) & 0x70);

  switch (dig) {
    case 0b0000000: return 0;
    case 0b1011111: return 0;
    case 0b0000110: return 1;
    case 0b1101011: return 2;
    case 0b0101111: return 3;
    case 0b0110110: return 4;
    case 0b0111101: return 5;
    case 0b1111101: return 6;
    case 0b0000111: return 7;
    case 0b1111111: return 8;
    case 0b0111111: return 9;
    case 0b1011110: return 10;
  }
  return 0xFF;
}

// ============================================================================
// Display Decoding Logic
// ============================================================================

bool decodeSegments(upsData& udata) {
  uint8_t vIn[3], vOut[3], wIn[4], wOut[4];
  static uint8_t lastBattDisp[5];

  udata.b.noData = 0;

  // Error check
  if (convertWDig(2) == 10) {
    udata.b.error = 1;
    udata.WattsIn = (convertWDig(4) * 10) + convertWDig(6);
    return true;
  }

  udata.Capacity = BATTERY_WH;
  udata.Health = 100;
  udata.b.error = 0;
  udata.b.OnUPS = (ups_nibble[18] & 8) ? true : false;
  udata.b.OnAC = (ups_nibble[25] & 8) ? true : false;

  if (udata.b.OnAC && udata.b.OnUPS) {
    udata.b.OnUPS = 0;
  }

  // Voltage digits
  vIn[0] = convertVDig(24);
  vIn[1] = convertVDig(26);
  vIn[2] = convertVDig(28);
  vOut[0] = convertVDig(17);
  vOut[1] = convertVDig(19);
  vOut[2] = convertVDig(21);

  // Watt digits
  wIn[0] = convertWDig(0);
  wIn[1] = convertWDig(2);
  wIn[2] = convertWDig(4);
  wIn[3] = convertWDig(6);
  wOut[0] = convertWDig(9);
  wOut[1] = convertWDig(11);
  wOut[2] = convertWDig(13);
  wOut[3] = convertWDig(15);

  // Validate and assign voltages
  uint16_t voltsIn = 0, voltsOut = 0;

  if (vIn[0] != 0xFF && vIn[1] != 0xFF && vIn[2] != 0xFF) {
    voltsIn = vIn[0] + (vIn[1] * 10) + (vIn[2] * 100);
  }
  if (vOut[0] != 0xFF && vOut[1] != 0xFF && vOut[2] != 0xFF) {
    voltsOut = vOut[0] + (vOut[1] * 10) + (vOut[2] * 100);
  }

  if (voltsIn < 125) {
    if (voltsIn != 0 || !udata.b.OnAC) {
      udata.VoltsIn = voltsIn;
    }
  }
  if (voltsOut && voltsOut < 125) {
    udata.VoltsOut = voltsOut;
  }

  // Validate and assign watts
  if (wIn[0] != 0xFF && wIn[1] != 0xFF && wIn[2] != 0xFF && wIn[3] != 0xFF) {
    udata.WattsIn = (wIn[0] * 1000) + (wIn[1] * 100) + (wIn[2] * 10) + wIn[3];
  }
  if (wOut[0] != 0xFF && wOut[1] != 0xFF && wOut[2] != 0xFF && wOut[3] != 0xFF) {
    udata.WattsOut = (wOut[0] * 1000) + (wOut[1] * 100) + (wOut[2] * 10) + wOut[3];
  }

  // Battery level from display segments
  udata.b.battDisplay = (ups_nibble[8] << 1) | (ups_nibble[9] & 1);

  switch (udata.b.battDisplay) {
    case 0b00000: udata.b.battLevel = 0; break;
    case 0b10000: udata.b.battLevel = 2; break;
    case 0b11000: udata.b.battLevel = 3; break;
    case 0b11100: udata.b.battLevel = 4; break;
    case 0b11110: udata.b.battLevel = 5; break;
    case 0b11111: udata.b.battLevel = 7; break;
  }

  // Blinking detection (alternating display smoothing)
  if (udata.b.battDisplay == 0b00000 &&
      (lastBattDisp[0] == 0b10000 || lastBattDisp[1] == 0b10000 ||
       lastBattDisp[2] == 0b10000 || lastBattDisp[3] == 0b10000 ||
       lastBattDisp[4] == 0b10000)) {
    udata.b.battLevel = 1;
  } else if (udata.b.battDisplay == 0b10000 &&
             (lastBattDisp[0] == 0 || lastBattDisp[1] == 0 ||
              lastBattDisp[2] == 0 || lastBattDisp[3] == 0 ||
              lastBattDisp[4] == 0)) {
    udata.b.battLevel = 1;
  } else if (udata.b.battDisplay == 0b11111 &&
             lastBattDisp[0] == 0b11110 && lastBattDisp[1] == 0b11110 &&
             lastBattDisp[2] == 0b11110 && lastBattDisp[3] == 0b11110 &&
             lastBattDisp[4] == 0b11110) {
    udata.b.battLevel = 5;
  } else if (udata.b.battDisplay == 0b11111 &&
             (lastBattDisp[0] == 0b11110 || lastBattDisp[1] == 0b11110 ||
              lastBattDisp[2] == 0b11110 || lastBattDisp[3] == 0b11110 ||
              lastBattDisp[4] == 0b11110)) {
    udata.b.battLevel = 6;
  } else if (udata.b.battDisplay == 0b11110 &&
             (lastBattDisp[0] == 0b11111 || lastBattDisp[1] == 0b11111 ||
              lastBattDisp[2] == 0b11111 || lastBattDisp[3] == 0b11111 ||
              lastBattDisp[4] == 0b11111)) {
    udata.b.battLevel = 6;
  }

  static uint8_t idx = 0;
  lastBattDisp[idx] = udata.b.battDisplay;
  if (++idx > 4) idx = 0;

  // Battery percent (simplified mapping from level)
  const byte battLevels[] = {5, 10, 20, 40, 60, 80, 90, 100};
  udata.battPercent = battLevels[udata.b.battLevel];

  // Checksum
  udata.head[0] = 0xAB;
  udata.head[1] = 0xCD;
  uint8_t *pData = (uint8_t *)&udata + 2;
  uint8_t sum = 0;
  for (uint8_t i = 0; i < sizeof(upsData) - 3; i++) {
    sum += pData[i];
  }
  udata.sum = sum;

  return true;
}

// ============================================================================
// Main
// ============================================================================

void setup() {
  pinMode(DIN_PIN, INPUT);
  pinMode(SCK_PIN, INPUT);
  // Enable Serial for debugging output
  Serial.begin(115200);

  // Capture Holtek SPI data via hardware interrupts
  attachInterrupt(digitalPinToInterrupt(SCK_PIN), CLK_ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(CS_PIN), CS_ISR, RISING);

  binPayload.b.noData = 1;
}

void loop() {
  // Frame ready when CS toggles after 30 nibble writes
  if (bReady) {
    delay(1);
    bReady = false;
    decodeSegments(binPayload);
    // Print several fields to Serial when any value changes (with timestamp)
    static uint8_t lastBattPercent = 0xFF;
    static uint8_t lastVoltsIn = 0xFF;
    static uint8_t lastVoltsOut = 0xFF;
    static uint16_t lastWattsOut = 0xFFFF;
    static uint8_t lastOnUPS = 0xFF;
    static uint8_t lastOnAC = 0xFF;

    bool changed = false;
    if (binPayload.battPercent != lastBattPercent) changed = true;
    if (binPayload.VoltsIn != lastVoltsIn) changed = true;
    if (binPayload.VoltsOut != lastVoltsOut) changed = true;
    if (binPayload.WattsOut != lastWattsOut) changed = true;
    if ((uint8_t)binPayload.b.OnUPS != lastOnUPS) changed = true;
    if ((uint8_t)binPayload.b.OnAC != lastOnAC) changed = true;

    if (changed) {
      lastBattPercent = binPayload.battPercent;
      lastVoltsIn = binPayload.VoltsIn;
      lastVoltsOut = binPayload.VoltsOut;
      lastWattsOut = binPayload.WattsOut;
      lastOnUPS = (uint8_t)binPayload.b.OnUPS;
      lastOnAC = (uint8_t)binPayload.b.OnAC;

      Serial.print(millis());
      Serial.print(" ms - ");
      Serial.print("Batt: "); Serial.print(binPayload.battPercent); Serial.print("% , ");
      Serial.print("Vin: "); Serial.print(binPayload.VoltsIn); Serial.print("V , ");
      Serial.print("Vout: "); Serial.print(binPayload.VoltsOut); Serial.print("V , ");
      Serial.print("Wout: "); Serial.print(binPayload.WattsOut); Serial.print("W , ");
      Serial.print("OnUPS: "); Serial.print(binPayload.b.OnUPS ? "YES" : "NO"); Serial.print(" , ");
      Serial.print("OnAC: "); Serial.println(binPayload.b.OnAC ? "YES" : "NO");
    }
  }

  // Access binPayload.b.OnUPS, .VoltsIn, .WattsOut, .battPercent, etc. here
}
