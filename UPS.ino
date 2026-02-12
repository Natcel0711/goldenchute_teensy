/**
 * GoldenChut for Teensy 4.1
 * Minimal version that captures and prints Goldenmate UPS display information
 * 
 * Based on the original GoldenChut project by Greg Cunningham, CuriousTech
 * Stripped down to only intercept SPI display data and print it to Serial
 * 
 * Hardware connections:
 * - DIN_PIN (11): Connect to UPS display DIN
 * - SCK_PIN (13): Connect to UPS display SCK
 * - CS_PIN (10): Connect to UPS display CS
 */

// Pin definitions for Teensy 4.1
#define DIN_PIN  11
#define SCK_PIN  13
#define CS_PIN   10

#define BATTERY_WH 226

// Holtek display controller bit structure
struct holtekBits {
  uint16_t data : 4;
  uint16_t addr : 6;
  uint16_t cmd : 3;
};

union holtek {
  uint16_t w;
  holtekBits h;
};

// UPS data structure
struct flagBits {
  uint16_t OnUPS : 1;
  uint16_t OnAC : 1;
  uint16_t error : 1;
  uint16_t charging : 1;
  uint16_t noData : 1;
  uint16_t battLevel : 3;       // 0-7
  uint16_t battDisplay : 5;     // Raw bits 0=top 4=bottom
  uint16_t needCycle : 1;
  uint16_t shuttingOff : 1;
  uint16_t reserved : 1;
};

struct upsData {
  flagBits b;
  uint8_t  VoltsIn;
  uint8_t  VoltsOut;
  uint16_t WattsIn;
  uint16_t WattsOut;
  uint16_t Capacity;
  uint8_t  battPercent;
  uint8_t  Health;
};

// ISR working memory
volatile holtek hx;
volatile uint8_t ups_nibble[32];
volatile bool bReady = false;

upsData currentData;
uint32_t lastUpdateMS = 0;

// Function declarations
void decodeSegments(upsData& udata);
uint8_t convertVDig(uint8_t n);
uint8_t convertWDig(uint8_t n);
void printUPSData();

// Clock ISR - triggered on SCK rising edge
void CLK_ISR() {
  hx.w <<= 1UL;
  hx.w |= digitalRead(DIN_PIN);
}

// CS ISR - triggered on CS rising edge (after 13th bit)
void CS_ISR() {
  if (hx.h.cmd != 5) {  // Only process write commands
    hx.w = 0;
    return;
  }
  
  if (hx.h.addr & 0x20) {  // Block addresses over 31
    hx.w = 0;
    return;
  }

  ups_nibble[hx.h.addr] = hx.h.data;
  
  // When address 28 or 29 is written, we have a complete frame
  if (hx.h.addr == 28 || hx.h.addr == 29) {
    bReady = true;
  }
  
  hx.w = 0;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000); // Wait up to 3 seconds for Serial
  
  Serial.println("\nGoldenChut Teensy 4.1 - UPS Display Monitor");
  Serial.println("=========================================\n");
  
  // Configure pins
  pinMode(DIN_PIN, INPUT);
  pinMode(SCK_PIN, INPUT);
  pinMode(CS_PIN, INPUT);
  
  // Attach interrupts
  attachInterrupt(digitalPinToInterrupt(SCK_PIN), CLK_ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(CS_PIN), CS_ISR, RISING);
  
  // Initialize data structure
  currentData.b.noData = 1;
  currentData.Capacity = BATTERY_WH;
  currentData.Health = 100;
  
  Serial.println("Waiting for UPS display data...\n");
}

void loop() {
  // Check if we have new data from the display
  if (bReady) {
    delay(1); // Small delay for stability
    bReady = false;
    
    lastUpdateMS = millis();
    
    // Decode the segment data
    decodeSegments(currentData);
    
    // Print the decoded data
    printUPSData();
  }
  
  // Check for timeout (display not updating)
  if (millis() - lastUpdateMS > 3000 && lastUpdateMS != 0) {
    currentData.b.noData = 1;
    lastUpdateMS = 0;
  }
}

void decodeSegments(upsData& udata) {
  uint8_t vIn[3];
  uint8_t vOut[3];
  uint8_t wIn[4];
  uint8_t wOut[4];
  static uint8_t lastBattDisp[5];

  udata.b.noData = 0;

  // Check for error display (U## format)
  if (convertWDig(2) == 10) {
    udata.b.error = 1;
    udata.WattsIn = (convertWDig(4) * 10) + convertWDig(6);
    return;
  }

  udata.b.error = 0;
  udata.b.OnUPS = (ups_nibble[18] & 8) ? 1 : 0;
  udata.b.OnAC = (ups_nibble[25] & 8) ? 1 : 0;

  // Fix bad data
  if (udata.b.OnAC && udata.b.OnUPS) {
    udata.b.OnUPS = 0;
  }

  // Decode voltage displays
  vIn[0] = convertVDig(24);
  vIn[1] = convertVDig(26);
  vIn[2] = convertVDig(28);
  vOut[0] = convertVDig(17);
  vOut[1] = convertVDig(19);
  vOut[2] = convertVDig(21);

  // Decode wattage displays
  wIn[0] = convertWDig(0);
  wIn[1] = convertWDig(2);
  wIn[2] = convertWDig(4);
  wIn[3] = convertWDig(6);
  wOut[0] = convertWDig(9);
  wOut[1] = convertWDig(11);
  wOut[2] = convertWDig(13);
  wOut[3] = convertWDig(15);

  // Calculate voltages
  uint16_t voltsIn = 0;
  uint16_t voltsOut = 0;

  if (vIn[0] != 0xFF && vIn[1] != 0xFF && vIn[2] != 0xFF) {
    voltsIn = vIn[0] + (vIn[1] * 10) + (vIn[2] * 100);
  }

  if (vOut[0] != 0xFF && vOut[1] != 0xFF && vOut[2] != 0xFF) {
    voltsOut = vOut[0] + (vOut[1] * 10) + (vOut[2] * 100);
  }

  // Calculate watts
  if (wIn[0] != 0xFF && wIn[1] != 0xFF && wIn[2] != 0xFF && wIn[3] != 0xFF) {
    udata.WattsIn = (wIn[0] * 1000) + (wIn[1] * 100) + (wIn[2] * 10) + wIn[3];
  }

  if (wOut[0] != 0xFF && wOut[1] != 0xFF && wOut[2] != 0xFF && wOut[3] != 0xFF) {
    udata.WattsOut = (wOut[0] * 1000) + (wOut[1] * 100) + (wOut[2] * 10) + wOut[3];
  }

  // Store valid voltages
  if (voltsIn < 125) {  // Adjust if using 240V
    if (voltsIn == 0 && udata.b.OnAC) {
      // Glitch, ignore
    } else {
      udata.VoltsIn = voltsIn;
    }
  }
  
  if (voltsOut && voltsOut < 125) {
    udata.VoltsOut = voltsOut;
  }

  // Decode battery display
  udata.b.battDisplay = (ups_nibble[8] << 1) | (ups_nibble[9] & 1);
    
  switch (udata.b.battDisplay) {
    case 0b00000: udata.b.battLevel = 0; break; // <= 4%
    case 0b10000: udata.b.battLevel = 2; break; // blinking = 5-9%, solid = 10-19%
    case 0b11000: udata.b.battLevel = 3; break; // 30-39%
    case 0b11100: udata.b.battLevel = 4; break; // 40-59%
    case 0b11110: udata.b.battLevel = 5; break; // 60-79%
    case 0b11111: udata.b.battLevel = 7; break; // blinking = 80-89%, solid = 90-100%
  }

  // Detect blinking patterns for more accurate battery level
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

  // Update history
  static uint8_t idx = 0;
  lastBattDisp[idx] = udata.b.battDisplay;
  if (++idx > 4) idx = 0;

  // Convert battery level to percentage (approximate)
  const byte battLevels[] = {5, 10, 20, 40, 60, 80, 90, 100};
  if (udata.b.battLevel < 8) {
    udata.battPercent = battLevels[udata.b.battLevel];
  }

  // Detect charging
  udata.b.charging = (udata.b.OnAC && !udata.b.OnUPS && udata.battPercent < 100) ? 1 : 0;
}

uint8_t convertVDig(uint8_t n) {
  uint8_t dig = ((ups_nibble[n + 1] << 4) | ups_nibble[n]) & 0x7F;

  switch (dig) {
    //  DFGEABC  
    case 0b0000000: return 0; // blank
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
  return 0xFF; // invalid
}

uint8_t convertWDig(uint8_t n) {
  uint8_t dig = ups_nibble[n + 1] | ((ups_nibble[n] << 3) & 0x70);

  switch (dig) {
    // EGFDCBA
    case 0b0000000: return 0; // blank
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
    case 0b1011110: return 10; // U (error display)
  }
  return 0xFF; // invalid
}

void printUPSData() {
  Serial.println("=== UPS Status Update ===");
  Serial.print("Time: ");
  Serial.print(millis() / 1000);
  Serial.println(" seconds");
  
  if (currentData.b.error) {
    Serial.print("ERROR CODE: U");
    Serial.println(currentData.WattsIn);
    const char* errorMsgs[] = {
      "", "Low Voltage", "High Voltage", "Short Circuit",
      "Temperature", "Overload", "Communication", "Fan",
      "High Output Voltage", "High Output Voltage"
    };
    uint8_t errIdx = currentData.WattsIn / 10;
    if (errIdx < 10) {
      Serial.print("Description: ");
      Serial.println(errorMsgs[errIdx]);
    }
  } else {
    Serial.print("Power Source: ");
    if (currentData.b.OnUPS) {
      Serial.println("BATTERY (UPS Mode)");
    } else if (currentData.b.OnAC) {
      Serial.println("AC POWER");
    } else {
      Serial.println("UNKNOWN");
    }
    
    if (currentData.b.charging) {
      Serial.println("Status: CHARGING");
    }
    
    Serial.println("\n--- Voltages ---");
    Serial.print("Input:  ");
    Serial.print(currentData.VoltsIn);
    Serial.println(" V");
    Serial.print("Output: ");
    Serial.print(currentData.VoltsOut);
    Serial.println(" V");
    
    Serial.println("\n--- Power ---");
    Serial.print("Input:  ");
    Serial.print(currentData.WattsIn);
    Serial.println(" W");
    Serial.print("Output: ");
    Serial.print(currentData.WattsOut);
    Serial.println(" W");
    
    Serial.println("\n--- Battery ---");
    Serial.print("Level: ~");
    Serial.print(currentData.battPercent);
    Serial.println(" %");
    Serial.print("Bars: ");
    for (int i = 4; i >= 0; i--) {
      if (currentData.b.battDisplay & (1 << i)) {
        Serial.print("█");
      } else {
        Serial.print("░");
      }
    }
    Serial.println();
    Serial.print("Capacity: ");
    Serial.print(currentData.Capacity);
    Serial.println(" Wh");
    Serial.print("Health: ");
    Serial.print(currentData.Health);
    Serial.println(" %");
  }
  
  Serial.println("\n");
}

/*
Display segment mapping (from original documentation):
https://datasheet.octopart.com/HT1621B-Holtek-datasheet-180022271.pdf

   A
F     B
   G
E     C
   D

SEG    COM  2   1  0
00000  1E  1G  1F  XX  // watts L
00001  1D  1C  1B  1A
00002  2E  2G  2F  XX
00003  2D  2C  2B  2A
00004  3E  3G  3F  XX
00005  3D  3C  3B  3A
00006  4E  4G  4F   W
00007  4D  4C  4B  4A
00008  B1  B2  B3  B4  // battery bars
00009  1E  1G  1F  B5  // watts R and B5
00010  1D  1C  1B  1A  
00011  2E  2G  2F  XX
00012  2D  2C  2B  2A
00013  3E  3G  3F  XX
00014  3D  3C  3B  3A
00015  4E  4G  4F   W
00016  4D  4C  4B  4A
00017  3A  3B  3C  3D  // volts R
00018  OUT 3F  3G  3E  // OUT = On UPS
00019  2A  2B  2C  2D
00020  US  2F  2G  2E  // US = Right underscore
00021  1A  1B  1C  1D
00022  OP  1F  1G  1E  // OP = OUTPUT label
00023  GM  00  00  00  // GM = Goldenmate logo
00024  3A  3B  3C  3D  // volts L
00025  AC  3F  3G  3E  // AC = On AC
00026  2A  2B  2C  2D
00027  US  2F  2G  2E  // US = Left underscore
00028  1A  1B  1C  1D
00029  IN  1F  1G  1E  // IN = Input label
*/
