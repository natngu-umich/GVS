/*
  ESP32 I/O Demo
  - Cycles through 4 LEDs, one on at a time
  - Reads 1 button, 2 switches, and 1 potentiometer (ADC)
  - Reads battery voltage through a resistor divider on IO32 (ADC1)
  - Lets you set the MCP4725 DAC value (0-4095) over Serial
  - Prints all statuses to the Serial Monitor once per second

  Serial Monitor baud rate: 115200
  Line ending: any (Newline, Carriage return, Both, or none+Enter all work)
*/

#include <Adafruit_MCP4725.h>

// ---------- Pin definitions ----------
const int LED_PINS[4]    = {14, 13, 15, 16};
const int BUTTON_PINS[2] = {23, 0};
const int SWITCH_PINS[2] = {26, 27};
const int POT_PIN        = 33;   // ADC1 pin, input-only (safe to use with WiFi)
const int BATT_PIN       = 32;   // ADC1_CH4, fed from battery through a voltage divider

const int SDA_2 = 18;
const int SCL_2 = 19;

// ---------- Timing (milliseconds) ----------
const unsigned long LED_INTERVAL_MS   = 2000;   // how often the active LED advances
const unsigned long PRINT_INTERVAL_MS = 500;   // how often status is printed

// ---------- ADC settings ----------
const int   ADC_MAX      = 4095;  // 12-bit resolution
const float ADC_REF_VOLT = 3.3;   // approximate; ESP32 ADC is not perfectly linear

// ---------- Battery divider settings ----------
// Divider: Battery+ --[R_TOP]--+--[R_BOTTOM]-- GND, with the midpoint going to IO32.
// *** Change these to match your actual resistor values (ohms). ***
const float BATT_R_TOP    = 100000.0;  // resistor from battery+ to the ADC pin
const float BATT_R_BOTTOM = 100000.0;  // resistor from the ADC pin to ground
const float BATT_DIV_RATIO = (BATT_R_TOP + BATT_R_BOTTOM) / BATT_R_BOTTOM;  // Vbatt = Vpin * ratio
const int   BATT_SAMPLES   = 16;       // readings averaged per measurement (reduces ADC noise)

// ---------- DAC settings ----------
// MCP4725 is 12-bit
const long  DAC_MAX  = 4095;
const float DAC_VREF = 3.3;  // DAC supply voltage (used only for the printed estimate)

// ---------- State ----------
int currentLed = 0;
unsigned long lastLedChange = 0;
unsigned long lastPrint = 0;

// ---------- DAC object ----------
Adafruit_MCP4725 dac;

// Set only one LED high, all others low
void setActiveLed(int index) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(LED_PINS[i], (i == index) ? HIGH : LOW);
  }
}

// Average several ADC readings on the battery pin.
// Returns the pin voltage in millivolts (uses the ESP32's factory calibration
// when available) and optionally the averaged raw count.
float readBatteryPinMilliVolts(int *rawOut = nullptr) {
  uint32_t mvSum  = 0;
  uint32_t rawSum = 0;
  for (int i = 0; i < BATT_SAMPLES; i++) {
    mvSum  += analogReadMilliVolts(BATT_PIN);
    rawSum += analogRead(BATT_PIN);
  }
  if (rawOut) *rawOut = rawSum / BATT_SAMPLES;
  return (float) mvSum / BATT_SAMPLES;
}

volatile bool estop = false;
bool estopApplied = false;   // tracks whether the DAC has been forced to the safe value

void IRAM_ATTR onEstopPressed() {
  estop = true;
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // MCP4725 External DAC Setup
  Wire1.begin(SDA_2, SCL_2);
  dac.begin(0x60, &Wire1);
  dac.setVoltage(2048, false);

  // INA219 Current Sensor Setup
  ina219Init();

  for (int i = 0; i < 4; i++) {
    pinMode(LED_PINS[i], OUTPUT);
    digitalWrite(LED_PINS[i], LOW);
  }

  for (int i = 0; i < 2; i++) {
    pinMode(BUTTON_PINS[i], INPUT_PULLUP);
  }
  for (int i = 0; i < 2; i++) {
    pinMode(SWITCH_PINS[i], INPUT_PULLUP);
  }

  attachInterrupt(digitalPinToInterrupt(BUTTON_PINS[1]), onEstopPressed, FALLING);

  analogReadResolution(12);  // 0-4095
  pinMode(POT_PIN, INPUT);

  // Battery sense pin: 11 dB attenuation gives roughly a 0-3.1 V input range.
  // Make sure the divider keeps the pin voltage below ~3.1 V at full battery.
  pinMode(BATT_PIN, INPUT);
  analogSetPinAttenuation(BATT_PIN, ADC_11db);

  setActiveLed(currentLed);

  Serial.println("ESP32 I/O demo started");
  Serial.printf("Type a DAC value (0-%ld) and press Enter to set the output.\n", DAC_MAX);
}

void loop() {
  unsigned long now = millis();

  if (estop && !estopApplied) {
    dac.setVoltage(2048, false);
    estopApplied = true;
  }

  // Advance to the next LED (non-blocking)
  if (now - lastLedChange >= LED_INTERVAL_MS) {
    lastLedChange = now;
    currentLed = (currentLed + 1) % 4;
    setActiveLed(currentLed);
  }

  // Print status once per second
  if (now - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = now;

    // Inputs are active-low because of the internal pull-ups
    bool btn1       = (digitalRead(BUTTON_PINS[0]) == LOW);
    bool btn2       = (digitalRead(BUTTON_PINS[1]) == LOW);
    bool sw1        = (digitalRead(SWITCH_PINS[0]) == LOW);
    bool sw2        = (digitalRead(SWITCH_PINS[1]) == LOW);
    float current   = (float) readCurrent_uA();

    int   potRaw     = analogRead(POT_PIN);
    float potPercent = (potRaw * 100.0) / ADC_MAX;
    float potVolts   = (potRaw * ADC_REF_VOLT) / ADC_MAX;
    // int   dacValue   = potRaw;  // For this demo, the DAC is set to the potentiometer value

    int dacValue = estop ? 2048 : potRaw;
    if (!estop) {
      dac.setVoltage(dacValue, false);
    }

    // Battery voltage (through divider)
    int   battRaw    = 0;
    float battPinV   = readBatteryPinMilliVolts(&battRaw) / 1000.0;  // volts at the ADC pin
    float battVolts  = battPinV * BATT_DIV_RATIO;                    // actual battery voltage

    Serial.println("------------------------------");
    Serial.printf("Active LED : %d (GPIO %d)\n", currentLed + 1, LED_PINS[currentLed]);
    Serial.printf("Button 1   : %s\n", btn1 ? "PRESSED" : "released");
    Serial.printf("Button 2   : %s\n", btn2 ? "PRESSED" : "released");
    Serial.printf("Switch 1   : %s\n", sw1 ? "ON" : "OFF");
    Serial.printf("Switch 2   : %s\n", sw2 ? "ON" : "OFF");
    Serial.printf("Pot        : %d / %d  (%.1f%%, ~%.2f V)\n",
                  potRaw, ADC_MAX, potPercent, potVolts);
    Serial.printf("Battery    : %.2f V  (pin %.3f V, raw %d / %d)\n",
                  battVolts, battPinV, battRaw, ADC_MAX);
    Serial.printf("DAC        : %d / %ld  (~%.3f V)\n",
                  dacValue, DAC_MAX, (dacValue * DAC_VREF) / DAC_MAX);
    Serial.printf("Current    : %.1f uA\n", current);
  }
}