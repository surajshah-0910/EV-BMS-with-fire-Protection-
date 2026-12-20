/*
  EV Battery Management System with Charge Monitor and Fire Protection
  Board  : Arduino Nano (A4/A5 are reserved for I2C LCD)
  Pack   : 4S Li-ion (4 x 18650), 16.8 V full
  Libraries: LiquidCrystal_I2C, OneWire, DallasTemperature

  Pin map
    A0..A3 : cell tap voltage dividers (cumulative taps C1..C4)
    A6     : ACS712-20A current sensor output
    A7     : MQ-2 smoke / gas sensor (analog)
    D3     : DS18B20 battery temperature sensor (4.7k pull-up to 5V)
    D2     : Flame sensor (digital, LOW = flame)
    D4     : Charger relay   (active LOW)
    D5     : Load relay      (active LOW)
    D6     : Fire suppression pump / fan relay (active LOW)
    D7     : Buzzer
    D8     : Red LED   (fault)
    D9     : Green LED (normal)
    A4/A5  : SDA/SCL for 16x2 I2C LCD (0x27)
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>

OneWire oneWire(3);
DallasTemperature ds(&oneWire);

LiquidCrystal_I2C lcd(0x27, 16, 2);

// ---------------- Pins ----------------
const uint8_t PIN_CELL[4] = {A0, A1, A2, A3};
const uint8_t PIN_CURRENT = A6;
const uint8_t PIN_SMOKE   = A7;
const uint8_t PIN_FLAME   = 2;
const uint8_t RELAY_CHG   = 4;
const uint8_t RELAY_LOAD  = 5;
const uint8_t RELAY_FIRE  = 6;
const uint8_t BUZZER      = 7;
const uint8_t LED_FAULT   = 8;
const uint8_t LED_OK      = 9;

// ---------------- Calibration ----------------
const float VREF = 5.0;
// Divider ratios for cumulative taps (calibrate with a multimeter)
const float DIV_RATIO[4] = {1.0, 2.0, 3.0, 4.0};   // e.g. 10k/10k = 2.0
const float ACS_SENS   = 0.100;      // V per A for ACS712-20A
const float ACS_OFFSET = 2.5;        // V at zero current
const float PACK_CAPACITY_AH = 2.6;  // pack capacity

// ---------------- Limits ----------------
const float CELL_OVERVOLT  = 4.25;
const float CELL_UNDERVOLT = 3.00;
const float CELL_FULL      = 4.20;
const float OVERCURRENT_A  = 8.0;
const float TEMP_WARN_C    = 45.0;
const float TEMP_CUTOFF_C  = 55.0;
const float TEMP_FIRE_C    = 70.0;
const int   SMOKE_LIMIT    = 450;    // raw ADC, tune in clean air

// ---------------- State ----------------
float cellV[4];
float packV, currentA, tempC = 25.0;
int   smokeRaw;
float soc = 50.0;        // %
float coulombAh = 0;
unsigned long lastMs = 0;
bool fireLatched = false;
bool faultLatched = false;
const char* faultText = "OK";

// ---------------- Helpers ----------------
float readAdcV(uint8_t pin) {
  long s = 0;
  for (uint8_t i = 0; i < 16; i++) s += analogRead(pin);
  return (s / 16.0) * VREF / 1023.0;
}

void setRelay(uint8_t pin, bool on) { digitalWrite(pin, on ? LOW : HIGH); }

void readSensors() {
  float tap[4];
  for (uint8_t i = 0; i < 4; i++) tap[i] = readAdcV(PIN_CELL[i]) * DIV_RATIO[i];
  cellV[0] = tap[0];
  for (uint8_t i = 1; i < 4; i++) cellV[i] = tap[i] - tap[i - 1];
  packV = tap[3];

  currentA = (readAdcV(PIN_CURRENT) - ACS_OFFSET) / ACS_SENS;   // + = charging, - = discharging
  if (fabs(currentA) < 0.08) currentA = 0;

  ds.requestTemperatures();
  float t = ds.getTempCByIndex(0);
  if (t > -100) tempC = t;                                     // keep last value if sensor read fails
  smokeRaw = analogRead(PIN_SMOKE);
}

// Voltage-based SoC for a single Li-ion cell (rough lookup, interpolated)
float socFromVoltage(float v) {
  const float vt[] = {3.00, 3.30, 3.50, 3.60, 3.70, 3.80, 3.90, 4.00, 4.10, 4.20};
  const float st[] = {0,    5,    15,   30,   45,   60,   72,   84,   94,   100};
  if (v <= vt[0]) return 0;
  if (v >= vt[9]) return 100;
  for (uint8_t i = 0; i < 9; i++)
    if (v < vt[i + 1]) return st[i] + (v - vt[i]) * (st[i + 1] - st[i]) / (vt[i + 1] - vt[i]);
  return 100;
}

void updateSoc() {
  unsigned long now = millis();
  float dtH = (now - lastMs) / 3600000.0;
  lastMs = now;
  coulombAh += currentA * dtH;
  soc += (currentA * dtH / PACK_CAPACITY_AH) * 100.0;

  // At rest, gently correct drift using open-circuit voltage
  if (fabs(currentA) < 0.2) {
    float avg = packV / 4.0;
    soc = 0.98 * soc + 0.02 * socFromVoltage(avg);
  }
  soc = constrain(soc, 0, 100);
}

void protect() {
  // ---- Fire protection has top priority ----
  bool flame = (digitalRead(PIN_FLAME) == LOW);
  if (flame || smokeRaw > SMOKE_LIMIT || tempC >= TEMP_FIRE_C) {
    fireLatched = true;
    faultText = flame ? "FLAME!" : (smokeRaw > SMOKE_LIMIT ? "SMOKE!" : "FIRE TEMP");
  }
  if (fireLatched) {
    setRelay(RELAY_CHG, false);
    setRelay(RELAY_LOAD, false);
    setRelay(RELAY_FIRE, true);       // pump / exhaust fan ON
    digitalWrite(LED_FAULT, HIGH);
    digitalWrite(LED_OK, LOW);
    tone(BUZZER, 2500);
    return;                            // latched until power reset
  }

  // ---- Battery faults ----
  bool chgOk = true, loadOk = true;
  faultText = "OK";
  float maxC = 0, minC = 10;
  for (uint8_t i = 0; i < 4; i++) { maxC = max(maxC, cellV[i]); minC = min(minC, cellV[i]); }

  if (maxC >= CELL_OVERVOLT)           { chgOk = false;  faultText = "OVERVOLT"; }
  if (maxC >= CELL_FULL && currentA > 0.05) { chgOk = false; faultText = "FULL"; }
  if (minC <= CELL_UNDERVOLT)          { loadOk = false; faultText = "UNDERVOLT"; }
  if (fabs(currentA) > OVERCURRENT_A)  { chgOk = false; loadOk = false; faultText = "OVERCURR"; }
  if (tempC >= TEMP_CUTOFF_C)          { chgOk = false; loadOk = false; faultText = "OVERTEMP"; }
  if (maxC - minC > 0.30)              { faultText = "IMBALANCE"; }

  setRelay(RELAY_CHG, chgOk);
  setRelay(RELAY_LOAD, loadOk);
  setRelay(RELAY_FIRE, false);

  bool warn = (tempC >= TEMP_WARN_C) || strcmp(faultText, "OK") != 0;
  digitalWrite(LED_FAULT, warn);
  digitalWrite(LED_OK, !warn);
  if (warn) tone(BUZZER, 1200, 120); else noTone(BUZZER);
}

void showLcd() {
  static uint8_t page = 0;
  static unsigned long last = 0;
  if (millis() - last > 2000) { page = (page + 1) % 3; last = millis(); lcd.clear(); }

  lcd.setCursor(0, 0);
  if (fireLatched) {
    lcd.print("!! FIRE ALERT !!");
    lcd.setCursor(0, 1); lcd.print(faultText); lcd.print("  Power cut ");
    return;
  }
  if (page == 0) {
    lcd.print("V:"); lcd.print(packV, 1);
    lcd.print(" I:"); lcd.print(currentA, 1);
    lcd.setCursor(0, 1);
    lcd.print("SoC:"); lcd.print((int)soc); lcd.print("% ");
    lcd.print(currentA > 0.1 ? "CHG" : (currentA < -0.1 ? "DIS" : "IDL"));
  } else if (page == 1) {
    lcd.print("C1:"); lcd.print(cellV[0], 2); lcd.print(" C2:"); lcd.print(cellV[1], 2);
    lcd.setCursor(0, 1);
    lcd.print("C3:"); lcd.print(cellV[2], 2); lcd.print(" C4:"); lcd.print(cellV[3], 2);
  } else {
    lcd.print("T:"); lcd.print(tempC, 1); lcd.print("C Gas:"); lcd.print(smokeRaw);
    lcd.setCursor(0, 1);
    lcd.print("Status:"); lcd.print(faultText);
  }
}

void setup() {
  Serial.begin(9600);
  ds.begin();
  ds.setWaitForConversion(true);
  pinMode(PIN_FLAME, INPUT_PULLUP);
  uint8_t outs[] = {RELAY_CHG, RELAY_LOAD, RELAY_FIRE, BUZZER, LED_FAULT, LED_OK};
  for (uint8_t i = 0; i < 6; i++) pinMode(outs[i], OUTPUT);
  setRelay(RELAY_CHG, false); setRelay(RELAY_LOAD, false); setRelay(RELAY_FIRE, false);

  lcd.init(); lcd.backlight();
  lcd.setCursor(0, 0); lcd.print("EV BMS + Fire");
  lcd.setCursor(0, 1); lcd.print("Protection v1.0");
  delay(2000); lcd.clear();

  readSensors();
  soc = socFromVoltage(packV / 4.0);   // initial SoC from resting voltage
  lastMs = millis();
}

void loop() {
  readSensors();
  updateSoc();
  protect();
  showLcd();

  Serial.print(packV, 2);  Serial.print(',');
  Serial.print(currentA, 2); Serial.print(',');
  Serial.print(soc, 1);    Serial.print(',');
  Serial.print(tempC, 1);  Serial.print(',');
  Serial.print(smokeRaw);  Serial.print(',');
  Serial.println(faultText);
  delay(300);
}
