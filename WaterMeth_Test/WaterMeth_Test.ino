/*
 * WaterMeth_Test.ino
 * Water/Methanol Injection System - Arduino Nano Hardware Test
 * Target: Cummins 6CTA8.3
 *
 * This sketch performs a sequential hardware self-test of all I/O used
 * by the water/methanol injection controller. Run this before flashing
 * the production firmware to verify wiring and sensor operation.
 *
 * Serial output: 115200 baud
 *
 * Pin Assignments
 * ---------------
 * Analog Inputs
 *   A0  - MAP sensor (boost pressure, 0-5 V -> 0-30 psi)
 *   A1  - Coolant temperature sensor (NTC thermistor)
 *   A2  - Water/meth fluid level sensor (resistive or 0-5 V)
 *   A3  - TPS / throttle position (optional, 0-5 V)
 *
 * Digital Inputs
 *   D2  - Enable/disable switch (LOW = enabled, internal pull-up)
 *   D3  - Flow sensor pulse input (interrupt-capable)
 *   D4  - Float switch / low-fluid warning (LOW = low fluid, pull-up)
 *
 * Digital Outputs
 *   D5  - Pump relay (HIGH = pump ON)   [PWM capable]
 *   D6  - Solenoid valve (HIGH = open)  [PWM capable]
 *   D7  - Fault / warning LED (HIGH = fault)
 *   D8  - Status / run LED (HIGH = running)
 *
 * PWM Output
 *   D9  - Pump speed control (0-255 duty cycle, ~490 Hz)
 */

// ---------------------------------------------------------------------------
// Pin definitions
// ---------------------------------------------------------------------------
const uint8_t PIN_MAP_SENSOR   = A0;
const uint8_t PIN_COOLANT_TEMP = A1;
const uint8_t PIN_FLUID_LEVEL  = A2;
const uint8_t PIN_TPS          = A3;

const uint8_t PIN_ENABLE_SW    = 2;
const uint8_t PIN_FLOW_SENSOR  = 3;
const uint8_t PIN_FLOAT_SW     = 4;

const uint8_t PIN_PUMP_RELAY   = 5;
const uint8_t PIN_SOLENOID     = 6;
const uint8_t PIN_FAULT_LED    = 7;
const uint8_t PIN_STATUS_LED   = 8;
const uint8_t PIN_PUMP_PWM     = 9;

// ---------------------------------------------------------------------------
// Sensor scaling constants
// ---------------------------------------------------------------------------
// MAP sensor: 0.5 V = 0 psi boost, 4.5 V = 30 psi boost (generic 3-bar MAP)
const float MAP_V_MIN   = 0.5f;   // volts at 0 psi
const float MAP_V_MAX   = 4.5f;   // volts at MAP_PSI_MAX
const float MAP_PSI_MAX = 30.0f;

// Coolant temp: simple voltage divider with NTC thermistor
// Steinhart-Hart coefficients (example for 10k NTC B=3950)
const float THERMISTOR_R_REF  = 10000.0f;  // ohms, fixed resistor
const float THERMISTOR_B      = 3950.0f;
const float THERMISTOR_R_NOM  = 10000.0f;  // ohms at 25 C
const float THERMISTOR_T_NOM  = 298.15f;   // 25 C in Kelvin

// Fluid level: 0 V = empty, 5 V = full (resistive sender, example 0-180 ohm)
const float FLUID_V_EMPTY  = 0.5f;
const float FLUID_V_FULL   = 4.5f;

// ADC reference voltage
const float VREF = 5.0f;

// ---------------------------------------------------------------------------
// Test thresholds / limits
// ---------------------------------------------------------------------------
const float MAP_VOLTAGE_MIN_VALID  = 0.2f;  // below this = sensor fault
const float MAP_VOLTAGE_MAX_VALID  = 4.8f;  // above this = sensor fault
const float TEMP_C_MIN_VALID       = -20.0f;
const float TEMP_C_MAX_VALID       = 130.0f;
const float FLUID_PCT_LOW_WARN     = 15.0f;  // % – warn if below

// Pump / solenoid relay verification: pulse width to check continuity
const uint16_t RELAY_PULSE_MS = 250;  // brief pulse during output test

// Flow sensor: expected minimum pulses during pump pulse test
volatile uint32_t g_flowPulseCount = 0;
const uint16_t    FLOW_MIN_PULSES  = 1;  // at least 1 pulse expected

// ---------------------------------------------------------------------------
// Test result tracking
// ---------------------------------------------------------------------------
enum TestResult { PASS, FAIL, WARN, SKIP };

struct TestRecord {
  const char* name;
  TestResult  result;
  char        detail[48];
};

const uint8_t MAX_TESTS = 16;
TestRecord g_tests[MAX_TESTS];
uint8_t    g_testCount = 0;

// ---------------------------------------------------------------------------
// Helper utilities
// ---------------------------------------------------------------------------
float adcToVolts(int rawAdc) {
  return (rawAdc / 1023.0f) * VREF;
}

float mapVoltstoPSI(float v) {
  float psi = (v - MAP_V_MIN) / (MAP_V_MAX - MAP_V_MIN) * MAP_PSI_MAX;
  return constrain(psi, -2.0f, MAP_PSI_MAX + 2.0f);
}

float thermistorToCelsius(float v) {
  if (v < 0.05f || v > VREF - 0.05f) return -999.0f;  // open/short
  float r = THERMISTOR_R_REF * v / (VREF - v);
  float steinhart = log(r / THERMISTOR_R_NOM) / THERMISTOR_B
                  + 1.0f / THERMISTOR_T_NOM;
  return (1.0f / steinhart) - 273.15f;
}

float fluidLevelPct(float v) {
  float pct = (v - FLUID_V_EMPTY) / (FLUID_V_FULL - FLUID_V_EMPTY) * 100.0f;
  return constrain(pct, 0.0f, 100.0f);
}

void recordTest(const char* name, TestResult result, const char* detail = "") {
  if (g_testCount >= MAX_TESTS) return;
  g_tests[g_testCount].name   = name;
  g_tests[g_testCount].result = result;
  strncpy(g_tests[g_testCount].detail, detail,
          sizeof(g_tests[g_testCount].detail) - 1);
  g_tests[g_testCount].detail[sizeof(g_tests[g_testCount].detail) - 1] = '\0';
  g_testCount++;
}

void printSeparator() {
  Serial.println(F("----------------------------------------"));
}

void printResultLabel(TestResult r) {
  switch (r) {
    case PASS: Serial.print(F("[PASS]")); break;
    case FAIL: Serial.print(F("[FAIL]")); break;
    case WARN: Serial.print(F("[WARN]")); break;
    case SKIP: Serial.print(F("[SKIP]")); break;
  }
}

// ---------------------------------------------------------------------------
// ISR for flow sensor pulse count
// ---------------------------------------------------------------------------
void flowPulseISR() {
  g_flowPulseCount++;
}

// ---------------------------------------------------------------------------
// Individual test functions
// ---------------------------------------------------------------------------

// --- Analog Inputs ---------------------------------------------------------

void testMAPSensor() {
  Serial.println(F("\n>> TEST: MAP Sensor (A0)"));
  int   raw = analogRead(PIN_MAP_SENSOR);
  float v   = adcToVolts(raw);
  float psi = mapVoltstoPSI(v);
  char  buf[48];
  snprintf(buf, sizeof(buf), "%.2f V  %.1f psi  (raw %d)", v, psi, raw);

  TestResult r;
  if (v < MAP_VOLTAGE_MIN_VALID || v > MAP_VOLTAGE_MAX_VALID) {
    r = FAIL;
    Serial.print(F("  Voltage out of range: "));
  } else {
    r = PASS;
    Serial.print(F("  "));
  }
  Serial.println(buf);
  recordTest("MAP Sensor", r, buf);
}

void testCoolantTemp() {
  Serial.println(F("\n>> TEST: Coolant Temp Sensor (A1)"));
  int   raw  = analogRead(PIN_COOLANT_TEMP);
  float v    = adcToVolts(raw);
  float degC = thermistorToCelsius(v);
  char  buf[48];

  TestResult r;
  if (degC < -900.0f) {
    snprintf(buf, sizeof(buf), "%.2f V  sensor open/short", v);
    r = FAIL;
  } else if (degC < TEMP_C_MIN_VALID || degC > TEMP_C_MAX_VALID) {
    snprintf(buf, sizeof(buf), "%.2f V  %.1f C  out of range", v, degC);
    r = WARN;
  } else {
    snprintf(buf, sizeof(buf), "%.2f V  %.1f C", v, degC);
    r = PASS;
  }
  Serial.print(F("  ")); Serial.println(buf);
  recordTest("Coolant Temp", r, buf);
}

void testFluidLevel() {
  Serial.println(F("\n>> TEST: Fluid Level Sensor (A2)"));
  int   raw = analogRead(PIN_FLUID_LEVEL);
  float v   = adcToVolts(raw);
  float pct = fluidLevelPct(v);
  char  buf[48];
  snprintf(buf, sizeof(buf), "%.2f V  %.0f %%", v, pct);
  Serial.print(F("  ")); Serial.println(buf);

  TestResult r = PASS;
  if (pct < FLUID_PCT_LOW_WARN) {
    r = WARN;
    Serial.println(F("  Warning: fluid level low."));
  }
  recordTest("Fluid Level", r, buf);
}

void testTPS() {
  Serial.println(F("\n>> TEST: TPS (A3)"));
  int   raw = analogRead(PIN_TPS);
  float v   = adcToVolts(raw);
  float pct = (v / VREF) * 100.0f;
  char  buf[48];
  snprintf(buf, sizeof(buf), "%.2f V  %.0f %%", v, pct);
  Serial.print(F("  ")); Serial.println(buf);
  // TPS validity is application-dependent; just report.
  recordTest("TPS", PASS, buf);
}

// --- Digital Inputs --------------------------------------------------------

void testEnableSwitch() {
  Serial.println(F("\n>> TEST: Enable Switch (D2)"));
  bool enabled = (digitalRead(PIN_ENABLE_SW) == LOW);  // active-low
  char buf[48];
  snprintf(buf, sizeof(buf), "Switch %s", enabled ? "ENABLED" : "DISABLED");
  Serial.print(F("  ")); Serial.println(buf);
  // Either state is valid for hardware test.
  recordTest("Enable Switch", PASS, buf);
}

void testFloatSwitch() {
  Serial.println(F("\n>> TEST: Float Switch / Low Fluid (D4)"));
  bool low = (digitalRead(PIN_FLOAT_SW) == LOW);  // active-low
  char buf[48];
  snprintf(buf, sizeof(buf), "Fluid level: %s", low ? "LOW (fault)" : "OK");
  Serial.print(F("  ")); Serial.println(buf);
  recordTest("Float Switch", low ? WARN : PASS, buf);
}

// --- Digital Outputs -------------------------------------------------------

void testPumpRelay() {
  Serial.println(F("\n>> TEST: Pump Relay (D5)"));
  Serial.println(F("  Pulsing relay ON for 250 ms..."));

  g_flowPulseCount = 0;
  digitalWrite(PIN_PUMP_RELAY, HIGH);
  delay(RELAY_PULSE_MS);
  uint32_t pulses = g_flowPulseCount;
  digitalWrite(PIN_PUMP_RELAY, LOW);

  char buf[48];
  snprintf(buf, sizeof(buf), "Flow pulses during pulse: %lu", pulses);
  Serial.print(F("  ")); Serial.println(buf);

  TestResult r = PASS;
  if (pulses < FLOW_MIN_PULSES) {
    r = WARN;
    Serial.println(F("  Warning: no flow pulses detected. Check pump/wiring."));
  }
  recordTest("Pump Relay", r, buf);
}

void testSolenoid() {
  Serial.println(F("\n>> TEST: Solenoid Valve (D6)"));
  Serial.println(F("  Pulsing solenoid ON for 250 ms..."));
  digitalWrite(PIN_SOLENOID, HIGH);
  delay(RELAY_PULSE_MS);
  digitalWrite(PIN_SOLENOID, LOW);
  // No feedback sensor for solenoid; just confirm no MCU fault.
  recordTest("Solenoid", PASS, "Pulsed 250 ms");
  Serial.println(F("  Done."));
}

void testFaultLED() {
  Serial.println(F("\n>> TEST: Fault LED (D7)"));
  Serial.println(F("  LED ON for 500 ms..."));
  digitalWrite(PIN_FAULT_LED, HIGH);
  delay(500);
  digitalWrite(PIN_FAULT_LED, LOW);
  recordTest("Fault LED", PASS, "Visual check required");
  Serial.println(F("  LED OFF. Confirm LED flashed."));
}

void testStatusLED() {
  Serial.println(F("\n>> TEST: Status LED (D8)"));
  Serial.println(F("  LED ON for 500 ms..."));
  digitalWrite(PIN_STATUS_LED, HIGH);
  delay(500);
  digitalWrite(PIN_STATUS_LED, LOW);
  recordTest("Status LED", PASS, "Visual check required");
  Serial.println(F("  LED OFF. Confirm LED flashed."));
}

// --- PWM Output ------------------------------------------------------------

void testPumpPWM() {
  Serial.println(F("\n>> TEST: Pump PWM (D9)"));
  Serial.println(F("  Ramping PWM 0->255->0 over 2 s..."));
  for (int duty = 0; duty <= 255; duty += 5) {
    analogWrite(PIN_PUMP_PWM, duty);
    delay(20);
  }
  for (int duty = 255; duty >= 0; duty -= 5) {
    analogWrite(PIN_PUMP_PWM, duty);
    delay(20);
  }
  analogWrite(PIN_PUMP_PWM, 0);
  recordTest("Pump PWM", PASS, "Ramp 0->255->0 complete");
  Serial.println(F("  PWM ramp complete."));
}

// --- Summary ---------------------------------------------------------------

void printSummary() {
  printSeparator();
  Serial.println(F("TEST SUMMARY"));
  printSeparator();

  uint8_t passCount = 0, failCount = 0, warnCount = 0;
  for (uint8_t i = 0; i < g_testCount; i++) {
    printResultLabel(g_tests[i].result);
    Serial.print(F("  "));
    Serial.print(g_tests[i].name);
    if (strlen(g_tests[i].detail) > 0) {
      Serial.print(F(" — "));
      Serial.print(g_tests[i].detail);
    }
    Serial.println();

    switch (g_tests[i].result) {
      case PASS: passCount++; break;
      case FAIL: failCount++; break;
      case WARN: warnCount++; break;
      default:   break;
    }
  }
  printSeparator();
  Serial.print(F("Total: "));
  Serial.print(g_testCount);
  Serial.print(F("  Pass: "));
  Serial.print(passCount);
  Serial.print(F("  Warn: "));
  Serial.print(warnCount);
  Serial.print(F("  Fail: "));
  Serial.println(failCount);

  if (failCount == 0 && warnCount == 0) {
    Serial.println(F(">> All tests PASSED. Hardware ready."));
  } else if (failCount == 0) {
    Serial.println(F(">> Tests passed with WARNINGS. Review above."));
  } else {
    Serial.println(F(">> FAILURES detected. Check wiring before continuing."));
  }
  printSeparator();
}

// ---------------------------------------------------------------------------
// setup() — runs once on power-up / reset
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);  // wait up to 3 s for Serial (USB CDC)

  // Configure outputs
  pinMode(PIN_PUMP_RELAY,  OUTPUT); digitalWrite(PIN_PUMP_RELAY,  LOW);
  pinMode(PIN_SOLENOID,    OUTPUT); digitalWrite(PIN_SOLENOID,    LOW);
  pinMode(PIN_FAULT_LED,   OUTPUT); digitalWrite(PIN_FAULT_LED,   LOW);
  pinMode(PIN_STATUS_LED,  OUTPUT); digitalWrite(PIN_STATUS_LED,  LOW);
  pinMode(PIN_PUMP_PWM,    OUTPUT); analogWrite(PIN_PUMP_PWM,     0);

  // Configure inputs
  pinMode(PIN_ENABLE_SW,   INPUT_PULLUP);
  pinMode(PIN_FLOAT_SW,    INPUT_PULLUP);
  pinMode(PIN_FLOW_SENSOR, INPUT_PULLUP);

  // Flow sensor interrupt (rising edge = one pulse)
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW_SENSOR),
                  flowPulseISR, RISING);

  // Brief startup LED flash to confirm MCU is running
  digitalWrite(PIN_STATUS_LED, HIGH);
  delay(300);
  digitalWrite(PIN_STATUS_LED, LOW);

  printSeparator();
  Serial.println(F("WaterMeth Injection — Arduino Nano Hardware Test"));
  Serial.println(F("Cummins 6CTA8.3   v1.0"));
  printSeparator();
  Serial.println(F("Starting test sequence..."));

  // --- Run all tests ---
  testMAPSensor();
  testCoolantTemp();
  testFluidLevel();
  testTPS();
  testEnableSwitch();
  testFloatSwitch();
  testFaultLED();
  testStatusLED();
  testPumpRelay();
  testSolenoid();
  testPumpPWM();

  printSummary();

  // Signal completion: fast blink status LED
  for (uint8_t i = 0; i < 10; i++) {
    digitalWrite(PIN_STATUS_LED, HIGH); delay(100);
    digitalWrite(PIN_STATUS_LED, LOW);  delay(100);
  }
}

// ---------------------------------------------------------------------------
// loop() — continuous live sensor monitor after test completes
// ---------------------------------------------------------------------------
void loop() {
  // Live readout every 1 second so you can verify sensor values in real time.
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();

    float vMap    = adcToVolts(analogRead(PIN_MAP_SENSOR));
    float vTemp   = adcToVolts(analogRead(PIN_COOLANT_TEMP));
    float vFluid  = adcToVolts(analogRead(PIN_FLUID_LEVEL));
    float vTPS    = adcToVolts(analogRead(PIN_TPS));
    float psi     = mapVoltstoPSI(vMap);
    float degC    = thermistorToCelsius(vTemp);
    float fluidPct = fluidLevelPct(vFluid);
    float tpsPct   = (vTPS / VREF) * 100.0f;

    Serial.print(F("LIVE | Boost: "));
    Serial.print(psi,  1); Serial.print(F(" psi | Coolant: "));
    Serial.print(degC, 1); Serial.print(F(" C | Fluid: "));
    Serial.print(fluidPct, 0); Serial.print(F("% | TPS: "));
    Serial.print(tpsPct,   0); Serial.print(F("% | Flow pulses: "));
    Serial.print(g_flowPulseCount);
    Serial.print(F(" | Enable: "));
    Serial.print(digitalRead(PIN_ENABLE_SW) == LOW ? F("ON") : F("OFF"));
    Serial.println();
  }
}
