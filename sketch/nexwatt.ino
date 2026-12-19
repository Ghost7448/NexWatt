/*
  NexWatt - Smart Room Energy Management and Automation System
  Retrofit room unit, hardware simulation on an ESP32 (Wokwi)

  WHAT THE UNIT IS
    A clip-on retrofit controller for an existing room. It senses whether the
    room is occupied, presses the existing wall light switch with a small servo
    arm, and controls the air conditioner by infrared. It reads the room's power
    at the meter and keeps a running energy figure. Nothing is rewired and no
    electrician is needed to fit it.

  WHAT THIS BUILD CONTAINS
    One air conditioner and one IR transmitter, today. Neither is hard-wired
    into the logic: each air conditioner is a record in a list
    (struct AcUnit, array acUnits[], AC_UNIT_COUNT = 1 in this build) carrying
    its own name, its own IR pin, its own on and off codes and its own settings.
    A second unit later is a second row in that list plus its own emitter, not a
    rewrite of the control logic. The temperature source is built the same way
    (struct TempSource, array tempSources[], TEMP_SOURCE_COUNT = 1).

  WHAT THIS SIMULATION ACTUALLY DOES
    - reads a PIR motion input and a 24 GHz presence input and decides the room
      state: OCCUPIED, EMPTY or UNKNOWN
    - drives a servo that presses an existing wall light switch
    - generates real 38 kHz modulated NEC frames for the air conditioner
    - reads a DS18B20 on 1-Wire
    - processes PZEM-004T style measurements: voltage, current, power, energy
    - tracks a health state for all seven components and one overall state
    - runs an eighteen-scenario test harness at boot and prints setup and verdict
    - prints a twelve-row status panel at boot and on demand (S)
  - prints one JSON line every second, prefixed JSON, for an external dashboard
    (it carries the health of every component as well as the readings)

  WHAT IS SIMULATED, AND WHAT THAT MEANS
    The room's thermal response is a model, not physics: the sketch advances the
    room temperature itself (lumped capacitance) so the control loop can be seen
    closing. The DS18B20 is a real simulated part on the 1-Wire bus and is always
    read and logged; it seeds the model at boot.
    No air conditioner exists in the simulator. The sketch generates the infrared
    frame and logs it. It never claims an AC received it or changed state.
    No wall switch exists in the simulator. The servo arm moves and the sketch
    logs the movement. It never claims the switch position is confirmed.

  HEALTH AND FAULT INJECTION
    Every component is HEALTHY, FAULT, UNKNOWN or UNCONFIRMED. HEALTHY is only
    set when a valid reading arrived in that cycle. The servo and the IR
    transmitter have no feedback here, so they are UNCONFIRMED and never
    HEALTHY: the sketch knows it issued a command, not that it was executed.
    Faults are injected from the serial monitor (F1 PIR, F2 presence, F3 lux,
    F4 temperature, F5 meter, F6 servo, F7 IR, F0 clears), so the failure paths
    are testable without adding hardware.

  UNSUPPORTED MODULES (Wokwi has no part for these; names are preserved)
    MR24HPC1 24 GHz presence radar -> pushbutton "PRESENCE" is a SOFTWARE TEST
      INPUT for the presence flag. Hold it = a person is present.
    BH1750 lux sensor -> potentiometer "BH1750 LUX" is a SOFTWARE TEST INPUT for
      the lux value. It is not a light sensor and does not pretend to be one.
    PZEM-004T energy meter -> potentiometer "PZEM POWER" is a SOFTWARE TEST INPUT
      for measured power. Voltage is a configured value, current is derived.
    These three are test tools, not NexWatt hardware.

  TIMING AND THRESHOLDS
    No occupancy timeout or temperature setpoint has been approved for this
    project. Every value below is a configurable design assumption, kept in one
    block so it can be changed and documented. Nothing here is measured.

  Serial monitor: 115200 baud. Commands: L light, A air conditioner,
  M auto/manual, S status, T rerun the test harness.
  One line per second begins with JSON and is machine-readable; the rest of the
  stream is the human log.

  THE MQTT LINK
    The same JSON line is published over MQTT to the broker below, so the
    dashboard in this repository can read the room from any browser. The
    dashboard publishes commands back on TOPIC_COMMAND; they run through the
    same functions the serial commands use, so automation, the health model and
    the logs behave exactly as they do locally. The JSON line still only
    reports. In Wokwi the network is Wokwi-GUEST and needs no password; on real
    hardware only WIFI_SSID and WIFI_PASS change.
*/

// ------------------------------------------------------------ core compat ---
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
#define NEXWATT_LEDC_V3 1
#endif

#include <OneWire.h>
#include <DallasTemperature.h>
#include <WiFi.h>
#include <PubSubClient.h>

// ------------------------------------------------------------ SIM PIN MAP ---
// Simulation pin map only. The physical GPIO assignment has NOT been confirmed.
// Assumptions: ADC1 pins only (34/35) because ADC2 is unusable while WiFi is on
// (WiFi is not used in this build, but the pins are kept clean for it), no
// strapping pins used for inputs, no pin used twice.
// --------------------------------------------------------------- MQTT link --
// The dashboard must use the same broker and the same two topics. They are
// editable on its Settings -> System page, and these strings are the default.
const char    *WIFI_SSID      = "Wokwi-GUEST";   // Wokwi's virtual network
const char    *WIFI_PASS      = "";              // Wokwi-GUEST takes no password
const char    *MQTT_HOST      = "broker.hivemq.com";
const uint16_t MQTT_PORT      = 1883;
const char    *TOPIC_TELEMETRY = "nexwatt/302217/telemetry";
const char    *TOPIC_COMMAND   = "nexwatt/302217/command";
const char    *TOPIC_STATUS    = "nexwatt/302217/status";
const char    *MQTT_CLIENT_ID  = "nexwatt-302217-esp32";

WiFiClient   netClient;
PubSubClient mqtt(netClient);

unsigned long lastWifiTryMs = 0;
unsigned long lastMqttTryMs = 0;
bool          wifiStarted   = false;
bool          mqttAnnounced = false;

void mqttPublish(const String &body);
void mqttTick(unsigned long now);

const int PIN_PIR          = 27;  // PIR OUT, digital in
const int PIN_PRESENCE     = 32;  // MR24HPC1 test input, button, INPUT_PULLUP
const int PIN_FAULT        = 33;  // sensor-fault test input, button, INPUT_PULLUP
const int PIN_LUX          = 34;  // BH1750 lux test input, ADC1_CH6
const int PIN_POWER        = 35;  // PZEM power test input, ADC1_CH7
const int PIN_DS18B20      = 26;  // 1-Wire data, 4.7k pull-up to 3V3
const int PIN_SERVO        = 13;  // servo PWM, 50 Hz
const int PIN_IR           = 4;   // IR output, 38 kHz modulated
const int PIN_STATUS_LED   = 2;   // on-board LED of the devkit

// ---------------------------------------------------- configurable timing ---
// Design assumptions, not approved values. Change here, nowhere else.
const unsigned long TIME_SCALE          = 60;    // 1 real second = 1 design minute
const unsigned long EMPTY_CONFIRM_MS    = 120UL * 1000UL / TIME_SCALE;  // 120 s
const unsigned long AC_EMPTY_DELAY_MS   = 600UL * 1000UL / TIME_SCALE;  // 10 min
const unsigned long TEMP_SAMPLE_MS      = 60UL * 1000UL / TIME_SCALE;   // 1 / min
const unsigned long TEMP_LOG_MS         = 300UL * 1000UL / TIME_SCALE;  // 5 min
const unsigned long AC_REPEAT_GUARD_MS  = 300UL * 1000UL / TIME_SCALE;  // 5 min
const unsigned long RESPONSE_MS         = 90000UL / TIME_SCALE;         // 90 s
const unsigned long REPORT_MS           = 5000UL;                       // real time
const unsigned long PIR_WARMUP_MS       = 3000UL;                       // real time
const unsigned long SERVO_HOLD_MS       = 700UL;                        // real time

// ------------------------------------------------ configurable setpoints ----
// Not approved. The temperature band the control works inside.
const float SETPOINT_C   = 24.0;   // design assumption
const float BAND_C       = 0.75;   // half width, design assumption
const float RESPONSE_EPS_C = 0.05;

// ------------------------------------------------------ model assumptions ---
const float C_EFF_J_PER_C = 900000.0;   // effective room thermal mass
const float Q_OCCUPIED_W  = 2300.0;     // people + equipment + solar gain
const float Q_VACANT_W    = 400.0;      // equipment standby
const float AC_COOL_W     = 1500.0;     // heat removed by the unit

// ------------------------------------------------------------- energy -------
const float NOMINAL_V         = 230.0;  // configured, not measured
const int   METER_FULL_WATTS  = 3000;   // test input full scale
const int   METER_UNAVAILABLE = 3900;   // test input at rail = module unavailable
const int   LUX_FULL          = 1000;   // test input full scale, lux
const int   LUX_BRIGHT        = 300;    // daylight threshold, design assumption

// ------------------------------------------------------------- servo -------
const int SERVO_REST_DEG  = 20;
const int SERVO_PRESS_DEG = 95;

// ---------------------------------------------------------------- IR -------
// The remote modelled here sends one power-toggle frame, so the same NEC code
// turns the unit on and off. A unit whose own remote has separate ON and OFF
// codes replaces these two values; nothing else in the logic changes.
const unsigned long IR_ON_FRAME  = 0x20DF10EFUL;
const unsigned long IR_OFF_FRAME = 0x20DF10EFUL;

// --------------------------------------------------------------- state -----
enum OccState { OCC_OCCUPIED, OCC_EMPTY, OCC_UNKNOWN };
enum Mode     { MODE_AUTO, MODE_MANUAL };

OccState occ = OCC_UNKNOWN;
Mode     mode = MODE_AUTO;

bool lightOn = false;
// ---- air conditioner units -------------------------------------------------
// The MVP is one room with one unit, so exactly one row is instantiated here.
// Each row carries its own identity, its own infrared output, its own channel
// and its own codes, so a second unit is a second row plus its own emitter, not
// a rewrite of the control logic.
const int AC_UNIT_COUNT = 1;
struct AcUnit {
  const char   *name;
  int           irPin;
  int           pwmChannel;
  unsigned long onFrame;
  unsigned long offFrame;
  bool          commandedOn;
  bool          awaitingAnswer;
  bool          answered;
  unsigned long lastCmdMs;
  unsigned long onSinceMs;
  unsigned long cmdMs;
  float         tempAtCmd;
  int           framesSent;
  unsigned long lastFrameMs;
};
AcUnit acUnits[AC_UNIT_COUNT] = {
  { "AC-1", PIN_IR, 1, IR_ON_FRAME, IR_OFF_FRAME, false, false, false, 0, 0, 0, 0.0, 0, 0 }
};

// True if any unit in the list is currently commanded on. The decision logic and
// the room model ask this instead of reading one fixed unit, so a second unit
// added to the list is picked up without touching the logic.
bool anyAcOn() {
  for (int i = 0; i < AC_UNIT_COUNT; i++) if (acUnits[i].commandedOn) return true;
  return false;
}

// ---- temperature sources ---------------------------------------------------
// One room, one sensor today. The record keeps the 1-Wire index and the last
// good reading per source, so a second sensor is another row.
const int TEMP_SOURCE_COUNT = 1;
struct TempSource {
  const char   *name;
  int           oneWireIndex;
  float         lastC;
  bool          valid;
  unsigned long lastReadMs;
};
TempSource tempSources[TEMP_SOURCE_COUNT] = {
  { "DS18B20-1", 0, 24.0, true, 0 }
};

// automatic test counters, shown on the status panel
int testsRun = 0, testsPassed = 0;

// servo and infrared status, shown on the status panel
unsigned long lastServoMs = 0;
int           lastServoDeg = SERVO_REST_DEG;
unsigned long lastIrMs = 0;
unsigned long lastIrFrame = 0;

bool pirValid = true, presenceValid = true, tempValid = true, meterOk = true;
bool pirMotion = false, presencePresent = false;
float luxValue = 0.0;
bool roomBright = false;

float roomTempC   = 24.2;   // the value the control acts on
float sensorTempC = 24.0;   // the DS18B20 reading
float trendC      = 0.0;    // change over the trend window

double kwhTotal = 0.0;
float  volts = NOMINAL_V, amps = 0.0;
int    watts = 0;

unsigned long emptySinceMs = 0;
unsigned long lastMotionMs = 0;
unsigned long lastTempMs = 0, lastTempLogMs = 0, lastReportMs = 0, lastKwhMs = 0;
unsigned long lastJsonMs = 0;      // cadence of the JSON line
unsigned long bootMs = 0;
unsigned long lastDecideMs = 0;
unsigned long acEmptySinceMs = 0;
unsigned long lastUnknownLogMs = 0, lastTempFaultMs = 0;
int servoPresses = 0, irFrames = 0;

// test seams, used only by the harness; NAN / negative means "read the input"
float tempOverrideC = NAN;
float luxOverride   = -1.0;
float powerOverride = -1.0;
int   presenceForce = -1;   // -1 = read the button, 1 = present, 0 = absent
int   faultForce    = -1;   // -1 = read the button, 1 = sensor fault

// trend ring buffer, one sample per design minute, 10-sample window
const int TREND_SAMPLES = 10;
float trendHist[TREND_SAMPLES];
int trendCount = 0, trendIdx = 0;

// ------------------------------------------------------- health model ------
// Every component carries a state. HEALTHY is only ever set when a valid reading
// actually arrived in this cycle: nothing is healthy by default, and nothing is
// healthy just because no fault was seen. Servo and IR are outputs with no
// feedback in this build, so they can never be HEALTHY. They stay UNCONFIRMED,
// which says the command was issued and the execution was not observed.
enum HealthState { HS_HEALTHY, HS_FAULT, HS_UNKNOWN, HS_UNCONFIRMED };
enum HealthCat   { HC_NONE, HC_SENSOR_FAULT, HC_INVALID_READING, HC_COMM_FAULT, HC_UNCONFIRMED };

const int C_PIR = 0, C_MMWAVE = 1, C_LUX = 2, C_TEMP = 3, C_METER = 4, C_SERVO = 5, C_IR = 6;
const int COMP_COUNT = 7;

struct CompHealth {
  const char *name;
  HealthState state;
  HealthCat   cat;
  const char *code;
  const char *msg;
};

CompHealth comps[COMP_COUNT] = {
  { "PIR",            HS_UNKNOWN,     HC_NONE,            "", "" },
  { "mmWave",         HS_UNKNOWN,     HC_NONE,            "", "" },
  { "BH1750 lux",     HS_UNKNOWN,     HC_NONE,            "", "" },
  { "DS18B20",        HS_UNKNOWN,     HC_NONE,            "", "" },
  { "PZEM meter",     HS_UNKNOWN,     HC_NONE,            "", "" },
  { "Servo",          HS_UNCONFIRMED, HC_UNCONFIRMED, "SERVO_UNCONFIRMED", "command issued, position not read" },
  { "IR transmitter", HS_UNCONFIRMED, HC_UNCONFIRMED, "IR_UNCONFIRMED",    "frame generated, reception not confirmed" }
};

const char *compKey[COMP_COUNT] = { "pir", "mmwave", "lux", "temp", "meter", "servo", "ir" };

// Injected faults, from the serial monitor only: F1..F7 set one, F0 clears all.
// No extra part and no extra pin, so the feature stays testable inside the MVP.
bool injFault[COMP_COUNT] = { false, false, false, false, false, false, false };

bool luxValid = true;                 // a valid lux reading arrived this cycle
unsigned long lastLuxFaultMs = 0;

void panelRow(const char *k, const String &v);   // defined with the status panel

OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);

// --------------------------------------------------------------- helpers ---
void stamp() {
  unsigned long ms = millis();
  unsigned long s = ms / 1000UL, m = s / 60UL, h = m / 60UL;
  char buf[16];
  snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu.%03lu", h, m % 60UL, s % 60UL, ms % 1000UL);
  Serial.print("[");
  Serial.print(buf);
  Serial.print("] ");
}

void logLine(const char *tag, const String &msg) {
  stamp(); Serial.print(tag); Serial.print(" "); Serial.println(msg);
}

String f2(float v) {
  char b[12];
  snprintf(b, sizeof(b), "%.2f", v);
  return String(b);
}

const char *occName(OccState s) {
  if (s == OCC_OCCUPIED) return "OCCUPIED";
  if (s == OCC_EMPTY) return "EMPTY";
  return "UNKNOWN";
}

void pwmAttach(int pin, unsigned long freq, int bits, int ch) {
#ifdef NEXWATT_LEDC_V3
  (void)ch;
  ledcAttach(pin, freq, bits);
#else
  ledcSetup(ch, freq, bits);
  ledcAttachPin(pin, ch);
#endif
}

void pwmWrite(int pin, unsigned int duty, int ch) {
#ifdef NEXWATT_LEDC_V3
  (void)ch;
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

const int CH_SERVO = 0;
const int CH_IR    = 1;

// ------------------------------------------------------- B. OCCUPANCY ------
// PIR motion input. A read failure is reported as invalid, never as "no motion".
bool readPIR() {
  if (injFault[C_PIR]) { pirValid = false; pirMotion = false; return false; }
  int v = digitalRead(PIN_PIR);
  if (v != LOW && v != HIGH) { pirValid = false; return false; }
  pirValid = true;
  pirMotion = (v == HIGH);
  if (pirMotion) lastMotionMs = millis();
  return pirMotion;
}

// Sensor-fault test input. Held down, the presence input is treated as
// unavailable, so the room state falls back to UNKNOWN instead of EMPTY.
// A test that forces the flag keeps control of it until the next reset.
void readFaultInput() {
  if (faultForce >= 0) return;
  faultForce = (digitalRead(PIN_FAULT) == LOW) ? 1 : -1;   // INPUT_PULLUP, active LOW
}

// MR24HPC1 presence input. The real module reports presence over UART; the
// simulator has no such part, so a labelled test input supplies the flag.
bool readPresence() {
  if (faultForce == 1 || injFault[C_MMWAVE]) {   // Test 9, or an injected fault
    presenceValid = false;
    presencePresent = false;
    return false;
  }
  if (presenceForce >= 0) {
    presenceValid = true;
    presencePresent = (presenceForce == 1);
    return presencePresent;
  }
  presenceValid = true;
  presencePresent = (digitalRead(PIN_PRESENCE) == LOW);   // INPUT_PULLUP, active LOW
  return presencePresent;
}

// The occupancy decision. Positive evidence always wins; absence needs both
// inputs valid, and it needs to be confirmed over a configurable window.
OccState determineRoomOccupancy(unsigned long now) {
  bool motionEvidence   = pirValid && pirMotion;
  bool presenceEvidence = presenceValid && presencePresent;

  if (motionEvidence || presenceEvidence) {
    emptySinceMs = 0;
    return OCC_OCCUPIED;
  }
  // No positive evidence. Emptiness can only be claimed if both inputs are usable.
  if (!pirValid || !presenceValid) return OCC_UNKNOWN;

  if (emptySinceMs == 0) {
    emptySinceMs = now;
    logLine("OCCUPANCY", "no motion and no presence: confirmation window started (" +
                         String(EMPTY_CONFIRM_MS * TIME_SCALE / 1000UL) + " s design)");
    return OCC_OCCUPIED;      // held as occupied until the window expires
  }
  if (now - emptySinceMs >= EMPTY_CONFIRM_MS) return OCC_EMPTY;
  return OCC_OCCUPIED;
}

// ---------------------------------------------------- C. ENVIRONMENT --------
void readTemperature() {
  for (int i = 0; i < TEMP_SOURCE_COUNT; i++) {
    TempSource &src = tempSources[i];
    float t;
    if (i == 0 && !isnan(tempOverrideC)) {
      t = tempOverrideC;                       // test seam, harness only
    } else {
      ds18b20.requestTemperatures();
      t = ds18b20.getTempCByIndex(src.oneWireIndex);
    }
    if (injFault[C_TEMP]) t = 85.0f;   // the DS18B20 power-on value, out of range on purpose
    if (t == DEVICE_DISCONNECTED_C || t < -20.0 || t > 80.0) {
      src.valid = false;                       // keep the last good value, flag it
      continue;
    }
    src.valid = true;
    src.lastC = t;
    src.lastReadMs = millis();
  }
  tempValid = tempSources[0].valid;
  sensorTempC = tempSources[0].lastC;
}

// BH1750 reads lux over I2C. No BH1750 part exists in the simulator, so the
// labelled test input supplies a 0..LUX_FULL value on an ADC pin.
void readLightIntensity() {
  if (injFault[C_LUX]) {
    // An out-of-range reading is flagged, never used: -50 lx is not a dark room.
    luxValue = -50.0;
    luxValid = false;
    roomBright = false;
    return;
  }
  int adc = analogRead(PIN_LUX);
  if (luxOverride >= 0) {
    luxValue = luxOverride;
  } else {
    luxValue = (float)adc * (float)LUX_FULL / 4095.0;
  }
  luxValid = (luxValue >= 0.0 && luxValue <= 65535.0);
  roomBright = luxValid && (luxValue >= (float)LUX_BRIGHT);
}

void pushTrendSample(float t) {
  trendHist[trendIdx] = t;
  trendIdx = (trendIdx + 1) % TREND_SAMPLES;
  if (trendCount < TREND_SAMPLES) trendCount++;
  if (trendCount >= 2) {
    int oldest = (trendIdx - trendCount + TREND_SAMPLES) % TREND_SAMPLES;
    trendC = t - trendHist[oldest];
  }
}

void advanceRoomModel(unsigned long dtDesignSeconds) {
  float q = (occ == OCC_OCCUPIED) ? Q_OCCUPIED_W : Q_VACANT_W;
  if (anyAcOn()) {
    float f = (roomTempC - SETPOINT_C) / 4.0f;
    if (f < 0) f = 0; if (f > 1) f = 1;
    q -= AC_COOL_W * f;
  }
  roomTempC += q * (float)dtDesignSeconds / C_EFF_J_PER_C;
}

// ------------------------------------------------------ D. LIGHTING --------
void servoBegin() { pwmAttach(PIN_SERVO, 50, 16, CH_SERVO); }

void servoWrite(int deg) {
  int duty = (int)((0.5 + (2.0 * deg) / 180.0) / 20.0 * 65535.0);
  pwmWrite(PIN_SERVO, duty, CH_SERVO);
}

// One press: arm to the press angle, hold, return to rest.
// The wall switch has no feedback in this build, so the position is not claimed.
void pressSwitch() {
  logLine("SERVO", "arm to " + String(SERVO_PRESS_DEG) + " deg, pressing the existing switch");
  servoWrite(SERVO_PRESS_DEG);
  lastServoDeg = SERVO_PRESS_DEG;
  lastServoMs = millis();
  delay(SERVO_HOLD_MS);
  servoWrite(SERVO_REST_DEG);
  lastServoDeg = SERVO_REST_DEG;
  lastServoMs = millis();
  servoPresses++;
  logLine("SERVO", "arm back to rest, switch position NOT independently confirmed");
}

void controlLighting(bool on, const char *why) {
  if (lightOn == on) return;
  if (injFault[C_SERVO]) {
    // The command cannot be delivered. The light state is left unchanged and the
    // sketch does not claim the switch moved.
    logLine("FAULT", String("servo fault: light ") + (on ? "ON" : "OFF") +
                     " command NOT delivered (" + why + ")");
    return;
  }
  pressSwitch();
  lightOn = on;
  logLine("LIGHT", String(on ? "ON" : "OFF") + " commanded (" + why + ")");
}

// ------------------------------------------------- E. AIR CONDITIONER ------
void irBegin() {
  for (int i = 0; i < AC_UNIT_COUNT; i++) {
    pwmAttach(acUnits[i].irPin, 38000, 8, acUnits[i].pwmChannel);
    pwmWrite(acUnits[i].irPin, 0, acUnits[i].pwmChannel);
  }
}

void irMark(AcUnit &u, unsigned int us) {
  pwmWrite(u.irPin, 128, u.pwmChannel);
  delayMicroseconds(us);
  pwmWrite(u.irPin, 0, u.pwmChannel);
}
void irSpace(unsigned int us) { delayMicroseconds(us); }

// A real NEC frame: 9 ms lead mark, 4.5 ms space, 32 bits, stop bit.
void sendAcFrame(AcUnit &u, bool on) {
  unsigned long frame = on ? u.onFrame : u.offFrame;
  logLine("IR", String(u.name) + ": generating NEC frame 0x" + String(frame, HEX) +
                (on ? " (ON)" : " (OFF)") + ", 38 kHz carrier");
  irMark(u, 9000); irSpace(4500);
  for (int i = 31; i >= 0; i--) {
    irMark(u, 560);
    if ((frame >> i) & 1UL) irSpace(1690); else irSpace(560);
  }
  irMark(u, 560);
  u.framesSent++;
  u.lastFrameMs = millis();
  lastIrMs = millis();
  lastIrFrame = frame;
  irFrames++;
  logLine("IR", String(u.name) + ": frame complete, " + String(u.framesSent) +
                " frame(s) generated. This is signal generation only: no receiver exists here");
}

// unit 0 is the only unit in this MVP; the index is what makes it expandable.
void controlAirConditioner(int unit, bool on, const char *why) {
  if (unit < 0 || unit >= AC_UNIT_COUNT) return;
  AcUnit &u = acUnits[unit];
  if (u.commandedOn == on) return;
  if (u.lastCmdMs != 0 && millis() - u.lastCmdMs < AC_REPEAT_GUARD_MS) {
    logLine("AC", String(u.name) + ": command held by the configurable repeat guard");
    return;
  }
  if (injFault[C_IR]) {
    logLine("FAULT", String(u.name) + ": IR fault, " + (on ? "ON" : "OFF") +
                     " frame NOT generated, commanded state unchanged (" + why + ")");
    return;
  }
  sendAcFrame(u, on);
  u.commandedOn = on;
  u.lastCmdMs = millis();
  if (on) {
    u.onSinceMs = millis(); u.cmdMs = millis();
    u.awaitingAnswer = true; u.answered = false; u.tempAtCmd = roomTempC;
  } else {
    u.awaitingAnswer = false;
  }
  logLine("AC", String(u.name) + String(on ? " ON" : " OFF") + " commanded (" + why +
                "). Infrared has no return path, so the unit state is UNCONFIRMED");
}

// ------------------------------------------------------- F. ENERGY ---------
// PZEM-004T processing. The module reports voltage, current, power and energy.
// The simulator has no mains source and no PZEM part, so power comes from the
// labelled test input, voltage is a configured value, current is derived from
// the two, and energy is integrated from power over design time.
void readEnergyData() {
  if (injFault[C_METER]) {          // no response from the meter: nothing is invented
    meterOk = false; watts = 0; volts = NOMINAL_V; amps = 0.0; lastKwhMs = millis();
    return;
  }
  int adc = (powerOverride >= 0) ? -1 : analogRead(PIN_POWER);
  if (powerOverride >= 0) {
    watts = (int)powerOverride;
    meterOk = true;
  } else if (adc >= METER_UNAVAILABLE) {
    meterOk = false;              // module unavailable, no reading invented
    watts = 0;
  } else {
    meterOk = true;
    watts = (int)((long)adc * METER_FULL_WATTS / 4095L);
  }
  volts = NOMINAL_V;
  amps = meterOk ? (float)watts / volts : 0.0;

  unsigned long now = millis();
  if (meterOk && lastKwhMs != 0) {
    double dtHoursDesign = (double)(now - lastKwhMs) * (double)TIME_SCALE / 3600000.0;
    kwhTotal += (double)watts * dtHoursDesign / 1000.0;
  }
  lastKwhMs = now;
}

void energyReport() {
  readEnergyData();
  if (!meterOk) {
    logLine("METER", "measurement unavailable, no voltage/current/power reported");
    return;
  }
  logLine("METER", "volts=" + f2(volts) + "V (configured in the simulation) current=" +
                   f2(amps) + "A power=" + String(watts) + "W energy=" +
                   String(kwhTotal, 4) + "kWh");
}

// ------------------------------------------------------- automation --------
void tempControl(unsigned long now) {
  if (!tempValid) {
    if (lastTempFaultMs == 0 || now - lastTempFaultMs >= 5000UL) {
      lastTempFaultMs = now;
      logLine("FAULT", "temperature unavailable, cooling decision held at its last state");
    }
    return;
  }
  lastTempFaultMs = 0;
  float hi = SETPOINT_C + BAND_C;
  float lo = SETPOINT_C - BAND_C;

  for (int i = 0; i < AC_UNIT_COUNT; i++) {
    if (roomTempC >= hi && !acUnits[i].commandedOn) {
      controlAirConditioner(i, true, "occupied and above the band");
    } else if (roomTempC <= lo && acUnits[i].commandedOn) {
      controlAirConditioner(i, false, "occupied and at the bottom of the band");
    } else if (roomTempC > lo && roomTempC < hi && !acUnits[i].commandedOn) {
      if (lastDecideMs == 0 || now - lastDecideMs >= 30000UL) {
        lastDecideMs = now;
        logLine("DECIDE", "inside the band, no action (T=" + f2(roomTempC) + "C)");
      }
    }
  }
}

void automation(unsigned long now) {
  if (mode != MODE_AUTO) return;

  if (occ == OCC_UNKNOWN) {
    // Fail safe: a missing input is not an absence. Nothing is switched off.
    // Logged on a slow cadence so a held fault cannot flood the monitor.
    if (lastUnknownLogMs == 0 || now - lastUnknownLogMs >= 5000UL) {
      lastUnknownLogMs = now;
      logLine("AUTO", "room state UNKNOWN: automatic occupancy control suspended, nothing switched");
    }
    return;
  }
  lastUnknownLogMs = 0;

  if (occ == OCC_OCCUPIED) {
    acEmptySinceMs = 0;
    if (!luxValid) {
      // No usable lux reading: the daylight decision is held, not guessed.
      if (lastLuxFaultMs == 0 || now - lastLuxFaultMs >= 5000UL) {
        lastLuxFaultMs = now;
        logLine("FAULT", "lux unavailable: daylight decision held, lighting left as it is");
      }
    } else if (!roomBright && !lightOn) {
      controlLighting(true, "occupied and dark");
    } else if (roomBright && lightOn) {
      controlLighting(false, "daylight is enough");
    }
    tempControl(now);
    return;
  }

  // EMPTY, confirmed. Lighting goes off at once.
  if (lightOn) controlLighting(false, "room confirmed empty");

  // The air conditioner is not switched off the instant the room empties: it is
  // held for a configurable delay, because an empty-room shutdown is a policy
  // choice, not a fact about the room.
  if (anyAcOn()) {
    if (acEmptySinceMs == 0) {
      acEmptySinceMs = now;
      logLine("AC", "room empty, cooling held for " +
                    String(AC_EMPTY_DELAY_MS * TIME_SCALE / 60000UL) + " design min before shutdown");
    } else if (now - acEmptySinceMs >= AC_EMPTY_DELAY_MS) {
      for (int i = 0; i < AC_UNIT_COUNT; i++) {
        if (acUnits[i].commandedOn) controlAirConditioner(i, false, "empty-room delay expired");
      }
      acEmptySinceMs = 0;
    }
  }
}

// The response check: a commanded ON that never shows up in the temperature is
// reported as unanswered. It does not retry, because IR gives no acknowledgement.
void responseCheck(unsigned long now) {
  for (int i = 0; i < AC_UNIT_COUNT; i++) {
    AcUnit &u = acUnits[i];
    if (!u.awaitingAnswer || u.answered) continue;
    if (u.cmdMs == 0) { u.cmdMs = now; continue; }
    if (now - u.cmdMs < RESPONSE_MS) continue;
    bool answered = (roomTempC <= u.tempAtCmd - RESPONSE_EPS_C) || (trendC < 0.0);
    u.answered = true;
    if (!answered) {
      logLine("RESPONSE", String(u.name) + ": commanded ON, no fall in temperature within " +
                          String(RESPONSE_MS * TIME_SCALE / 1000UL) +
                          " s design: treated as not answered");
    }
  }
}

// ------------------------------------------------------ health -------------
const char *healthName(int st) {   // int, not the enum: keeps the Arduino auto-prototypes valid
  switch (st) {
    case HS_HEALTHY: return "HEALTHY";
    case HS_FAULT: return "FAULT";
    case HS_UNCONFIRMED: return "UNCONFIRMED";
    default: return "UNKNOWN";
  }
}

const char *catName(int c) {
  switch (c) {
    case HC_SENSOR_FAULT: return "SENSOR_FAULT";
    case HC_INVALID_READING: return "INVALID_READING";
    case HC_COMM_FAULT: return "COMM_FAULT";
    case HC_UNCONFIRMED: return "UNCONFIRMED";
    default: return "";
  }
}

void setH(int i, int st, int cat, const char *code, const char *msg) {
  comps[i].state = (HealthState)st; comps[i].cat = (HealthCat)cat;
  comps[i].code = code; comps[i].msg = msg;
}

// Recomputed every cycle from what actually arrived, never from what was asked.
void updateHealth() {
  if (!pirValid)       setH(C_PIR, HS_FAULT, HC_SENSOR_FAULT, "PIR_NO_READING", "no valid PIR reading this cycle");
  else                 setH(C_PIR, HS_HEALTHY, HC_NONE, "", "");

  if (!presenceValid)  setH(C_MMWAVE, HS_FAULT, HC_SENSOR_FAULT, "MMWAVE_NO_READING", "no valid presence reading this cycle");
  else                 setH(C_MMWAVE, HS_HEALTHY, HC_NONE, "", "");

  if (injFault[C_LUX]) setH(C_LUX, HS_FAULT, HC_INVALID_READING, "LUX_OUT_OF_RANGE", "reading outside 0..65535 lx, not used");
  else if (!luxValid)  setH(C_LUX, HS_FAULT, HC_SENSOR_FAULT, "LUX_NO_READING", "no valid lux reading this cycle");
  else                 setH(C_LUX, HS_HEALTHY, HC_NONE, "", "");

  if (injFault[C_TEMP]) setH(C_TEMP, HS_FAULT, HC_INVALID_READING, "TEMP_OUT_OF_RANGE", "reading outside -20..80 C, not used");
  else if (!tempValid)  setH(C_TEMP, HS_FAULT, HC_SENSOR_FAULT, "TEMP_NO_READING", "no valid temperature reading this cycle");
  else                  setH(C_TEMP, HS_HEALTHY, HC_NONE, "", "");

  if (!meterOk)        setH(C_METER, HS_FAULT, HC_COMM_FAULT, "METER_NO_RESPONSE", "no response from the meter, nothing reported");
  else                 setH(C_METER, HS_HEALTHY, HC_NONE, "", "");

  if (injFault[C_SERVO]) setH(C_SERVO, HS_FAULT, HC_COMM_FAULT, "SERVO_NO_MOVEMENT", "lighting command not delivered");
  else                   setH(C_SERVO, HS_UNCONFIRMED, HC_UNCONFIRMED, "SERVO_UNCONFIRMED", "command issued, position not read");

  if (injFault[C_IR])  setH(C_IR, HS_FAULT, HC_COMM_FAULT, "IR_NO_FRAME", "air conditioner command not sent");
  else                 setH(C_IR, HS_UNCONFIRMED, HC_UNCONFIRMED, "IR_UNCONFIRMED", "frame generated, reception not confirmed");
}

// OK, DEGRADED or UNKNOWN for the whole unit. Servo and IR are UNCONFIRMED by
// design, so they never degrade a working system on their own; they do degrade
// it when a fault is injected, because then the command really did not go out.
const char *systemHealth() {
  bool unknown = false;
  for (int i = 0; i < COMP_COUNT; i++) {
    if (comps[i].state == HS_FAULT) return "DEGRADED";
    if (comps[i].state == HS_UNKNOWN) unknown = true;
  }
  return unknown ? "UNKNOWN" : "OK";
}

// One line naming the component and the reason.
String healthSummary() {
  for (int i = 0; i < COMP_COUNT; i++) {
    if (comps[i].state == HS_FAULT || comps[i].state == HS_UNKNOWN) {
      return String(comps[i].name) + " " + healthName(comps[i].state) + " (" +
             catName(comps[i].cat) + " " + String(comps[i].code) + ": " +
             String(comps[i].msg) + ")";
    }
  }
  return "no component fault; servo and IR unconfirmed by design";
}

String compJson(int i) {
  String s = "{\"name\":\"" + String(comps[i].name) + "\"";
  s += ",\"state\":\"" + String(healthName(comps[i].state)) + "\"";
  s += ",\"category\":\"" + String(catName(comps[i].cat)) + "\"";
  s += ",\"code\":\"" + String(comps[i].code) + "\"";
  s += ",\"message\":\"" + String(comps[i].msg) + "\"}";
  return s;
}

void printHealthBlock() {
  Serial.println("========== SYSTEM HEALTH ==========");
  for (int i = 0; i < COMP_COUNT; i++) {
    String v = String(healthName(comps[i].state));
    if (comps[i].state != HS_HEALTHY) {
      v += "  (" + String(catName(comps[i].cat)) + " " + String(comps[i].code) + ": " +
           String(comps[i].msg) + ")";
    }
    panelRow(comps[i].name, v);
  }
  panelRow("OVERALL", String(systemHealth()) + "  (" + healthSummary() + ")");
  Serial.println("===================================");
}

// Read every input once, so the health state printed right after a command is
// the state that the next cycle will actually see.
void refreshReadings() {
  readPIR(); readPresence(); readLightIntensity(); readTemperature(); readEnergyData();
}

void injectFault(int comp) {
  if (comp < 0 || comp >= COMP_COUNT) return;
  injFault[comp] = true;
  refreshReadings();
  updateHealth();
  logLine("FAULT", String("injected ") + comps[comp].name + " fault (" +
                    catName(comps[comp].cat) + " " + String(comps[comp].code) +
                    "). Serial command only: no hardware is involved");
  logLine("FAULT", String("system health is now ") + systemHealth() + " :: " + healthSummary());
}

void clearFaults() {
  for (int i = 0; i < COMP_COUNT; i++) injFault[i] = false;
}

// ------------------------------------------------------- MQTT commands ------
// A command is one small JSON document, the shape the dashboard publishes:
//   {"device":"light","action":"on"}   {"device":"ac","action":"off"}
//   {"device":"mode","action":"auto"}
// Only these three keys are read, and only these values are acted on.
String jsonField(const String &s, const char *key) {
  String k = String("\"") + key + "\"";
  int i = s.indexOf(k);
  if (i < 0) return "";
  int c = s.indexOf(':', i + (int)k.length());
  if (c < 0) return "";
  int q1 = s.indexOf('"', c + 1);
  if (q1 < 0) return "";
  int q2 = s.indexOf('"', q1 + 1);
  if (q2 < 0) return "";
  return s.substring(q1 + 1, q2);
}

void onMqttMessage(char *topic, byte *payload, unsigned int len) {
  String body;
  body.reserve(len + 1);
  for (unsigned int i = 0; i < len; i++) body += (char)payload[i];

  String device = jsonField(body, "device");
  String action = jsonField(body, "action");
  device.toLowerCase();
  action.toLowerCase();

  if (device == "light") {
    bool want = (action == "on");
    if (lightOn == want) {
      logLine("MQTT", String("light already ") + (want ? "ON" : "OFF"));
    } else {
      logLine("MQTT", String("light command from the dashboard: ") + (want ? "ON" : "OFF"));
      controlLighting(want, "mqtt");
    }
  } else if (device == "ac") {
    bool want = (action == "on");
    if (acUnits[0].commandedOn == want) {
      logLine("MQTT", String("air conditioner already ") + (want ? "ON" : "OFF"));
    } else {
      logLine("MQTT", String("air conditioner command from the dashboard: ") + (want ? "ON" : "OFF"));
      controlAirConditioner(0, want, "mqtt");
    }
  } else if (device == "mode") {
    Mode next = (action == "auto") ? MODE_AUTO : MODE_MANUAL;
    if (mode == next) {
      logLine("MQTT", String("mode already ") + (next == MODE_AUTO ? "AUTO" : "MANUAL"));
    } else {
      mode = next;
      logLine("MQTT", String("mode is now ") + (mode == MODE_AUTO ? "AUTO" : "MANUAL") +
                        (mode == MODE_MANUAL ? ": automatic control suspended" : ": automatic control resumed"));
    }
  } else {
    logLine("MQTT", String("unknown command: ") + body);
  }

  // Publish the new state at once so the dashboard confirms in the same second
  // rather than waiting for the next scheduled line.
  printJsonLine(millis());
}

// ---------------------------------------------------------- link keep-alive --
void mqttPublish(const String &body) {
  if (!mqtt.connected()) return;
  if (!mqtt.publish(TOPIC_TELEMETRY, body.c_str())) {
    logLine("MQTT", "publish failed: buffer or link");
  }
}

void mqttTick(unsigned long now) {
  if (WiFi.status() != WL_CONNECTED) {
    if (mqtt.connected()) mqtt.disconnect();
    if (now - lastWifiTryMs >= 5000UL) {
      lastWifiTryMs = now;
      if (!wifiStarted) {
        WiFi.mode(WIFI_STA);
        WiFi.begin(WIFI_SSID, WIFI_PASS, 6);
        wifiStarted = true;
        logLine("WIFI", String("connecting to ") + WIFI_SSID);
      } else {
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASS, 6);
        logLine("WIFI", "retrying the network");
      }
    }
    return;
  }

  if (mqtt.connected()) {
    mqtt.loop();
    return;
  }

  mqttAnnounced = false;
  if (now - lastMqttTryMs < 3000UL) return;
  lastMqttTryMs = now;

  mqtt.setBufferSize(1400);
  netClient.setTimeout(8000);
  IPAddress brokerIp;
  bool resolved = WiFi.hostByName(MQTT_HOST, brokerIp);
  logLine("MQTT", String("wifi=") + String(WiFi.status()) + " ip=" + WiFi.localIP().toString() + " dns=" + (resolved ? brokerIp.toString() : String("FAILED")) + " heap=" + String(ESP.getFreeHeap()));
  if (!resolved) return;
  mqtt.setServer(brokerIp, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  // Wokwi gives every simulation the same default WiFi MAC (24:0a:c4:00:01:10),
  // so an id derived from it is identical in every run and two simulations would
  // keep disconnecting each other. A random id per boot is unique to this run.
  static String clientId = String(MQTT_CLIENT_ID) + "-" + String((uint32_t)esp_random(), HEX);
  if (mqtt.connect(clientId.c_str())) {
    mqtt.publish(TOPIC_STATUS, "online", true);
    mqtt.subscribe(TOPIC_COMMAND, 0);
    logLine("MQTT", String("ip ") + WiFi.localIP().toString() + " -> connected to " + MQTT_HOST + ", publishing on " + TOPIC_TELEMETRY);
    logLine("MQTT", String("listening on ") + TOPIC_COMMAND);
  } else {
    logLine("MQTT", String("connect failed, state ") + String(mqtt.state()));
  }
}

// --------------------------------------------------- JSON line --------------
// One machine-readable line per real second, prefixed JSON, so a dashboard on a
// laptop can read the room over the serial port without WiFi. A reader splits
// the stream on lines that start with "JSON " and ignores the human log around
// them. It only reports: it never commands, and it changes no state.
// Fields: t_ms, state, light, ac (commanded), ac_state, mode, pir_ok, pir_motion,
// mmwave_ok, mmwave_present, temp_c (the DS18B20 reading), room_temp_c (the value
// the control acts on, null when the reading is not valid), temp_valid, lux,
// meter_ok, v, a, w, kwh. v, a and w are null when the
// meter input is unavailable, never an invented zero. system_health is OK,
// DEGRADED or UNKNOWN, health_note names the first component that is not healthy,
// and components carries state, category, code and message for all seven parts.
void printJsonLine(unsigned long now) {
  readEnergyData();
  String s = "{\"t_ms\":" + String(now);
  s += ",\"state\":\"" + String(occName(occ)) + "\"";
  s += ",\"light\":\"" + String(lightOn ? "ON" : "OFF") + "\"";
  s += ",\"ac\":\"" + String(anyAcOn() ? "ON" : "OFF") + "\"";
  s += ",\"ac_state\":\"UNCONFIRMED\"";
  s += ",\"mode\":\"" + String(mode == MODE_AUTO ? "AUTO" : "MANUAL") + "\"";
  s += ",\"pir_ok\":" + String(pirValid ? "true" : "false");
  s += ",\"pir_motion\":" + String(pirMotion ? "true" : "false");
  s += ",\"mmwave_ok\":" + String(presenceValid ? "true" : "false");
  s += ",\"mmwave_present\":" + String(presencePresent ? "true" : "false");
  s += ",\"temp_c\":" + (tempValid ? String(sensorTempC, 2) : String("null"));
  s += ",\"room_temp_c\":" + (tempValid ? String(roomTempC, 2) : String("null"));
  s += ",\"temp_valid\":" + String(tempValid ? "true" : "false");
  s += ",\"system_health\":\"" + String(systemHealth()) + "\"";
  s += ",\"health_note\":\"" + healthSummary() + "\"";
  s += ",\"components\":{";
  for (int i = 0; i < COMP_COUNT; i++) {
    if (i) s += ",";
    s += "\"" + String(compKey[i]) + "\":" + compJson(i);
  }
  s += "}";
  s += ",\"lux\":" + String(luxValue, 2);
  s += ",\"meter_ok\":" + String(meterOk ? "true" : "false");
  s += ",\"v\":" + (meterOk ? String(volts, 2) : String("null"));
  s += ",\"a\":" + (meterOk ? String(amps, 2) : String("null"));
  s += ",\"w\":" + (meterOk ? String(watts) : String("null"));
  s += ",\"kwh\":" + String(kwhTotal, 4);
  // The design thresholds travel with the reading, so the dashboard shows the
  // values this build actually uses instead of guessing them.
  s += ",\"cfg\":{\"setpoint_c\":" + String(SETPOINT_C, 2);
  s += ",\"band_c\":" + String(BAND_C, 2);
  s += ",\"empty_confirm_s\":" + String(EMPTY_CONFIRM_MS * TIME_SCALE / 1000UL);
  s += ",\"ac_empty_delay_s\":" + String(AC_EMPTY_DELAY_MS * TIME_SCALE / 1000UL);
  s += ",\"lux_bright\":" + String(LUX_BRIGHT);
  s += ",\"time_scale\":" + String(TIME_SCALE) + "}";
  s += "}";

  Serial.print("JSON ");
  Serial.println(s);
  mqttPublish(s);
}

// --------------------------------------------------- manual commands -------
// --------------------------------------------------- status panel ----------
// A readable panel, not a log stream. Twelve rows, one per item the brief asks
// for, printed on demand with S and once after the self-test.
void panelRow(const char *k, const String &v) {
  Serial.print("  ");
  Serial.print(k);
  int n = (int)strlen(k);
  for (int i = n; i < 24; i++) Serial.print(' ');
  Serial.print(": ");
  Serial.println(v);
}

String sensorErrors() {
  String e = "";
  if (!pirValid) e += "PIR unavailable; ";
  if (!presenceValid) e += "mmWave unavailable; ";
  if (!tempValid) e += "temperature unavailable; ";
  if (!meterOk) e += "meter unavailable; ";
  if (e.length() == 0) return "none";
  e.trim();
  return e;
}

void printStatusPanel() {
  Serial.println();
  Serial.println("========== NEXWATT STATUS ==========");
  panelRow("1  Room occupancy", occName(occ));
  panelRow("2  PIR", pirValid ? (pirMotion ? "motion" : "quiet") : "INVALID");
  panelRow("3  mmWave", presenceValid ? (presencePresent ? "present" : "clear") : "INVALID");
  panelRow("4  Temperature", tempValid
            ? f2(roomTempC) + " C  (sensor " + f2(sensorTempC) + " C, target " +
              f2(SETPOINT_C) + " +/- " + f2(BAND_C) + ")"
            : String("INVALID, decision held"));
  panelRow("5  Light intensity", f2(luxValue) + " lx  (" +
            String(roomBright ? "daylight enough" : "dark") + ")");
  String acLine = "";
  for (int i = 0; i < AC_UNIT_COUNT; i++) {
    if (i) acLine += " | ";
    acLine += String(acUnits[i].name) + " " +
              (acUnits[i].commandedOn ? "commanded ON" : "commanded OFF") +
              ", state unconfirmed";
  }
  panelRow("6  AC control", acLine);
  panelRow("7  Lighting control", lightOn ? "ON (commanded)" : "OFF (commanded)");
  panelRow("8  Servo command", String(servoPresses) + " press(es), last " +
            String(lastServoDeg) + " deg at " + String(lastServoMs / 1000UL) +
            " s, switch position not read");
  panelRow("9  IR transmission", lastIrMs == 0
            ? String("no frame sent yet")
            : String(irFrames) + " frame(s), last 0x" +
              String(lastIrFrame, HEX) + " at " + String(lastIrMs / 1000UL) + " s");
  panelRow("10 Energy", meterOk
            ? f2(volts) + " V, " + f2(amps) + " A, " + String(watts) + " W, " +
              String(kwhTotal, 4) + " kWh"
            : String("unavailable, nothing reported"));
  panelRow("11 Sensor errors", sensorErrors());
  panelRow("12 Automatic tests", String(testsPassed) + "/" + String(testsRun) +
            " PASS at boot (T re-runs them)");
  Serial.println("====================================");
  Serial.println();
  updateHealth();
  printHealthBlock();
  Serial.println();
}

void processManualCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;
    char u = (char)toupper(c);
    if (u == 'L') {
      logLine("MANUAL", "light command from the user");
      controlLighting(!lightOn, "manual");
    } else if (u == 'A') {
      logLine("MANUAL", "air conditioner command from the user");
      controlAirConditioner(0, !acUnits[0].commandedOn, "manual");
    } else if (u == 'M') {
      mode = (mode == MODE_AUTO) ? MODE_MANUAL : MODE_AUTO;
      logLine("MANUAL", String("mode is now ") + (mode == MODE_AUTO ? "AUTO" : "MANUAL") +
                        (mode == MODE_MANUAL ? ": automatic control suspended" : ": automatic control resumed"));
    } else if (u == 'S') {
      printStatusPanel();
    } else if (u == 'T') {
      runTestScenarios();
    } else if (u == 'F') {
      while (Serial.available() &&
             (Serial.peek() == '\r' || Serial.peek() == '\n' || Serial.peek() == ' ')) Serial.read();
      if (!Serial.available()) {
        logLine("MANUAL", "F needs a number: F1..F7 inject a fault, F0 clears all");
        continue;
      }
      char d = (char)Serial.read();
      if (d == '0') {
        clearFaults();
        refreshReadings();
        updateHealth();
        logLine("MANUAL", "all injected faults cleared");
        logLine("MANUAL", String("system health is now ") + systemHealth() + " :: " + healthSummary());
      } else if (d >= '1' && d <= '7') {
        injectFault(d - '1');
      } else {
        logLine("MANUAL", String("unknown fault number '") + d + "' (F1..F7, F0)");
      }
    } else {
      logLine("MANUAL", String("unknown command '") + c + "' (L A M S T F1-F7 F0)");
    }
  }
}

void updateSystemStatus() {
  digitalWrite(PIN_STATUS_LED, (occ == OCC_OCCUPIED && lightOn) ? HIGH : LOW);
}

// ------------------------------------------------- PART 9: TEST SCENARIOS --
void atExpect(const char *id, const String &e) {
  logLine("TEST", String(id) + " expected :: " + e);
}

void verdict(const char *id, const char *title, bool pass, const String &why) {
  testsRun++;
  if (pass) testsPassed++;
  logLine("TEST", String(id) + " " + (pass ? "PASS" : "FAIL") + " :: " + title + " :: " + why);
}

void resetSim() {
  occ = OCC_OCCUPIED; mode = MODE_AUTO;
  lightOn = false;
  for (int i = 0; i < AC_UNIT_COUNT; i++) {
    acUnits[i].commandedOn = false; acUnits[i].lastCmdMs = 0; acUnits[i].cmdMs = 0;
    acUnits[i].awaitingAnswer = false; acUnits[i].answered = false; acUnits[i].onSinceMs = 0;
  }
  emptySinceMs = 0; acEmptySinceMs = 0; lastDecideMs = 0;
  tempOverrideC = NAN; luxOverride = -1.0; powerOverride = -1.0;
  presenceForce = -1; faultForce = -1;
  pirValid = true; presenceValid = true; tempValid = true; meterOk = true; luxValid = true;
  clearFaults();
  pirMotion = false; presencePresent = false;
  roomTempC = SETPOINT_C; sensorTempC = SETPOINT_C; trendC = 0.0;
  trendCount = 0; trendIdx = 0;
  kwhTotal = 0.0; lastKwhMs = millis(); watts = 0; amps = 0.0;
}

void runTestScenarios() {
  unsigned long now = millis();
  testsRun = 0; testsPassed = 0;
  Serial.println();
  Serial.println("=== NEXWATT TEST SCENARIOS 1-18 (setup, then verdict) ===");

  // 1 room occupied
  resetSim(); presenceForce = 1; pirMotion = true; pirValid = true;
  readPresence();                        // read the forced input before deciding
  logLine("TEST", "TEST 1 setup: PIR motion and mmWave presence both active");
  atExpect("T1", "room state == OCCUPIED");
  occ = determineRoomOccupancy(now);
  verdict("T1", "Room occupied", occ == OCC_OCCUPIED && pirMotion && presencePresent,
          String("state=") + occName(occ) + ", PIR motion=yes, presence=" +
          (presencePresent ? "yes" : "no"));

  // 2 stationary person: no motion, presence held
  resetSim(); presenceForce = 1; pirMotion = false; pirValid = true;
  readPresence();                        // the forced flag must be read, not assumed
  logLine("TEST", "TEST 2 setup: no PIR motion, mmWave still reports presence");
  atExpect("T2", "room state == OCCUPIED from presence alone, empty window not started");
  occ = determineRoomOccupancy(now);
  verdict("T2", "Stationary person is not read as empty",
          occ == OCC_OCCUPIED && presencePresent && emptySinceMs == 0,
          String("state=") + occName(occ) + ", presence=" +
          (presencePresent ? "yes" : "no") + ", empty window not started (emptySinceMs=" +
          String(emptySinceMs) + ")");

  // 3 room empty: both clear, confirmation window elapsed, light switched off
  resetSim(); presenceForce = 0; pirMotion = false; lightOn = true;
  readPresence();                        // both inputs read before the decision
  emptySinceMs = now - EMPTY_CONFIRM_MS - 1;
  logLine("TEST", "TEST 3 setup: both inputs clear, confirmation window already elapsed");
  atExpect("T3", "room state == EMPTY and the light is commanded OFF");
  occ = determineRoomOccupancy(now);
  bool wasOn = lightOn;
  automation(now);
  verdict("T3", "Empty room and lighting switched off",
          occ == OCC_EMPTY && wasOn && !lightOn, String("state=") + occName(occ) + ", light " +
          (lightOn ? "still ON" : "commanded OFF"));

  // 4 temperature reading
  resetSim(); tempOverrideC = 31.5;
  logLine("TEST", "TEST 4 setup: temperature input 31.50 C");
  atExpect("T4", "processed temperature == 31.50 C, valid");
  readTemperature();
  bool t4 = tempValid && fabs(sensorTempC - 31.5) < 0.06;
  verdict("T4", "Temperature processed", t4,
          String("sensor=") + f2(sensorTempC) + " C valid=" + String(tempValid ? "yes" : "no"));

  // 5 light intensity reading
  resetSim(); luxOverride = 480.0;
  logLine("TEST", "TEST 5 setup: lux input 480 lx");
  atExpect("T5", "processed lux == 480 and the daylight flag is set");
  readLightIntensity();
  bool t5 = fabs(luxValue - 480.0) < 0.6 && roomBright;
  verdict("T5", "Lux processed and daylight flag set", t5,
          String("lux=") + f2(luxValue) + " bright=" + String(roomBright ? "yes" : "no"));

  // 6 lighting control: servo movement
  resetSim();
  logLine("TEST", "TEST 6 setup: lighting command ON");
  atExpect("T6", "light commanded ON and exactly one servo press");
  int pressesBefore = servoPresses;
  controlLighting(true, "test 6");
  bool t6 = lightOn && servoPresses == pressesBefore + 1;
  verdict("T6", "Servo moved for the switch press", t6,
          String("light=") + (lightOn ? "ON" : "OFF") + ", servo presses=" + String(servoPresses) +
          " (wall-switch position not confirmed)");

  // 7 air conditioner control: IR frame generation
  resetSim();
  logLine("TEST", "TEST 7 setup: air conditioner command ON");
  atExpect("T7", "exactly one IR frame generated and the unit marked commanded");
  int framesBefore = irFrames;
  controlAirConditioner(0, true, "test 7");
  bool t7 = acUnits[0].commandedOn && irFrames == framesBefore + 1;
  verdict("T7", "IR frame generated", t7,
          String("frames=") + String(irFrames) + " (signal generation only, no AC operated)");

  // 8 energy measurement
  resetSim(); powerOverride = 1500.0;
  logLine("TEST", "TEST 8 setup: power input 1500 W, one design hour elapsed");
  atExpect("T8", "P == 1500 W, I == P/V, E == 1.5 kWh");
  lastKwhMs = millis() - (3600000UL / TIME_SCALE);
  kwhTotal = 0.0;
  readEnergyData();
  bool t8 = meterOk && watts == 1500 && fabs(amps - 1500.0 / NOMINAL_V) < 0.01 &&
            fabs(kwhTotal - 1.5) < 0.05;
  verdict("T8", "Voltage, current, power and energy processed", t8,
          String("V=") + f2(volts) + " I=" + f2(amps) + " P=" + String(watts) +
          " E=" + String(kwhTotal, 4) + " kWh");

  // 9 sensor unavailable
  resetSim(); presenceForce = 0; faultForce = 1; pirMotion = false; lightOn = true;
  logLine("TEST", "TEST 9 setup: presence sensor reported unavailable, no PIR motion, light ON");
  atExpect("T9", "room state == UNKNOWN and the light is left ON");
  readPresence();
  occ = determineRoomOccupancy(now);
  bool unknown = (occ == OCC_UNKNOWN);
  automation(now);
  bool held = lightOn;
  verdict("T9", "Missing sensor gives UNKNOWN, not EMPTY", unknown && held,
          String("state=") + occName(occ) + ", light " + (held ? "held ON" : "was switched off"));

  // 10 PIR fault injected: the room must go UNKNOWN and hold, never EMPTY
  resetSim(); injFault[C_PIR] = true; lightOn = true; acUnits[0].commandedOn = true;
  logLine("TEST", "TEST 10 setup: PIR fault injected (F1), light ON, AC commanded ON");
  atExpect("T10", "PIR FAULT, system DEGRADED, room UNKNOWN, nothing switched off");
  readPIR();
  occ = determineRoomOccupancy(now);
  automation(now);
  updateHealth();
  verdict("T10", "PIR fault gives UNKNOWN and holds, never EMPTY",
          comps[C_PIR].state == HS_FAULT && strcmp(systemHealth(), "DEGRADED") == 0 &&
          occ == OCC_UNKNOWN && lightOn && acUnits[0].commandedOn,
          String("PIR=") + healthName(comps[C_PIR].state) + " (" + comps[C_PIR].code +
          "), system=" + systemHealth() + ", state=" + occName(occ) + ", light " +
          (lightOn ? "held ON" : "switched off"));

  // 11 presence fault injected: same rule, the other sensor
  resetSim(); injFault[C_MMWAVE] = true; pirMotion = false; pirValid = true;
  lightOn = true; acUnits[0].commandedOn = true;
  logLine("TEST", "TEST 11 setup: presence fault injected (F2), light ON, AC commanded ON");
  atExpect("T11", "mmWave FAULT, system DEGRADED, room UNKNOWN, nothing switched off");
  readPresence();
  occ = determineRoomOccupancy(now);
  automation(now);
  updateHealth();
  verdict("T11", "Presence fault gives UNKNOWN and holds, never EMPTY",
          comps[C_MMWAVE].state == HS_FAULT && strcmp(systemHealth(), "DEGRADED") == 0 &&
          occ == OCC_UNKNOWN && lightOn && acUnits[0].commandedOn,
          String("mmWave=") + healthName(comps[C_MMWAVE].state) + " (" + comps[C_MMWAVE].code +
          "), system=" + systemHealth() + ", state=" + occName(occ) + ", light " +
          (lightOn ? "held ON" : "switched off"));

  // 12 lux reading out of range
  resetSim(); injFault[C_LUX] = true;
  logLine("TEST", "TEST 12 setup: lux reading forced out of range (F3), room occupied, light off");
  atExpect("T12", "lux FAULT INVALID_READING, system DEGRADED, daylight decision held");
  readLightIntensity();
  updateHealth();
  automation(now);
  verdict("T12", "Out-of-range lux is flagged, not used",
          comps[C_LUX].state == HS_FAULT && comps[C_LUX].cat == HC_INVALID_READING &&
          !luxValid && !lightOn && strcmp(systemHealth(), "DEGRADED") == 0,
          String("lux=") + f2(luxValue) + " lx valid=" + String(luxValid ? "yes" : "no") +
          ", light " + (lightOn ? "ON" : "left OFF") + ", system=" + systemHealth());

  // 13 temperature reading out of range
  resetSim(); injFault[C_TEMP] = true;
  logLine("TEST", "TEST 13 setup: temperature forced to the 85 C power-on value (F4)");
  atExpect("T13", "temperature FAULT INVALID_READING, system DEGRADED, no AC command");
  readTemperature();
  tempControl(now);
  updateHealth();
  verdict("T13", "Out-of-range temperature is flagged and cooling is held",
          comps[C_TEMP].state == HS_FAULT && comps[C_TEMP].cat == HC_INVALID_READING &&
          !acUnits[0].commandedOn && strcmp(systemHealth(), "DEGRADED") == 0,
          String("temp valid=") + String(tempValid ? "yes" : "no") + ", AC commanded=" +
          (acUnits[0].commandedOn ? "yes" : "no") + ", system=" + systemHealth());

  // 14 meter fault
  resetSim(); injFault[C_METER] = true; powerOverride = 1500.0;
  logLine("TEST", "TEST 14 setup: meter fault injected (F5) with a 1500 W input present");
  atExpect("T14", "meter FAULT COMM_FAULT, system DEGRADED, energy not accumulated");
  lastKwhMs = millis() - (3600000UL / TIME_SCALE);
  kwhTotal = 0.0;
  readEnergyData();
  updateHealth();
  verdict("T14", "Meter fault is reported and no energy figure is invented",
          comps[C_METER].state == HS_FAULT && comps[C_METER].cat == HC_COMM_FAULT &&
          !meterOk && kwhTotal < 0.0001 && strcmp(systemHealth(), "DEGRADED") == 0,
          String("meter_ok=") + String(meterOk ? "yes" : "no") + ", kWh=" +
          String(kwhTotal, 4) + ", system=" + systemHealth());

  // 15 servo fault
  resetSim(); injFault[C_SERVO] = true;
  logLine("TEST", "TEST 15 setup: servo fault injected (F6), lighting command ON");
  atExpect("T15", "servo FAULT COMM_FAULT, system DEGRADED, light unchanged, no press");
  int presses15 = servoPresses;
  controlLighting(true, "test 15");
  updateHealth();
  verdict("T15", "A servo fault is reported and the switch press is not claimed",
          comps[C_SERVO].state == HS_FAULT && !lightOn && servoPresses == presses15 &&
          strcmp(systemHealth(), "DEGRADED") == 0,
          String("servo=") + healthName(comps[C_SERVO].state) + " (" + comps[C_SERVO].code +
          "), light " + (lightOn ? "ON" : "unchanged") + ", presses=" + String(servoPresses) +
          ", system=" + systemHealth());

  // 16 IR fault
  resetSim(); injFault[C_IR] = true;
  logLine("TEST", "TEST 16 setup: IR fault injected (F7), air conditioner command ON");
  atExpect("T16", "IR FAULT COMM_FAULT, system DEGRADED, no frame, unit not commanded");
  int frames16 = irFrames;
  controlAirConditioner(0, true, "test 16");
  updateHealth();
  verdict("T16", "An IR fault is reported and the AC state is not claimed",
          comps[C_IR].state == HS_FAULT && !acUnits[0].commandedOn && irFrames == frames16 &&
          strcmp(systemHealth(), "DEGRADED") == 0,
          String("IR=") + healthName(comps[C_IR].state) + " (" + comps[C_IR].code +
          "), frames=" + String(irFrames) + ", system=" + systemHealth());

  // 17 two faults at the same time
  resetSim(); injFault[C_PIR] = true; injFault[C_METER] = true;
  logLine("TEST", "TEST 17 setup: PIR fault and meter fault injected together (F1 + F5)");
  atExpect("T17", "both components FAULT, system DEGRADED, the note names one of them");
  readPIR(); readEnergyData();
  occ = determineRoomOccupancy(now);
  updateHealth();
  verdict("T17", "Two faults at once are both held and reported",
          comps[C_PIR].state == HS_FAULT && comps[C_METER].state == HS_FAULT &&
          strcmp(systemHealth(), "DEGRADED") == 0 && occ == OCC_UNKNOWN &&
          healthSummary().indexOf("FAULT") >= 0,
          String("PIR=") + healthName(comps[C_PIR].state) + ", meter=" +
          healthName(comps[C_METER].state) + ", system=" + systemHealth() + ", note: " +
          healthSummary());

  // 18 clearing every fault restores the healthy state
  clearFaults();
  readPIR(); readPresence(); readLightIntensity(); readTemperature(); readEnergyData();
  updateHealth();
  logLine("TEST", "TEST 18 setup: all injected faults cleared (F0)");
  atExpect("T18", "every input HEALTHY again, servo and IR UNCONFIRMED, system OK");
  verdict("T18", "Clearing the faults restores the healthy state",
          comps[C_PIR].state == HS_HEALTHY && comps[C_MMWAVE].state == HS_HEALTHY &&
          comps[C_LUX].state == HS_HEALTHY && comps[C_TEMP].state == HS_HEALTHY &&
          comps[C_METER].state == HS_HEALTHY && comps[C_SERVO].state == HS_UNCONFIRMED &&
          comps[C_IR].state == HS_UNCONFIRMED && strcmp(systemHealth(), "OK") == 0,
          String("inputs HEALTHY, servo and IR UNCONFIRMED, system=") + systemHealth());

  resetSim();
  occ = OCC_UNKNOWN;          // the harness leaves no scenario state behind
  Serial.println("=== RESULT: " + String(testsPassed) + "/" + String(testsRun) + " PASS ===");
  Serial.println();
}

// ---------------------------------------------------- A. MAIN CONTROLLER ---
void initializeSensors() {
  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_PRESENCE, INPUT_PULLUP);
  pinMode(PIN_FAULT, INPUT_PULLUP);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);
  analogReadResolution(12);
  ds18b20.begin();
  servoBegin();
  irBegin();
  servoWrite(SERVO_REST_DEG);
  readTemperature();
  if (tempValid) { roomTempC = sensorTempC; pushTrendSample(roomTempC); }
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println();
  Serial.println("NexWatt - retrofit room unit simulation (Wokwi, ESP32)");
  Serial.println("One room, one air conditioner and one lighting circuit in this build.");
  Serial.println("Every sensor reading below is simulated. No hardware is connected.");
  initializeSensors();
  bootMs = millis();
  lastKwhMs = bootMs;
  runTestScenarios();
  printStatusPanel();
  Serial.println("Commands in this monitor: L light, A air conditioner, M auto/manual, S status, T tests");
  Serial.println("Fault injection: F1 PIR, F2 presence, F3 lux, F4 temperature, F5 meter, F6 servo, F7 IR, F0 clears all");
  Serial.println("MQTT: the same JSON line is published every second; commands arrive on " + String(TOPIC_COMMAND));
  Serial.println();
  mqttTick(millis());
}

void loop() {
  unsigned long now = millis();

  mqttTick(now);
  processManualCommands();
  readFaultInput();
  readPIR();
  readPresence();

  OccState next = determineRoomOccupancy(now);
  if (next != occ) {
    logLine("OCCUPANCY", String("state ") + occName(occ) + " -> " + occName(next) +
                         " (PIR=" + (pirValid ? (pirMotion ? "motion" : "quiet") : "invalid") +
                         ", presence=" + (presenceValid ? (presencePresent ? "present" : "clear") : "invalid") + ")");
    occ = next;
  }

  if (now - lastTempMs >= TEMP_SAMPLE_MS) {
    unsigned long dtReal = (lastTempMs == 0) ? 0 : (now - lastTempMs);
    lastTempMs = now;
    readTemperature();
    if (dtReal > 0) advanceRoomModel(dtReal * TIME_SCALE / 1000UL);
    if (tempValid) pushTrendSample(roomTempC);
    if (now - lastTempLogMs >= TEMP_LOG_MS) {
      lastTempLogMs = now;
      logLine("TEMP", "T=" + f2(roomTempC) + "C sensor=" + f2(sensorTempC) +
                      "C target=" + f2(SETPOINT_C) + " band=+/-" + f2(BAND_C) +
                      " trend=" + f2(trendC) + " state=" + occName(occ) +
                      " light=" + String(lightOn ? "1" : "0") +
                      " ac=" + String(anyAcOn() ? "1" : "0"));
    }
  }

  readLightIntensity();
  automation(now);
  responseCheck(now);
  updateHealth();
  updateSystemStatus();

  if (now - lastJsonMs >= 1000UL) {
    lastJsonMs = now;
    printJsonLine(now);
  }

  if (now - lastReportMs >= REPORT_MS) {
    lastReportMs = now;
    energyReport();
  }
}
