// =============================================================================
// 04-firmware/coil_winder/coil_winder.ino
// Ultra-Resource-Efficient 1-Motor Geared & Axial-Cam Auto-Traversing Winder
// Target: Arduino Uno / Nano / Mega — Zero external dependencies
// Architecture:
//   - 1 single Yellow TT geared motor drives ALL ganged bays + 2-stage
//     printable gear reduction (10:1 VTOL / 12:1 QUAD) + Axial Face-Cam
//   - Zero 2nd traverse motor, zero leadscrew, zero limit switches!
//   - Can be driven by a single MOSFET (D9 PWM) or half of an L293D H-bridge
// =============================================================================

#include <Arduino.h>

// =============================================================================
// PIN DEFINITIONS (Single-Motor Architecture)
// =============================================================================
const uint8_t PIN_MOTOR_PWM   = 9;   // Single Yellow TT PWM speed (MOSFET Gate or L293D EN1,2)
const uint8_t PIN_MOTOR_IN1   = 8;   // Optional L293D IN1 (set LOW with IN2=LOW to coast)
const uint8_t PIN_MOTOR_IN2   = 7;   // Optional L293D IN2 (both HIGH = dynamic brake)
const uint8_t PIN_SPINDLE_ENC = 2;   // INT0 — Single 20-slot optical fork encoder
const uint8_t PIN_ESTOP       = 6;   // INPUT_PULLUP, active LOW Emergency Stop

// =============================================================================
// CONSTANTS & ENUMS
// =============================================================================
const uint8_t  MAX_ARMS      = 6;
const uint8_t  ENC_SLOTS_DEF = 20;
const uint32_t TELEMETRY_MS  = 100;  // 10 Hz JSON telemetry
const uint32_t BRAKE_MS      = 120;  // Dynamic braking pulse duration

enum WinderState {
  STATE_IDLE = 0,
  STATE_WINDING,
  STATE_PAUSED,
  STATE_BRAKING,
  STATE_DONE,
  STATE_ESTOP
};

struct WinderConfig {
  float    target_turns;      // Default: 10 (VTOL) / 12 (QUAD)
  float    wire_od_mm;        // Default: 1.2192 (bifilar AWG 25)
  float    bobbin_width_mm;   // Default: 6.2 (VTOL cam stroke)
  float    cam_gear_ratio;    // 10.0 (VTOL: 4:1 * 2.5:1) or 12.0 (QUAD: 4:1 * 3:1)
  uint8_t  spindle_pwm;       // 0..255
  uint8_t  enc_slots;         // 20 slots
  uint8_t  arms_count;        // 1..6 mechanically geared bays
};

// =============================================================================
// GLOBAL STATE
// =============================================================================
WinderState      g_state         = STATE_IDLE;
WinderConfig     g_cfg;
volatile int32_t g_spindle_ticks = 0;

uint32_t g_lastTelemetry = 0;
uint32_t g_brakeStart    = 0;
uint32_t g_jogEnd        = 0;
bool     g_jogActive     = false;

uint32_t g_rpmLastCount  = 0;
uint32_t g_rpmLastTime   = 0;
float    g_rpm           = 0.0f;
String   g_serialBuf     = "";

// =============================================================================
// ISR
// =============================================================================
void isrSpindleEncoder() {
  g_spindle_ticks++;
}

// =============================================================================
// MECHANICAL CAM KINEMATICS (Computed deterministically from gear ratio!)
// =============================================================================
int calcCurrentLayer(float turns) {
  if (g_cfg.wire_od_mm <= 0.0f) return 0;
  float turnsPerLayer = max(1.0f, g_cfg.cam_gear_ratio * 0.5f);
  return (int)(turns / turnsPerLayer);
}

float calcCamTraverseMm(float turns) {
  // 1 full revolution of axial cam = cam_gear_ratio spindle turns = 2 layers (L->R->L)
  if (g_cfg.cam_gear_ratio <= 0.0f) return 0.0f;
  float camPhase = fmod(turns, g_cfg.cam_gear_ratio) / g_cfg.cam_gear_ratio; // 0..1
  if (camPhase <= 0.5f) {
    return (camPhase * 2.0f) * g_cfg.bobbin_width_mm;
  } else {
    return ((1.0f - camPhase) * 2.0f) * g_cfg.bobbin_width_mm;
  }
}

int8_t calcCamDirection(float turns) {
  if (g_cfg.cam_gear_ratio <= 0.0f) return 1;
  float camPhase = fmod(turns, g_cfg.cam_gear_ratio) / g_cfg.cam_gear_ratio;
  return (camPhase <= 0.5f) ? 1 : -1;
}

// =============================================================================
// MOTOR HELPERS
// =============================================================================
void motorRun(uint8_t pwm) {
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  analogWrite(PIN_MOTOR_PWM, pwm);
}

void motorDynamicBrake() {
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, HIGH);
  analogWrite(PIN_MOTOR_PWM, 255);
}

void motorCoastStop() {
  analogWrite(PIN_MOTOR_PWM, 0);
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
}

// =============================================================================
// EVENTS & TELEMETRY
// =============================================================================
void sendEvent(const char* event, const char* detail = "") {
  Serial.print(F("{\"type\":\"event\",\"event\":\""));
  Serial.print(event);
  if (detail && detail[0] != '\0') {
    Serial.print(F("\",\"detail\":\""));
    Serial.print(detail);
  }
  Serial.println(F("\"}"));
}

void sendTelemetry() {
  int32_t ticks;
  noInterrupts();
  ticks = g_spindle_ticks;
  interrupts();

  float turns = (float)ticks / (float)g_cfg.enc_slots;
  int   layer = calcCurrentLayer(turns);
  float travMm = calcCamTraverseMm(turns);
  int8_t dir = calcCamDirection(turns);

  const char* stateStr = "IDLE";
  switch (g_state) {
    case STATE_WINDING: stateStr = "WINDING"; break;
    case STATE_PAUSED:  stateStr = "PAUSED";  break;
    case STATE_BRAKING: stateStr = "BRAKING"; break;
    case STATE_DONE:    stateStr = "DONE";    break;
    case STATE_ESTOP:   stateStr = "ESTOP";   break;
    default: break;
  }

  Serial.print(F("{\"type\":\"telemetry\",\"state\":\""));
  Serial.print(stateStr);
  Serial.print(F("\",\"turns\":"));
  Serial.print(turns, 3);
  Serial.print(F(",\"target\":"));
  Serial.print(g_cfg.target_turns, 2);
  Serial.print(F(",\"layer\":"));
  Serial.print(layer + 1);
  Serial.print(F(",\"trav_mm\":"));
  Serial.print(travMm, 3);
  Serial.print(F(",\"trav_dir\":"));
  Serial.print(dir);
  Serial.print(F(",\"cam_ratio\":"));
  Serial.print(g_cfg.cam_gear_ratio, 1);
  Serial.print(F(",\"rpm\":"));
  Serial.print(g_rpm, 1);
  Serial.print(F(",\"arms_active\":"));
  Serial.print(g_cfg.arms_count);
  Serial.println(F("}"));
}

// =============================================================================
// JSON PARSING HELPERS
// =============================================================================
float extractFloat(const String& line, const char* key, float defVal) {
  String pat = String("\"") + key + "\"";
  int k = line.indexOf(pat);
  if (k < 0) return defVal;
  int c = line.indexOf(':', k + pat.length());
  if (c < 0) return defVal;
  return line.substring(c + 1).toFloat();
}

void startWinding() {
  if (g_state == STATE_ESTOP) return;
  noInterrupts();
  g_spindle_ticks = 0;
  interrupts();
  g_rpmLastCount = 0;
  g_rpmLastTime  = millis();
  g_rpm          = 0.0f;
  motorRun(g_cfg.spindle_pwm);
  g_state = STATE_WINDING;
  sendEvent("WINDING_START");
}

void pauseWinding() {
  if (g_state != STATE_WINDING) return;
  motorCoastStop();
  g_state = STATE_PAUSED;
  sendEvent("PAUSED");
}

void resumeWinding() {
  if (g_state != STATE_PAUSED) return;
  g_rpmLastCount = 0;
  g_rpmLastTime  = millis();
  motorRun(g_cfg.spindle_pwm);
  g_state = STATE_WINDING;
  sendEvent("RESUMED");
}

void stopWinding() {
  if (g_state == STATE_IDLE || g_state == STATE_DONE) return;
  motorDynamicBrake();
  g_brakeStart = millis();
  g_state = STATE_BRAKING;
}

void zeroCounters() {
  if (g_state == STATE_WINDING) pauseWinding();
  noInterrupts();
  g_spindle_ticks = 0;
  interrupts();
  g_state = STATE_IDLE;
  sendEvent("HOMED");
}

void jogSpindle(uint16_t ms) {
  if (g_state == STATE_ESTOP || g_state == STATE_WINDING) return;
  motorRun(g_cfg.spindle_pwm);
  g_jogEnd    = millis() + ms;
  g_jogActive = true;
}

void handleCommand(const String& line) {
  int k = line.indexOf("\"cmd\"");
  if (k < 0) return;
  int q1 = line.indexOf('"', line.indexOf(':', k) + 1);
  int q2 = line.indexOf('"', q1 + 1);
  if (q1 < 0 || q2 < 0) return;
  String cmd = line.substring(q1 + 1, q2);

  if (cmd == "CONFIG") {
    g_cfg.target_turns    = max(1.0f, extractFloat(line, "target_turns", g_cfg.target_turns));
    g_cfg.wire_od_mm      = max(0.2f, extractFloat(line, "wire_od_mm", g_cfg.wire_od_mm));
    g_cfg.bobbin_width_mm = max(1.0f, extractFloat(line, "bobbin_width_mm", g_cfg.bobbin_width_mm));
    g_cfg.cam_gear_ratio  = max(2.0f, extractFloat(line, "cam_gear_ratio", g_cfg.cam_gear_ratio));
    g_cfg.spindle_pwm     = (uint8_t)constrain((int)extractFloat(line, "spindle_pwm", g_cfg.spindle_pwm), 0, 255);
    g_cfg.enc_slots       = (uint8_t)constrain((int)extractFloat(line, "enc_slots", g_cfg.enc_slots), 4, 120);
    sendEvent("CONFIG_OK");
  } else if (cmd == "START") {
    startWinding();
  } else if (cmd == "PAUSE") {
    pauseWinding();
  } else if (cmd == "RESUME") {
    resumeWinding();
  } else if (cmd == "STOP") {
    stopWinding();
  } else if (cmd == "HOME") {
    zeroCounters();
  } else if (cmd == "JOG_SPINDLE" || cmd == "JOG_TRAV") {
    uint16_t ms = (uint16_t)constrain((int)extractFloat(line, "ms", 180), 40, 1500);
    jogSpindle(ms);
  } else if (cmd == "ADD_ARM") {
    if (g_cfg.arms_count < MAX_ARMS) g_cfg.arms_count++;
    sendEvent("ARM_ADDED");
  } else if (cmd == "REMOVE_ARM") {
    if (g_cfg.arms_count > 1) g_cfg.arms_count--;
    sendEvent("ARM_REMOVED");
  } else if (cmd == "STATUS") {
    sendTelemetry();
  }
}

// =============================================================================
// SETUP & LOOP
// =============================================================================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_MOTOR_PWM,   OUTPUT);
  pinMode(PIN_MOTOR_IN1,   OUTPUT);
  pinMode(PIN_MOTOR_IN2,   OUTPUT);
  pinMode(PIN_SPINDLE_ENC, INPUT_PULLUP);
  pinMode(PIN_ESTOP,       INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_SPINDLE_ENC), isrSpindleEncoder, RISING);

  g_cfg.target_turns    = 10.0f;    // AF-6212-VTOL default
  g_cfg.wire_od_mm      = 1.2192f;  // 2-strand bifilar AWG 25
  g_cfg.bobbin_width_mm = 6.2f;
  g_cfg.cam_gear_ratio  = 10.0f;    // 4:1 * 2.5:1 exact cam gear train
  g_cfg.spindle_pwm     = 190;
  g_cfg.enc_slots       = ENC_SLOTS_DEF;
  g_cfg.arms_count      = 2;

  motorCoastStop();
  Serial.println(F("{\"type\":\"event\",\"event\":\"READY\",\"fw\":\"coil_winder_v3_single_motor\"}"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (g_serialBuf.length() > 0) {
        handleCommand(g_serialBuf);
        g_serialBuf = "";
      }
    } else if (g_serialBuf.length() < 256) {
      g_serialBuf += c;
    }
  }

  // Emergency Stop
  if (digitalRead(PIN_ESTOP) == LOW && g_state != STATE_ESTOP) {
    motorCoastStop();
    g_jogActive = false;
    g_state = STATE_ESTOP;
    sendEvent("ESTOP");
  }

  // Non-blocking jog timeout
  if (g_jogActive && (int32_t)(millis() - g_jogEnd) >= 0) {
    motorCoastStop();
    g_jogActive = false;
  }

  if (g_state == STATE_WINDING) {
    int32_t ticks;
    noInterrupts();
    ticks = g_spindle_ticks;
    interrupts();

    uint32_t now = millis();
    uint32_t elapsed = now - g_rpmLastTime;
    if (elapsed >= 800) {
      g_rpm = ((float)(ticks - (int32_t)g_rpmLastCount) / (float)g_cfg.enc_slots) * (60000.0f / (float)elapsed);
      g_rpmLastCount = ticks;
      g_rpmLastTime = now;
    }

    float turns = (float)ticks / (float)g_cfg.enc_slots;
    if (turns >= g_cfg.target_turns) {
      stopWinding();
    }
  } else if (g_state == STATE_BRAKING) {
    if (millis() - g_brakeStart >= BRAKE_MS) {
      motorCoastStop();
      g_state = STATE_DONE;
      sendEvent("DONE");
    }
  }

  if (millis() - g_lastTelemetry >= TELEMETRY_MS) {
    g_lastTelemetry = millis();
    if (g_state == STATE_WINDING || g_state == STATE_PAUSED || g_state == STATE_BRAKING) {
      sendTelemetry();
    }
  }
}
