// ESP32-Fahrcontroller fürs RC-Auto
// Servo (Lenkung): GPIO18, ESC (Fahrtregler): GPIO19, gemeinsame Masse (GND)
// Boardpaket: esp32 von Espressif, Version 2.0.17 (ledcSetup/ledcAttachPin-API)
//
// Befehle vom Pi per USB-Seriell (115200 Baud), je eine Zeile:
//   C,<lenkung>,<gas>   lenkung -1..1 (+1 = rechts), gas 0..1 (nur vorwärts)
//   E,<mikrosekunden>   Roh-Puls für den Regler (nur zum Anlernen, 10 s lang gehalten)
// Beispiel im Serial Monitor: C,0,0.05
//
// Sicherheit: Kommt 300 ms lang kein Befehl, gehen Lenkung und Gas auf Neutral.
// Nach dem Einschalten wartet der ESP32 3 s mit Neutral (Regler-Initialisierung).

#include <Arduino.h>

// ---------- Einstellungen ----------
const int PIN_SERVO = 18;
const int PIN_ESC   = 19;

const int STEER_CENTER_US = 1308;   // Geradeaus, getrimmt 2026-11-12 (Trim -0.64 = 1500 - 192 us)
const int STEER_RANGE_US  = 300;    // Ausschlag je Seite; erst klein, dann erhöhen (Anschlag!)
const bool STEER_INVERT   = false;  // true, wenn das Auto in die falsche Richtung lenkt

const int ESC_NEUTRAL_US  = 1500;
const int ESC_FWD_US      = 500;    // Weg von Neutral bis Vollgas (1500..2000)
const float MAX_THROTTLE  = 0.35f;  // Obergrenze fürs Gas (0..1); 0.20 bis 2026-12-14, kappte Handfahrt (0.22) und Rennmodus (bis 0.30)

const unsigned long FAILSAFE_MS = 300;
const unsigned long ARM_MS      = 3000;
const unsigned long RAW_HOLD_MS = 10000;

// ---------- intern ----------
const int CH_SERVO = 0, CH_ESC = 1;
const int PWM_FREQ = 50, PWM_BITS = 16;

unsigned long lastCmd = 0, rawUntil = 0, lastStatus = 0, bootMs = 0;
float steerCmd = 0, thrCmd = 0;
int rawUs = 0;
String line;

void writeUs(int ch, int us) {
  us = constrain(us, 800, 2200);
  uint32_t duty = (uint32_t)((us / 20000.0f) * ((1UL << PWM_BITS) - 1));
  ledcWrite(ch, duty);
}

void applyOutputs(float steer, float thr) {
  steer = constrain(steer, -1.0f, 1.0f);
  thr   = constrain(thr, 0.0f, MAX_THROTTLE);
  int sUs = STEER_CENTER_US + (int)((STEER_INVERT ? -steer : steer) * STEER_RANGE_US);
  int eUs = ESC_NEUTRAL_US + (int)(thr * ESC_FWD_US);
  writeUs(CH_SERVO, sUs);
  writeUs(CH_ESC, eUs);
}

void handleLine(const String& s) {
  if (s.length() < 3) return;
  char type = s.charAt(0);
  int c1 = s.indexOf(',');
  if (c1 < 0) return;
  if (type == 'C') {
    int c2 = s.indexOf(',', c1 + 1);
    if (c2 < 0) return;
    steerCmd = s.substring(c1 + 1, c2).toFloat();
    thrCmd   = s.substring(c2 + 1).toFloat();
    lastCmd  = millis();
    rawUntil = 0;
  } else if (type == 'E') {
    rawUs = constrain(s.substring(c1 + 1).toInt(), 1000, 2000);
    rawUntil = millis() + RAW_HOLD_MS;
    lastCmd = millis();
  }
}

void setup() {
  Serial.begin(115200);
  ledcSetup(CH_SERVO, PWM_FREQ, PWM_BITS);
  ledcSetup(CH_ESC, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_SERVO, CH_SERVO);
  ledcAttachPin(PIN_ESC, CH_ESC);
  applyOutputs(0, 0);
  bootMs = millis();
  Serial.println("ESP32 bereit (Arming 3 s)");
}

void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n') { handleLine(line); line = ""; }
    else if (ch != '\r' && line.length() < 64) line += ch;
  }

  unsigned long now = millis();
  bool arming = (now - bootMs) < ARM_MS;
  bool failsafe = (now - lastCmd) > FAILSAFE_MS;

  if (arming) {
    applyOutputs(0, 0);
  } else if (rawUntil > now) {
    writeUs(CH_ESC, rawUs);
    writeUs(CH_SERVO, STEER_CENTER_US);
  } else if (failsafe) {
    applyOutputs(0, 0);
  } else {
    applyOutputs(steerCmd, thrCmd);
  }

  if (now - lastStatus > 500) {
    lastStatus = now;
    Serial.printf("ST,%.2f,%.2f,%d\n", steerCmd, thrCmd, (int)(failsafe || arming));
  }
}
