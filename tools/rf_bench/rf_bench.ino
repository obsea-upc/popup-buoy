// Bench RF test of the buoy's Arribada with an ADALM-PLUTO listening through 40 dB of attenuation
// (buoy SMA -> VAT-20A+ -> VAT-20A+ -> Pluto RX). Fires bursts on demand, no satellite pass needed.
//
// Runs on battery with no USB (USB + battery shorts on these boards), so it is driven by the buttons:
//   on power-up (after 3 s)  20 bursts, one every 5 s (indoors, through attenuators: nobody else hears them)
//   PB_1  10 bursts, one every 30 s
//   PB_2  10 bursts, one every 60 s
//   PB_3  stop the current series
// LEDs: yellow = waiting / running, green flash = module confirmed the burst (+TX=0), red = refused or no answer.
// Every exchange goes to the SD card (/rf_bench.txt, appended) and to Serial when a cable is on.
//
// Each payload is AA55 + series + burst number + its spacing, so EmulSat and the Pluto log can be matched
// to the SD log burst by burst. Never sends AT+RCONF=<blob> or AT+SAVE_*: those write the module's flash.

#include <HardwareSerial.h>
#include <SD.h>
#include <SPI.h>

#define GPS_KIM 13      // V1: GPS + satellite rail, V2: satellite rail
#define SD_card 14      // SD rail
#define SAT_RX 16
#define SAT_TX 17
#define PB_1 25
#define PB_2 26
#define PB_3 27         // V1; on V2 it is GPIO39 (input only, external pull-up)
#define LED_R 32
#define LED_Y 33
#define LED_G 0         // active HIGH
#define ADC_PIN 36      // V1 battery divider (1:2); a V2 reads its MAX17048 instead

HardwareSerial sat(2);
bool sdOk = false;
uint16_t series = 0;

void logLine(const String &s) {
  const String l = String(millis() / 1000.0, 1) + "s " + s;
  Serial.println(l);
  if (sdOk) { File f = SD.open("/rf_bench.txt", FILE_APPEND); if (f) { f.println(l); f.close(); } }
}

String readLine(uint32_t ms) {
  String l; const uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    while (sat.available()) {
      const char c = (char)sat.read();
      if (c == '\n') { l.trim(); if (l.length()) return l; }
      else if (c != '\r') l += c;
    }
    delay(2);
  }
  l.trim(); return l;
}

String cmd(const String &c, uint32_t ms = 3000) {      // first non-empty answer line
  while (sat.available()) sat.read();
  sat.print(c); sat.print("\r");
  return readLine(ms);
}

void blink(int pin, int n, int ms = 120) { for (int i = 0; i < n; i++) { digitalWrite(pin, HIGH); delay(ms); digitalWrite(pin, LOW); delay(ms); } }

int button() {
  if (digitalRead(PB_1) == LOW) return 1;
  if (digitalRead(PB_2) == LOW) return 2;
  if (digitalRead(PB_3) == LOW) return 3;
  return 0;
}

bool waitOrStop(uint32_t ms) {                          // true if PB_3 was pressed
  const uint32_t t0 = millis();
  while (millis() - t0 < ms) { if (button() == 3) return true; delay(20); }
  return false;
}

// One burst: AT+KMAC=1 as the mission firmware does, then AT+TX and wait for +TX=<status>
void burst(uint16_t k, uint16_t spacing) {
  char hex[49];
  snprintf(hex, sizeof(hex), "AA55%04X%04X%04X00000000000000000000000000000000", series, k, spacing);
  const uint32_t t0 = millis();
  const String km = cmd("AT+KMAC=1", 3000);
  const String ok = cmd(String("AT+TX=") + hex, 8000);
  String done = "";
  if (ok.startsWith("+OK")) {
    const uint32_t t1 = millis();
    while (millis() - t1 < 12000) { const String l = readLine(12000 - (millis() - t1)); if (l.startsWith("+TX=")) { done = l; break; } if (!l.length()) break; }
  }
  const bool good = done.startsWith("+TX=0");
  digitalWrite(good ? LED_G : LED_R, HIGH); delay(300); digitalWrite(good ? LED_G : LED_R, LOW);
  logLine("BURST series=" + String(series) + " k=" + String(k) + " spacing=" + String(spacing) + " payload=" + hex +
          " kmac=[" + km + "] tx=[" + ok + "] done=[" + done + "] " + String(millis() - t0) + "ms " + (good ? "OK" : "FAIL"));
}

void runSeries(uint16_t n, uint16_t spacing) {
  series++;
  logLine("SERIES " + String(series) + ": " + String(n) + " bursts every " + String(spacing) + " s");
  digitalWrite(LED_Y, HIGH);
  for (uint16_t k = 1; k <= n; k++) {
    const uint32_t t0 = millis();
    burst(k, spacing);
    if (k < n) {
      const int32_t left = (int32_t)spacing * 1000 - (int32_t)(millis() - t0);
      if (left > 0 && waitOrStop(left)) { logLine("SERIES stopped by PB_3"); break; }
    }
  }
  digitalWrite(LED_Y, LOW);
  logLine("SERIES " + String(series) + " done");
  blink(LED_G, 5);
}

float batteryVolts() {                                  // V1 divider; ~2 V or less means USB only, no pack
  analogReadResolution(12); analogSetPinAttenuation(ADC_PIN, ADC_11db);
  uint32_t mv = 0; for (int i = 0; i < 50; i++) { mv += analogReadMilliVolts(ADC_PIN); delay(2); }
  return mv / 50.0f / 1000.0f * 2.0f;
}
bool onBattery = false;

void setup() {
  Serial.begin(115200);
  pinMode(LED_R, OUTPUT); pinMode(LED_Y, OUTPUT); pinMode(LED_G, OUTPUT);
  pinMode(PB_1, INPUT_PULLUP); pinMode(PB_2, INPUT_PULLUP); pinMode(PB_3, INPUT_PULLUP);
  pinMode(SD_card, OUTPUT); digitalWrite(SD_card, HIGH); delay(300);
  sdOk = SD.begin();
  pinMode(GPS_KIM, OUTPUT); digitalWrite(GPS_KIM, LOW); delay(1000);
  digitalWrite(GPS_KIM, HIGH); delay(1500);              // module boots in ~0.5 s
  sat.begin(9600, SERIAL_8N1, SAT_RX, SAT_TX); delay(100);
  if (sdOk) {                                            // previous runs, for reading them back over USB
    File f = SD.open("/rf_bench.txt");
    Serial.println("----- /rf_bench.txt -----");
    if (f) { while (f.available()) Serial.write(f.read()); f.close(); }
    Serial.println("----- end -----");
  }
  logLine("=== rf_bench start, SD " + String(sdOk ? "ok" : "NOT mounted"));
  logLine("ID    [" + cmd("AT+ID=?") + "]");
  logLine("RCONF [" + cmd("AT+RCONF=?") + "]");
  logLine("KMAC  [" + cmd("AT+KMAC=?", 2000) + "]");
  const float v = batteryVolts(); onBattery = v >= 3.0f;
  logLine("battery " + String(v, 2) + " V -> " + (onBattery ? "pack fitted: auto 20 x 5 s now" : "USB only: NO auto series, buttons only"));
  logLine("PB_1 = 10 x 30 s, PB_2 = 10 x 60 s, PB_3 = stop");
}

void loop() {
  static const uint32_t armed = millis();
  static bool autoDone = false;
  const int b = button();
  if (b == 1) { while (button()) delay(20); runSeries(10, 30); }
  else if (b == 2) { while (button()) delay(20); runSeries(10, 60); }
  else if (onBattery && !autoDone && millis() - armed > 3000) { autoDone = true; runSeries(20, 5); }
  // waiting: slow yellow blink
  digitalWrite(LED_Y, (millis() / 500) % 2); delay(20);
}
