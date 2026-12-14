// State VAL: the buoy is closed, with its antenna, in the validation fixture next to the Pluto.
// It joins the lab WiFi (WIFI_SSID) and asks the PC (tools/validate_buoy.py) what to do, over the
// same HTTPClient the seabed routine uses with the lander - the buoy only ever makes requests:
//
//   GET /val/poll?id=..&mod=..&sat=..&bat=..&next=..   ->  WAIT | TX <n> <spacing_s> | GO [<state> <sleep_s>]
//   GET /val/burst?id=..&k=..&n=..&t=<unix>&ms=..&dur=..&ok=..      one per burst, as it is sent
//   GET /val/bye?id=..&state=..&sleep=..                             before going to sleep
//
// The buoy decides nothing about the result: it reports when each burst went out and what the
// module answered, and the PC matches that against what the Pluto heard.
// GO without arguments hands over to the state prepare_buoy stored (EEPROM addr 8). With no answer
// from the PC for VAL_TIMEOUT_MS it does the same on its own, so a closed buoy never sits on WiFi.
#include "val_mode.h"
#include "conf.h"
#include "logging.h"
#include "eeprom_store.h"
#include "power_sleep.h"
#include "sat_module.h"
#include "adc.h"
#include "wifi_http.h"
#include "secrets.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <RTClib.h>

String valServer = "";
int valPort = 8088;

extern int idBuoy;
extern RTC_DS3231 rtcExt;

static const uint32_t VAL_TIMEOUT_MS = 15UL * 60 * 1000;   // no answer from the PC this long -> hand over
static const int VAL_DEFAULT_SLEEP_S = 10;

static bool valWifi() {
  if (WiFi.status() == WL_CONNECTED) return true;
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  const uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) { delay(250); digitalWrite(LED_Y, !digitalRead(LED_Y)); }
  digitalWrite(LED_Y, LOW);
  return WiFi.status() == WL_CONNECTED;
}

// One GET to the PC; returns the body, or "" when there is no answer.
static String valGet(const String &pathAndQuery) {
  if (valServer.length() == 0 || !valWifi()) return "";
  HTTPClient http;
  http.setTimeout(4000);
  http.begin("http://" + valServer + ":" + String(valPort) + pathAndQuery);
  const int code = http.GET();
  String body = (code == 200) ? http.getString() : "";
  http.end();
  body.trim();
  return body;
}

static String q(const String &k, const String &v) { return "&" + k + "=" + v; }

static void valSleepInto(int state, int seconds) {
  if (state < ST_CONFIG || state > ST_FRM || state == ST_RELEASE) state = eepromReadValNext();
  if (seconds < 1) seconds = VAL_DEFAULT_SLEEP_S;
  valGet("/val/bye?id=" + String(idBuoy) + q("state", stateName(state)) + q("sleep", String(seconds)));
  writeLogFile("VAL: done, going to " + String(stateName(state)) + " in " + String(seconds) + " s");
  wifiShutdown();
  sleepSecondsAndGoTo(seconds, state);
}

// WiFi is OFF during the series: on a V1 its current peaks share the supply with the Arribada and chop
// every burst into 100-300 ms pieces (seen with the Pluto, 15 Oct 2026). At sea there is no WiFi while
// transmitting either, so this is also the honest condition. Results are reported once it is back on.
static void valBursts(int n, int spacingS) {
  writeLogFile("VAL: " + String(n) + " bursts every " + String(spacingS) + " s, WiFi off meanwhile");
  wifiShutdown();
  WiFi.mode(WIFI_OFF);
  delay(500);
  static String report[50];
  for (int k = 1; k <= n; k++) {
    const uint32_t t0 = millis();
    const uint32_t unixStart = rtcExt.now().unixtime();
    char payload[49];   // VAL marker, buoy, burst k of n, start time: recognisable in EmulSat and CLS
    snprintf(payload, sizeof(payload), "5A1A%02X%02X%02X%08lX0000000000000000000000000000", idBuoy & 0xFF, k & 0xFF, n & 0xFF, (unsigned long)unixStart);
    digitalWrite(LED_Y, HIGH);
    const bool ok = satModuleSendData(payload);
    digitalWrite(LED_Y, LOW);
    digitalWrite(ok ? LED_G : LED_R, HIGH); delay(150); digitalWrite(ok ? LED_G : LED_R, LOW);
    const uint32_t dur = millis() - t0;
    writeLogFile("VAL: burst " + String(k) + "/" + String(n) + (ok ? " accepted" : " REFUSED") + " in " + String(dur) + " ms");
    report[k - 1] = "/val/burst?id=" + String(idBuoy) + q("k", String(k)) + q("n", String(n)) + q("t", String(unixStart)) +
                    q("ms", String(t0)) + q("dur", String(dur)) + q("ok", ok ? "1" : "0");
    const int32_t wait = (int32_t)spacingS * 1000 - (int32_t)(millis() - t0);
    if (k < n && wait > 0) delay(wait);
  }
  // valGet brings the WiFi back; the first requests can fail while it reassociates, so each report retries.
  for (int k = 0; k < n; k++) {
    for (int attempt = 0; attempt < 5 && valGet(report[k]).length() == 0; attempt++) delay(1500);
  }
}

void runValidationMode() {
  writeLogFile("VAL: validation mode, server " + valServer + ":" + String(valPort) + ", then " + String(stateName(eepromReadValNext())));
  uint32_t lastAnswer = millis();
  while (millis() - lastAnswer < VAL_TIMEOUT_MS) {
    adcAcquireData(ADCreadHex);
    const String r = valGet("/val/poll?id=" + String(idBuoy) + q("mod", satModuleName()) + q("sat", satModuleGetID()) +
                            q("bat", String(Vin_ADC, 2)) + q("next", stateName(eepromReadValNext())) +
                            q("rssi", String(WiFi.RSSI())) + q("t", String(rtcExt.now().unixtime())));
    if (r.length() == 0) { delay(3000); continue; }            // no PC yet: keep asking
    lastAnswer = millis();
    if (r.startsWith("TX")) {
      int n = 10, s = 5;
      sscanf(r.c_str(), "TX %d %d", &n, &s);
      valBursts(constrain(n, 1, 50), constrain(s, 3, 120));
      lastAnswer = millis();
    } else if (r.startsWith("GO")) {
      int st = -1, sl = 0;
      sscanf(r.c_str(), "GO %d %d", &st, &sl);
      valSleepInto(st, sl);
    } else {
      delay(2000);                                              // WAIT
    }
  }
  writeLogFile("VAL: no answer from the PC for " + String(VAL_TIMEOUT_MS / 60000) + " min");
  valSleepInto(-1, VAL_DEFAULT_SLEEP_S);
}
