/*
 * Diesel Heater Fuel Pulse Monitor - Standalone Web Dashboard
 * ESP32 firmware
 *
 * Counts pump-drive pulses on a Chinese diesel air heater's fuel metering
 * pump, converts pulse count to volume using a calibrated mL-per-pulse
 * constant, computes instantaneous L/hr burn rate and a daily running
 * total (litres), and serves it all on its own built-in webpage - no
 * SensESP or SignalK server required.
 *
 * Connect to it at:  http://Heater.local   (or the IP printed on Serial)
 *
 * Hardware:
 *   - ESP32 dev board
 *   - PC817 opto-isolator tapped IN PARALLEL across the pump's switched
 *     12V/5V drive wire (never wired in series - the pump must keep
 *     working even if this sensor fails)
 *   - Opto LED side: pump wire -> 1k resistor -> opto pin1(anode),
 *     opto pin2(cathode) -> ground/return. 1N4148 anti-parallel across
 *     the LED for reverse-spike protection.
 *   - Opto transistor side: collector -> 3.3V through 10k pull-up,
 *     collector also -> ESP32 PULSE_PIN, emitter -> ESP32 GND.
 *   - Idle state is HIGH, each pump pulse drives it LOW -> interrupt on
 *     FALLING edge.
 *
 * Libraries required:
 *   - ArduinoJson by Benoit Blanchon (v6.x)
 *   - NMEA2000 by Timo Lappalainen (ttlappalainen/NMEA2000)
 *   - NMEA2000_esp32 by Timo Lappalainen (ttlappalainen/NMEA2000_esp32)
 *   - WiFi, WebServer, ESPmDNS, Preferences, time.h all ship with the
 *     ESP32 Arduino core, no extra install needed.
 *
 * CALIBRATION: You MUST set ML_PER_PULSE for your specific pump by
 * measuring actual output, not by trusting the nominal spec - see the
 * calibration procedure in the accompanying chat notes. Pump output
 * varies meaningfully between individual units.
 *
 * NMEA2000 fuel tank listening (Waveshare SN65HVD230 CAN transceiver):
 *   - Board VCC -> ESP32 3.3V, GND -> GND.
 *   - Board CTX -> ESP32 CAN_TX_PIN, CRX -> ESP32 CAN_RX_PIN (defined below).
 *   - CANH/CANL -> the NMEA2000 backbone, via a drop cable/T-connector.
 *     The bus is already powered and terminated by the boat's existing
 *     N2K network - this device just taps in, it does not power the bus.
 *   - The SN65HVD230 has no built-in 120ohm termination on most Waveshare
 *     boards, which is correct here since this device sits mid-network,
 *     not at a physical end of the backbone.
 *
 *   This device is a passive LISTENER, not a sender: it does not put
 *   anything new on the bus. It reads PGN 127505 (Fluid Level) messages
 *   that your boat's existing tank sender (a resistive/capacitive tank
 *   sensor with its own N2K gateway, or an MFD acting as a gateway) is
 *   already broadcasting, filters for the diesel tank instance/fluid
 *   type you configure below, and combines the reported tank level with
 *   the pump-pulse-derived burn rate to show estimated remaining runtime
 *   for the heater.
 *
 *   You will need to find your tank's N2K instance number - use an N2K
 *   diagnostic tool (e.g. Actisense NMEA Reader, CAN Reader app, or your
 *   MFD's network/device list) to see what instance and fluid type your
 *   tank sender uses, then set N2K_FUEL_TANK_INSTANCE below to match.
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <time.h>
#include <esp_task_wdt.h>

// ---------- NMEA2000 CAN pin config (must be defined before NMEA2000_CAN.h) ----------
#define ESP32_CAN_TX_PIN GPIO_NUM_5   // -> SN65HVD230 CTX (unused for listening, but the driver still wants it defined)
#define ESP32_CAN_RX_PIN GPIO_NUM_4   // -> SN65HVD230 CRX

#include <NMEA2000_CAN.h>   // auto-selects the ESP32 CAN driver using the pins above
#include <N2kMessages.h>
#include "secrets.h" // WIFI_SSID/WIFI_PASSWORD - see secrets.h.example

// ---------- USER CONFIG ----------
// Device name on the network. Reachable at http://Heater.local
// (also set as the WiFi/DHCP hostname, so it'll show as "Heater" in
// your router's client list too).
const char* DEVICE_NAME = "Heater";


// Calibrated volume delivered per pump pulse, in millilitres.
// MEASURE THIS for your own pump - see calibration notes. Typical dosing
// pumps on 5kW Chinese heaters deliver roughly 0.02-0.03 mL/pulse
// nominally, but individual units vary enough that the datasheet number
// should not be trusted for accurate totals.
const float ML_PER_PULSE = 0.025f;

const int PULSE_PIN = 27;                  // GPIO wired to opto-isolator collector (external 10k pull-up to 3.3V)
const unsigned long DEBOUNCE_US = 4000UL;  // 4ms - real pump pulses are far slower than this (max a few Hz)
const unsigned long PUBLISH_INTERVAL_MS = 2000UL; // how often to recompute rate / persist totals

const char* TIMEZONE = "PST8PDT,M3.2.0,M11.1.0"; // POSIX TZ string - edit for your location
const char* NTP_SERVER = "pool.ntp.org";

// Which N2K tank this is. Find these with an N2K diagnostic tool (Actisense
// NMEA Reader, a CAN Reader phone app, or your MFD's network device list) -
// look for PGN 127505 "Fluid Level" and note the Instance your diesel tank
// sender uses. Boats commonly have several tanks (fuel, fresh water, waste)
// each broadcasting their own instance, so this filter matters.
const uint8_t N2K_FUEL_TANK_INSTANCE = 0;

// If your tank sender reports FluidType other than "Fuel" (0) - e.g. some
// diesel installations get mislabeled - set this to match, or set
// FILTER_BY_FLUID_TYPE to false to accept any fluid type on the configured
// instance (useful for initial debugging).
const tN2kFluidType N2K_FUEL_TYPE = N2kft_Fuel;
const bool FILTER_BY_FLUID_TYPE = true;

// If no PGN127505 update for this tank is seen for this long, the dashboard
// flags the tank reading as stale rather than showing a frozen number.
const unsigned long TANK_STALE_MS = 30000UL;

// Push telemetry to the Victron dashboard board over UDP instead of it
// having to poll this board's HTTP /data endpoint. Plain unicast (not a
// subnet broadcast) since there's exactly one consumer - fire-and-forget,
// no TCP connection/socket lifecycle, so no more connect timeouts or
// occasional ECONNRESET on that side, and no HTTP server load here from
// being polled every few seconds. The /data endpoint stays too, still
// useful for checking this board directly in a browser.
IPAddress DASHBOARD_IP(192, 168, 8, 66);
const uint16_t TELEMETRY_UDP_PORT = 2000;
WiFiUDP telemetryUdp;

// ---- WiFi reliability ----
// If this board's WiFi ever drops and doesn't recover on its own, there
// was previously no way out other than someone noticing the dashboard's
// heater card had gone stale and power-cycling it. This actively retries
// a reconnect, and does a full reboot as a last resort if it's been down
// too long for a plain reconnect to be working - same pattern already
// applied to the Victron dashboard and icebox boards.
unsigned long wifiDownSince = 0;      // 0 = currently connected
unsigned long lastReconnectAttempt = 0;
const unsigned long WIFI_RECONNECT_RETRY_MS = 15000UL;  // don't hammer reconnect() more often than this
const unsigned long WIFI_FORCE_RESTART_MS   = 180000UL; // 3 min continuously down -> full reboot

void maintainWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    wifiDownSince = 0;
    return;
  }
  unsigned long now = millis();
  if (wifiDownSince == 0) {
    wifiDownSince = now;
    Serial.println("WiFi dropped - will attempt to reconnect");
  }
  if (now - wifiDownSince > WIFI_FORCE_RESTART_MS) {
    Serial.println("WiFi down for 3+ minutes - restarting");
    delay(200); // let the Serial line flush before reset
    ESP.restart();
  }
  if (now - lastReconnectAttempt > WIFI_RECONNECT_RETRY_MS) {
    lastReconnectAttempt = now;
    Serial.println("Attempting WiFi reconnect...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

// ---------- STATE ----------
Preferences prefs;
WebServer server(80);

// Latest fuel tank reading from the N2K bus (PGN 127505)
double tankLevelPercent   = -1.0;  // -1 = no reading yet
double tankCapacityLitres = -1.0;
unsigned long lastTankMsgMs = 0;
bool tankEverSeen = false;

// ---------------------------------------------------------------------
// Rolling 1-hour max tank level ("Fuel Level" on this board's own
// dashboard) - same bucketed-max approach used on the Victron dashboard
// for the same figure: smooths out normal sloshing under way, giving a
// steadier number than the raw instantaneous reading. This one stays
// local to this board's own page only - it is deliberately NOT included
// in broadcastTelemetry(), so it never gets pushed to the Victron
// dashboard.
// ---------------------------------------------------------------------
const unsigned long TANK_LEVEL_BUCKET_MS = 2UL * 60 * 1000UL; // 2 minutes/bucket
const int TANK_LEVEL_NUM_BUCKETS = 30;                          // 30 * 2 min = 1 hour

double tankLevelMaxPct[TANK_LEVEL_NUM_BUCKETS] = {0};
uint32_t tankLevelBucketEpoch[TANK_LEVEL_NUM_BUCKETS] = {0}; // 0 = never written

// Records one tank-level % sample into the rolling history. Only call
// this with fresh (non-stale) readings.
void recordTankLevelSample(double pct, unsigned long now) {
  uint32_t epoch = now / TANK_LEVEL_BUCKET_MS + 1; // +1: 0 means "never written"
  int idx = epoch % TANK_LEVEL_NUM_BUCKETS;
  if (tankLevelBucketEpoch[idx] != epoch) {
    tankLevelBucketEpoch[idx] = epoch;
    tankLevelMaxPct[idx] = pct;
  } else if (pct > tankLevelMaxPct[idx]) {
    tankLevelMaxPct[idx] = pct;
  }
}

// Returns the highest tank level % recorded in roughly the last hour,
// or -1 if no samples have been recorded yet.
double tankLevelMaxLast1h(unsigned long now) {
  uint32_t currentEpoch = now / TANK_LEVEL_BUCKET_MS + 1;
  double best = -1;
  for (int i = 0; i < TANK_LEVEL_NUM_BUCKETS; i++) {
    uint32_t epoch = tankLevelBucketEpoch[i];
    if (epoch == 0) continue; // never written
    if (currentEpoch - epoch >= (uint32_t)TANK_LEVEL_NUM_BUCKETS) continue; // outside the 1h window
    if (tankLevelMaxPct[i] > best) best = tankLevelMaxPct[i];
  }
  return best;
}

volatile uint32_t pulseCount = 0;
volatile unsigned long lastPulseMicros = 0;

uint32_t lastPublishedPulses = 0;
unsigned long lastPublishMs = 0;

double totalLitresLifetime = 0.0;
double totalLitresToday = 0.0;
int lastResetDay = -1;

double lastLitresPerHour = 0.0;
unsigned long lastPulseSeenMs = 0;

// ---------- ISR ----------
void IRAM_ATTR onPulse() {
  unsigned long now = micros();
  if (now - lastPulseMicros > DEBOUNCE_US) {
    pulseCount++;
    lastPulseMicros = now;
  }
}

// ---------- NMEA2000 ----------
// Called by the library for every message on the bus. We only care about
// PGN 127505 (Fluid Level), and only for the configured tank instance.
void HandleNMEA2000Msg(const tN2kMsg &N2kMsg) {
  if (N2kMsg.PGN != 127505L) return;

  unsigned char instance;
  tN2kFluidType fluidType;
  double level, capacity;

  if (!ParseN2kFluidLevel(N2kMsg, instance, fluidType, level, capacity)) return;
  if (instance != N2K_FUEL_TANK_INSTANCE) return;
  if (FILTER_BY_FLUID_TYPE && fluidType != N2K_FUEL_TYPE) return;

  tankLevelPercent = level;       // % full
  tankCapacityLitres = capacity;  // litres, full-tank capacity
  lastTankMsgMs = millis();
  tankEverSeen = true;
  recordTankLevelSample(level, lastTankMsgMs);
}

// Litres currently in the tank, or -1 if we don't have a valid reading yet.
double currentTankLitres() {
  if (!tankEverSeen || tankLevelPercent < 0 || tankCapacityLitres < 0) return -1.0;
  return tankCapacityLitres * (tankLevelPercent / 100.0);
}

bool tankDataIsStale() {
  if (!tankEverSeen) return true;
  return (millis() - lastTankMsgMs) > TANK_STALE_MS;
}

// ---------- Daily reset ----------
void checkMidnightReset() {
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  if (t.tm_year < 100) return; // time not synced yet

  if (lastResetDay == -1) {
    lastResetDay = t.tm_mday;
    return;
  }
  if (t.tm_mday != lastResetDay) {
    totalLitresToday = 0.0;
    lastResetDay = t.tm_mday;
    prefs.putFloat("today_l", 0.0f);
    Serial.println("Midnight reset: daily total cleared");
  }
}

// ---------- Web dashboard ----------
const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Diesel Heater Monitor</title>
<style>
  html { font-size: 32px; } /* 2x the 16px default - scales every rem-based size below with it */
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent: #3ddc84; --accent2: #ffb020; --blue: #5b9dff; --bad: #ff5c5c;
    --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 48px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0 0 40px 0; text-align: center; }
  .wrap { max-width: 960px; margin: 0 auto; }

  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 40px 44px; }
  .card h2 { margin: 0 0 4px 0; font-size: 1.05rem; display: flex; align-items: center; gap: 16px; }
  .dot { width: 18px; height: 18px; border-radius: 50%; background: var(--muted); display: inline-block; }
  .dot.ok { background: var(--accent); }
  .dot.stale { background: var(--bad); }
  .sub-line { color: var(--muted); font-size: 0.8rem; margin-bottom: 28px; }
  .rows { display: grid; grid-template-columns: 1fr auto; row-gap: 20px; column-gap: 24px; }
  .rows .label { color: var(--muted); font-size: 0.9rem; }
  .rows .value { font-weight: 600; font-size: 1rem; text-align: right; font-variant-numeric: tabular-nums; }
  .value.highlight-current {
    font-size: 1.3rem; font-weight: 700; color: var(--accent2);
    background: rgba(255,176,32,0.12); padding: 6px 20px; border-radius: 16px;
  }
  .footer { text-align: center; color: var(--muted); font-size: 0.75rem; margin-top: 48px; }
</style>
</head>
<body>
<div class="wrap">
  <h1>&#128293; Diesel Heater Monitor</h1>

  <div class="card">
    <h2><span class="dot" id="statusDot"></span>Heater</h2>
    <div class="sub-line" id="statusText">Loading&hellip;</div>
    <div class="rows">
      <div class="label">Burn rate</div><div class="value highlight-current" id="rate">&mdash;</div>
      <div class="label">Used today</div><div class="value" id="today">&mdash;</div>
      <div class="label">Lifetime used</div><div class="value" id="total">&mdash;</div>
      <div class="label">Tank level</div><div class="value" id="tankPct">&mdash;</div>
      <div class="label">Fuel remaining</div><div class="value" id="tankLitres">&mdash;</div>
      <div class="label">Fuel Level</div><div class="value" id="fuelLevel">&mdash;</div>
      <div class="label">Pulses</div><div class="value" id="pulses">&mdash;</div>
      <div class="label">Wi-Fi signal</div><div class="value" id="rssi">&mdash;</div>
    </div>
  </div>

  <div class="footer">Auto-refreshing every 2s &middot; <span id="sys-stats">uptime &mdash;</span></div>
</div>

<script>
  function fmt(n, digits) {
    return Number(n).toFixed(digits);
  }

  function fmtUptime(seconds) {
    const d = Math.floor(seconds / 86400);
    const h = Math.floor((seconds % 86400) / 3600);
    const m = Math.floor((seconds % 3600) / 60);
    if (d > 0) return d + "d " + h + "h";
    if (h > 0) return h + "h " + m + "m";
    return m + "m";
  }

  async function refresh() {
    try {
      const res = await fetch('/data');
      if (!res.ok) throw new Error('bad response');
      const d = await res.json();

      document.getElementById('rate').textContent = fmt(d.rate_lph, 2) + ' L/hr';
      document.getElementById('today').textContent = fmt(d.today_l, 3) + ' L';
      document.getElementById('total').textContent = fmt(d.total_l, 3) + ' L';
      document.getElementById('pulses').textContent = d.pulses;
      document.getElementById('rssi').textContent = d.rssi + ' dBm';
      document.getElementById('sys-stats').textContent = 'uptime ' + fmtUptime(d.uptime_s);

      const tankPctEl = document.getElementById('tankPct');
      const tankLitresEl = document.getElementById('tankLitres');
      const fuelLevelEl = document.getElementById('fuelLevel');

      if (!d.tank_seen) {
        tankPctEl.textContent = 'no data';
        tankLitresEl.textContent = 'no data';
        fuelLevelEl.textContent = 'no data';
      } else {
        tankPctEl.textContent = fmt(d.tank_pct, 0) + '%' + (d.tank_stale ? ' (stale)' : '');
        tankLitresEl.textContent = fmt(d.tank_litres, 1) + ' L' + (d.tank_stale ? ' (stale)' : '');
        fuelLevelEl.textContent = (d.tank_pct_max_1h === null) ? '--' : fmt(d.tank_pct_max_1h, 0) + '%';
      }

      const dot = document.getElementById('statusDot');
      dot.classList.add('ok');
      dot.classList.remove('stale');
      document.getElementById('statusText').textContent = 'Live';
    } catch (e) {
      const dot = document.getElementById('statusDot');
      dot.classList.remove('ok');
      dot.classList.add('stale');
      document.getElementById('statusText').textContent = 'Connection lost - retrying...';
    }
  }

  refresh();
  setInterval(refresh, 2000);
</script>
</body>
</html>
)HTML";

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleData() {
  StaticJsonDocument<384> doc;
  noInterrupts();
  uint32_t currentPulses = pulseCount;
  interrupts();

  doc["rate_lph"]  = lastLitresPerHour;
  doc["today_l"]   = totalLitresToday;
  doc["total_l"]   = totalLitresLifetime;
  doc["pulses"]    = currentPulses;
  doc["uptime_s"]  = millis() / 1000;
  doc["rssi"]      = WiFi.RSSI();

  double tankLitres = currentTankLitres();
  bool stale = tankDataIsStale();
  doc["tank_seen"]      = tankEverSeen;
  doc["tank_stale"]     = stale;
  doc["tank_pct"]       = tankLevelPercent;
  doc["tank_litres"]    = tankLitres;
  doc["tank_capacity_l"] = tankCapacityLitres;

  // "Fuel Level" on this board's own dashboard - highest tank % seen in
  // the last hour. This board's page only; deliberately not part of
  // broadcastTelemetry() below.
  double maxPct = tankLevelMaxLast1h(millis());
  if (maxPct >= 0) {
    doc["tank_pct_max_1h"] = maxPct;
  } else {
    doc["tank_pct_max_1h"] = (char*)nullptr; // JSON null
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

// Pushed to the dashboard every PUBLISH_INTERVAL_MS (see loop()) - same
// fields it was previously scraping out of /data's JSON, trimmed to just
// what it actually uses (no uptime_s/rssi/tank_litres/tank_pct_max_1h -
// those are only ever for this board's own web page - tank_pct_max_1h
// ["Fuel Level"] in particular is deliberately kept local and never
// broadcast - and there's no reason to grow every UDP packet with fields
// nobody on the other end reads).
void broadcastTelemetry() {
  StaticJsonDocument<256> doc;
  noInterrupts();
  uint32_t currentPulses = pulseCount;
  interrupts();

  doc["rate_lph"] = lastLitresPerHour;
  doc["today_l"]  = totalLitresToday;
  doc["total_l"]  = totalLitresLifetime;
  doc["pulses"]   = currentPulses;
  doc["tank_seen"]        = tankEverSeen;
  doc["tank_stale"]       = tankDataIsStale();
  doc["tank_pct"]         = tankLevelPercent;
  doc["tank_capacity_l"]  = tankCapacityLitres;

  String out;
  serializeJson(doc, out);
  telemetryUdp.beginPacket(DASHBOARD_IP, TELEMETRY_UDP_PORT);
  telemetryUdp.print(out);
  telemetryUdp.endPacket();
}

void setup() {
  Serial.begin(115200);
  pinMode(PULSE_PIN, INPUT); // external 10k pull-up on the opto collector
  attachInterrupt(digitalPinToInterrupt(PULSE_PIN), onPulse, FALLING);

  prefs.begin("heater", false);
  totalLitresLifetime = prefs.getFloat("total_l", 0.0f);
  totalLitresToday = prefs.getFloat("today_l", 0.0f);

  WiFi.setHostname(DEVICE_NAME);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  // Bounded wait, not an infinite loop - if the router isn't up yet,
  // reboot and try the whole boot sequence again rather than hanging
  // forever with nothing running (same fix applied to the other boards).
  const unsigned long WIFI_CONNECT_TIMEOUT_MS = 60000UL;
  unsigned long wifiWaitStart = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - wifiWaitStart > WIFI_CONNECT_TIMEOUT_MS) {
      Serial.println("\nWiFi didn't connect within 60s - restarting to retry.");
      delay(200);
      ESP.restart();
    }
    delay(500);
    Serial.print(".");
  }
  Serial.println(" connected");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  if (MDNS.begin(DEVICE_NAME)) {
    Serial.printf("mDNS responder started: http://%s.local\n", DEVICE_NAME);
    MDNS.addService("http", "tcp", 80);
  } else {
    Serial.println("mDNS setup failed");
  }

  configTzTime(TIMEZONE, NTP_SERVER);

  // ---- NMEA2000 setup (listen-only) ----
  // ListenOnly mode never transmits or claims a bus address - this device
  // is purely passive, which is appropriate since it's not a certified N2K
  // product and shouldn't put anything on the bus.
  NMEA2000.SetMsgHandler(HandleNMEA2000Msg);
  NMEA2000.SetMode(tNMEA2000::N2km_ListenOnly);
  NMEA2000.EnableForward(false); // don't echo bus traffic to Serial
  NMEA2000.Open();

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("Web server started");

  telemetryUdp.begin(0); // ephemeral local port; we only ever send
  Serial.printf("Telemetry UDP -> %s:%u every %lus\n",
                DASHBOARD_IP.toString().c_str(), TELEMETRY_UDP_PORT, PUBLISH_INTERVAL_MS / 1000);

  // ---- Task watchdog: auto-reboot if loop() ever gets stuck ----
  // Same reasoning as the other boards: if a single pass through loop()
  // ever takes longer than this, something's genuinely wedged, and this
  // forces a reboot rather than needing someone to notice and power-cycle
  // it. 20s is generous next to anything this loop should normally take.
  //
  // Uses the older, simpler two-argument esp_task_wdt_init(seconds, panic)
  // API rather than the newer esp_task_wdt_config_t struct form (which
  // doesn't exist before arduino-esp32 3.x) - this project deliberately
  // pins the older espressif32 @ 6.9.0 platform (see platformio.ini, kept
  // separate from the Victron dashboard/icebox boards specifically so the
  // NMEA2000 library stack isn't put at risk by a core upgrade), and the
  // watchdog API differs between the two. Note the units: this older
  // signature takes the timeout in seconds, not milliseconds.
  esp_task_wdt_init(20, true); // 20 second timeout, panic=true (triggers reboot)
  esp_task_wdt_add(NULL);
  Serial.println("Task watchdog armed (20s).");
}

void loop() {
  esp_task_wdt_reset(); // feed the watchdog - must happen every pass through loop()
  maintainWiFi();
  server.handleClient();
  checkMidnightReset();

  NMEA2000.ParseMessages(); // pumps incoming CAN frames through HandleNMEA2000Msg

  unsigned long nowMs = millis();

  if (nowMs - lastPublishMs >= PUBLISH_INTERVAL_MS) {
    noInterrupts();
    uint32_t currentPulses = pulseCount;
    interrupts();

    uint32_t newPulses = currentPulses - lastPublishedPulses;
    lastPublishedPulses = currentPulses;

    double elapsedS = (nowMs - lastPublishMs) / 1000.0;
    lastPublishMs = nowMs;

    double mlThisPeriod = newPulses * ML_PER_PULSE;
    double litresThisPeriod = mlThisPeriod / 1000.0;

    totalLitresLifetime += litresThisPeriod;
    totalLitresToday += litresThisPeriod;

    lastLitresPerHour = (elapsedS > 0) ? (litresThisPeriod / elapsedS) * 3600.0 : 0.0;

    // Persist so a reboot or power cut doesn't lose the running totals -
    // but only when something actually changed (the heater's actually
    // running and pulses came in this period). Writing an unchanged
    // value to flash every 2s forever, whether the heater's on or not,
    // buys nothing (there's nothing new to protect against losing) and
    // adds up to a lot of pointless flash wear over months/years of
    // mostly-idle time.
    if (newPulses > 0) {
      prefs.putFloat("total_l", totalLitresLifetime);
      prefs.putFloat("today_l", totalLitresToday);
    }

    Serial.printf("Pulses: %u total, +%u this period | %.3f L/hr | today %.3f L | lifetime %.3f L\n",
                  currentPulses, newPulses, lastLitresPerHour, totalLitresToday, totalLitresLifetime);

    broadcastTelemetry();
  }
}
