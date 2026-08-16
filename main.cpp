/*
 * Diesel Heater Fuel Pulse Monitor - Standalone Web Dashboard
 * ESP32 firmware
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>
#include <esp_task_wdt.h>

// ---------- NMEA2000 CAN pin config ----------
#define ESP32_CAN_TX_PIN GPIO_NUM_5   // -> SN65HVD230 CTX
#define ESP32_CAN_RX_PIN GPIO_NUM_4   // -> SN65HVD230 CRX

#include <NMEA2000_CAN.h>
#include <N2kMessages.h>
#include "secrets.h"

// ---------- USER CONFIG ----------
const char* DEVICE_NAME = "Heater";
const float ML_PER_PULSE = 0.022f;

const int PULSE_PIN = 27;                  
const unsigned long DEBOUNCE_US = 4000UL;  
const unsigned long PUBLISH_INTERVAL_MS = 2000UL; 

// POSIX TZ string for BC Pacific Time (PT): fixed UTC-7 offset, no seasonal clock switches
const char* TIMEZONE = "PST7";

// UDP 10110 NMEA 0183 GPS listener config
const uint16_t NMEA_UDP_PORT = 10110;
WiFiUDP nmeaUdp;
char nmeaBuffer[256];
bool timeSyncedWithGPS = false;

// N2K Fuel Tank Config
const uint8_t N2K_FUEL_TANK_INSTANCE = 0;
const tN2kFluidType N2K_FUEL_TYPE = N2kft_Fuel;
const bool FILTER_BY_FLUID_TYPE = true;
const unsigned long TANK_STALE_MS = 30000UL;

// Telemetry UDP push to Victron dashboard
IPAddress DASHBOARD_IP(192, 168, 8, 66);
const uint16_t TELEMETRY_UDP_PORT = 2000;
WiFiUDP telemetryUdp;

// ---- WiFi reliability ----
unsigned long wifiDownSince = 0;      
unsigned long lastReconnectAttempt = 0;
const unsigned long WIFI_RECONNECT_RETRY_MS = 15000UL;  
const unsigned long WIFI_FORCE_RESTART_MS   = 180000UL; 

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
    delay(200); 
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

double tankLevelPercent   = -1.0;  
double tankCapacityLitres = -1.0;
unsigned long lastTankMsgMs = 0;
bool tankEverSeen = false;

const unsigned long TANK_LEVEL_BUCKET_MS = 2UL * 60 * 1000UL; 
const int TANK_LEVEL_NUM_BUCKETS = 30;                         

double tankLevelMaxPct[TANK_LEVEL_NUM_BUCKETS] = {0};
uint32_t tankLevelBucketEpoch[TANK_LEVEL_NUM_BUCKETS] = {0}; 

// ---------- 24-HOUR HISTORY BUFFERS ----------
const int HISTORY_SIZE = 288; // 288 samples @ 5-min intervals = 24 Hours
float historyBuffer[HISTORY_SIZE] = {0.0f};
int historyHead = 0;
int historyCount = 0;

float fuelHistoryBuffer[HISTORY_SIZE] = {0.0f};
int fuelHistoryHead = 0;
int fuelHistoryCount = 0;

// ---------- 30-DAY DAILY USAGE BUFFERS ----------
const int TODAY_HISTORY_SIZE = 30;
float todayHistoryBuffer[TODAY_HISTORY_SIZE] = {0.0f};
int todayHistoryHead = 0;
int todayHistoryCount = 0;

void recordTodayHistorySample(float litres) {
  todayHistoryBuffer[todayHistoryHead] = litres;
  todayHistoryHead = (todayHistoryHead + 1) % TODAY_HISTORY_SIZE;
  if (todayHistoryCount < TODAY_HISTORY_SIZE) todayHistoryCount++;
}



// Endpoint returning the 30-day data array
void handleTodayHistory() {
  DynamicJsonDocument doc(1024);
  JsonArray arr = doc.to<JsonArray>();

  for (int i = 0; i < todayHistoryCount; i++) {
    int idx = (todayHistoryHead - todayHistoryCount + i + TODAY_HISTORY_SIZE) % TODAY_HISTORY_SIZE;
    arr.add(todayHistoryBuffer[idx]);
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

unsigned long lastHistorySampleMs = 0;
const unsigned long HISTORY_SAMPLE_INTERVAL_MS = 300000UL; // 5 minutes

void recordHistorySample(float lph) {
  historyBuffer[historyHead] = lph;
  historyHead = (historyHead + 1) % HISTORY_SIZE;
  if (historyCount < HISTORY_SIZE) historyCount++;
}

void recordFuelHistorySample(float pct) {
  fuelHistoryBuffer[fuelHistoryHead] = pct;
  fuelHistoryHead = (fuelHistoryHead + 1) % HISTORY_SIZE;
  if (fuelHistoryCount < HISTORY_SIZE) fuelHistoryCount++;
}

void recordTankLevelSample(double pct, unsigned long now) {
  uint32_t epoch = now / TANK_LEVEL_BUCKET_MS + 1; 
  int idx = epoch % TANK_LEVEL_NUM_BUCKETS;
  if (tankLevelBucketEpoch[idx] != epoch) {
    tankLevelBucketEpoch[idx] = epoch;
    tankLevelMaxPct[idx] = pct;
  } else if (pct > tankLevelMaxPct[idx]) {
    tankLevelMaxPct[idx] = pct;
  }
}

double tankLevelMaxLast1h(unsigned long now) {
  uint32_t currentEpoch = now / TANK_LEVEL_BUCKET_MS + 1;
  double best = -1;
  for (int i = 0; i < TANK_LEVEL_NUM_BUCKETS; i++) {
    uint32_t epoch = tankLevelBucketEpoch[i];
    if (epoch == 0) continue; 
    if (currentEpoch - epoch >= (uint32_t)TANK_LEVEL_NUM_BUCKETS) continue; 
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

void checkMidnightReset() {
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  if (t.tm_year < 100) return;

  if (lastResetDay == -1) {
    lastResetDay = t.tm_mday;
    return;
  }
  if (t.tm_mday != lastResetDay) {
    recordTodayHistorySample((float)totalLitresToday);
    
    totalLitresToday = 0.0;
    lastResetDay = t.tm_mday;
    prefs.putFloat("today_l", 0.0f);
    Serial.println("Midnight reset: daily total cleared and saved to 30-day history");
  }
}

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

// Convert UTC date/time fields directly to a Unix epoch
time_t utcToEpoch(int year, int month, int day, int hour, int min, int sec) {
  if (month <= 2) {
    year -= 1;
    month += 12;
  }
  long days = (365L * year) + (year / 4) - (year / 100) + (year / 400) 
            + (306L * (month + 1) / 10) + day - 719591L;
  return (time_t)((days * 86400L) + (hour * 3600L) + (min * 60L) + sec);
}

// ---------- NMEA 0183 GPS UDP PARSER ----------
void processNmeaSentence(const char* sentence) {
  if (strncmp(sentence + 3, "RMC", 3) == 0) {
    char status = ',';
    int hours = -1, mins = -1, secs = -1, day = -1, month = -1, year = -1;
    
    const char* p = sentence;
    int field = 0;
    while (*p && field < 10) {
      if (*p == ',') {
        field++;
        p++;
        if (field == 1 && *p != ',') {
          sscanf(p, "%2d%2d%2d", &hours, &mins, &secs);
        } else if (field == 2) {
          status = *p;
        } else if (field == 9 && *p != ',') {
          sscanf(p, "%2d%2d%2d", &day, &month, &year);
          year += 2000;
        }
      } else {
        p++;
      }
    }

    if (status == 'A' && hours >= 0 && day > 0) {
      time_t epoch = utcToEpoch(year, month, day, hours, mins, secs);
      struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
      settimeofday(&tv, NULL);
      timeSyncedWithGPS = true;
    }
  } else if (strncmp(sentence + 3, "ZDA", 3) == 0) {
    int hours = -1, mins = -1, secs = -1, day = -1, month = -1, year = -1;
    sscanf(sentence, "%*[^,],%2d%2d%2d.%*d,%d,%d,%d", &hours, &mins, &secs, &day, &month, &year);

    if (hours >= 0 && day > 0 && year > 2000) {
      time_t epoch = utcToEpoch(year, month, day, hours, mins, secs);
      struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
      settimeofday(&tv, NULL);
      timeSyncedWithGPS = true;
    }
  }
}

void processGpsUdp() {
  int packetSize = nmeaUdp.parsePacket();
  if (packetSize > 0) {
    int len = nmeaUdp.read(nmeaBuffer, sizeof(nmeaBuffer) - 1);
    if (len > 0) {
      nmeaBuffer[len] = '\0';
      char* line = strtok(nmeaBuffer, "\r\n");
      while (line != NULL) {
        if (line[0] == '$') {
          processNmeaSentence(line);
        }
        line = strtok(NULL, "\r\n");
      }
    }
  }
}

// ---------- NMEA2000 ----------
void HandleNMEA2000Msg(const tN2kMsg &N2kMsg) {
  if (N2kMsg.PGN != 127505L) return;

  unsigned char instance;
  tN2kFluidType fluidType;
  double level, capacity;

  if (!ParseN2kFluidLevel(N2kMsg, instance, fluidType, level, capacity)) return;
  if (instance != N2K_FUEL_TANK_INSTANCE) return;
  if (FILTER_BY_FLUID_TYPE && fluidType != N2K_FUEL_TYPE) return;

  tankLevelPercent = level;       
  tankCapacityLitres = capacity;  
  lastTankMsgMs = millis();
  tankEverSeen = true;
  recordTankLevelSample(level, lastTankMsgMs);
}

double currentTankLitres() {
  if (!tankEverSeen || tankLevelPercent < 0 || tankCapacityLitres < 0) return -1.0;
  return tankCapacityLitres * (tankLevelPercent / 100.0);
}

bool tankDataIsStale() {
  if (!tankEverSeen) return true;
  return (millis() - lastTankMsgMs) > TANK_STALE_MS;
}


// ---------- Web Dashboard (Main) ----------
const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Diesel Heater Monitor</title>
<style>
  html { font-size: 32px; }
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
  .rows .label a, .rows .label a:visited, .rows .label a:hover, .rows .label a:active {
    color: inherit;
    text-decoration: none;
    cursor: pointer;
  }
  .rows .value { font-weight: 600; font-size: 1rem; text-align: right; font-variant-numeric: tabular-nums; }
  .value.rate-accent {
    color: var(--accent);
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
      <div class="label"><a href="/graph">Burn rate</a></div><div class="value rate-accent" id="rate">&mdash;</div>
      <div class="label"><a href="/today-graph">Used today</a></div><div class="value" id="today">&mdash;</div>
      <div class="label">Lifetime used</div><div class="value" id="total">&mdash;</div>
      <div class="label">Tank level</div><div class="value" id="tankPct">&mdash;</div>
      <div class="label">Liters (Max)</div><div class="value" id="tankLitres">&mdash;</div>
      <div class="label"><a href="/fuel-graph">Fuel Level (Max)</a></div><div class="value" id="fuelLevel">&mdash;</div>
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
      
      let sysStatsText = 'uptime ' + fmtUptime(d.uptime_s);
      if (d.time_str) {
        sysStatsText += ' \u00B7 ' + d.time_str;
      }
      document.getElementById('sys-stats').textContent = sysStatsText;

      const tankPctEl = document.getElementById('tankPct');
      const tankLitresEl = document.getElementById('tankLitres');
      const fuelLevelEl = document.getElementById('fuelLevel');

      if (!d.tank_seen) {
        tankPctEl.textContent = 'no data';
        tankLitresEl.textContent = 'no data';
        fuelLevelEl.textContent = 'no data';
      } else {
        tankPctEl.textContent = fmt(d.tank_pct, 0) + '%' + (d.tank_stale ? ' (stale)' : '');
        tankLitresEl.textContent = (d.tank_litres_max_1h === null) ? '--' : fmt(d.tank_litres_max_1h, 1) + ' L' + (d.tank_stale ? ' (stale)' : '');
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

// ---------- Web Dashboard (24-Hour Burn Rate Graph Page) ----------
const char GRAPH_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Burn Rate History</title>
<style>
  html { font-size: 32px; }
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent: #3ddc84; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 48px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0 0 20px 0; text-align: center; }
  .wrap { max-width: 960px; margin: 0 auto; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 40px 44px; }
  .back-btn {
    display: inline-block; margin-bottom: 24px; color: var(--muted);
    text-decoration: none; font-size: 0.8rem;
  }
  .back-btn:hover, .back-btn:visited, .back-btn:active { color: var(--text); text-decoration: none; }
  canvas { width: 100%; height: 350px; display: block; margin-top: 20px; }
  .info { color: var(--muted); font-size: 0.75rem; text-align: center; margin-top: 16px; }
</style>
</head>
<body>
<div class="wrap">
  <a href="/" class="back-btn">&larr; Back to Dashboard</a>
  <h1>24-Hour Burn Rate (L/hr)</h1>
  <div class="card">
    <canvas id="chart"></canvas>
    <div class="info" id="status">Loading graph history&hellip;</div>
  </div>
</div>

<script>
  async function drawGraph() {
    try {
      const res = await fetch('/history');
      if (!res.ok) throw new Error('Failed to load history');
      const history = await res.json();
      
      const canvas = document.getElementById('chart');
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      canvas.width = rect.width * dpr;
      canvas.height = rect.height * dpr;
      
      const ctx = canvas.getContext('2d');
      ctx.scale(dpr, dpr);
      
      const w = rect.width;
      const h = rect.height;
      const padding = 40;
      
      ctx.clearRect(0, 0, w, h);
      
      if (!history || history.length === 0) {
        document.getElementById('status').textContent = 'No historical data recorded yet.';
        return;
      }

      let maxVal = Math.max(...history, 0.5); 
      maxVal = Math.ceil(maxVal * 10) / 10;   

      // Grid lines
      ctx.strokeStyle = '#24384a';
      ctx.lineWidth = 1;
      ctx.fillStyle = '#8ea0b3';
      ctx.font = '12px sans-serif';
      
      const steps = 4;
      for (let i = 0; i <= steps; i++) {
        const y = padding + (h - 2 * padding) * (1 - i / steps);
        const val = (maxVal * (i / steps)).toFixed(2);
        ctx.beginPath();
        ctx.moveTo(padding, y);
        ctx.lineTo(w - padding, y);
        ctx.stroke();
        ctx.fillText(val, 5, y + 4);
      }

      // Plot data
      ctx.beginPath();
      ctx.strokeStyle = '#3ddc84';
      ctx.lineWidth = 3;

      const stepX = (w - 2 * padding) / (history.length - 1 || 1);
      
      history.forEach((val, i) => {
        const x = padding + i * stepX;
        const normY = val / maxVal;
        const y = (h - padding) - normY * (h - 2 * padding);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();

      // Time axis labels
      ctx.fillText('-24h', padding, h - 10);
      ctx.fillText('-12h', w / 2 - 12, h - 10);
      ctx.fillText('Now', w - padding - 20, h - 10);

      document.getElementById('status').textContent = `Showing last ${history.length} samples (5-min intervals)`;
    } catch (e) {
      document.getElementById('status').textContent = 'Error loading history data.';
    }
  }

  drawGraph();
  setInterval(drawGraph, 60000); // refresh every minute
</script>
</body>
</html>
)HTML";

// ---------- Web Dashboard (24-Hour Fuel Level Graph Page) ----------
const char FUEL_GRAPH_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Fuel Level History</title>
<style>
  html { font-size: 32px; }
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --blue: #5b9dff; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 48px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0 0 20px 0; text-align: center; }
  .wrap { max-width: 960px; margin: 0 auto; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 40px 44px; }
  .back-btn {
    display: inline-block; margin-bottom: 24px; color: var(--muted);
    text-decoration: none; font-size: 0.8rem;
  }
  .back-btn:hover, .back-btn:visited, .back-btn:active { color: var(--text); text-decoration: none; }
  canvas { width: 100%; height: 350px; display: block; margin-top: 20px; }
  .info { color: var(--muted); font-size: 0.75rem; text-align: center; margin-top: 16px; }
</style>
</head>
<body>
<div class="wrap">
  <a href="/" class="back-btn">&larr; Back to Dashboard</a>
  <h1>24-Hour Fuel Level (%)</h1>
  <div class="card">
    <canvas id="chart"></canvas>
    <div class="info" id="status">Loading fuel level history&hellip;</div>
  </div>
</div>

<script>
  async function drawFuelGraph() {
    try {
      const res = await fetch('/fuel-history');
      if (!res.ok) throw new Error('Failed to load fuel history');
      const history = await res.json();
      
      const canvas = document.getElementById('chart');
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      canvas.width = rect.width * dpr;
      canvas.height = rect.height * dpr;
      
      const ctx = canvas.getContext('2d');
      ctx.scale(dpr, dpr);
      
      const w = rect.width;
      const h = rect.height;
      const padding = 40;
      
      ctx.clearRect(0, 0, w, h);
      
      if (!history || history.length === 0) {
        document.getElementById('status').textContent = 'No historical fuel data recorded yet.';
        return;
      }

      const maxVal = 100; // Fuel level percentage fixed scale

      // Grid lines
      ctx.strokeStyle = '#24384a';
      ctx.lineWidth = 1;
      ctx.fillStyle = '#8ea0b3';
      ctx.font = '12px sans-serif';
      
      const steps = 4;
      for (let i = 0; i <= steps; i++) {
        const y = padding + (h - 2 * padding) * (1 - i / steps);
        const val = Math.round(maxVal * (i / steps)) + '%';
        ctx.beginPath();
        ctx.moveTo(padding, y);
        ctx.lineTo(w - padding, y);
        ctx.stroke();
        ctx.fillText(val, 5, y + 4);
      }

      // Plot data
      ctx.beginPath();
      ctx.strokeStyle = '#5b9dff';
      ctx.lineWidth = 3;

      const stepX = (w - 2 * padding) / (history.length - 1 || 1);
      
      history.forEach((val, i) => {
        const x = padding + i * stepX;
        const normY = Math.max(0, Math.min(100, val)) / maxVal;
        const y = (h - padding) - normY * (h - 2 * padding);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();

      // Time axis labels
      ctx.fillText('-24h', padding, h - 10);
      ctx.fillText('-12h', w / 2 - 12, h - 10);
      ctx.fillText('Now', w - padding - 20, h - 10);

      document.getElementById('status').textContent = `Showing last ${history.length} samples (5-min intervals)`;
    } catch (e) {
      document.getElementById('status').textContent = 'Error loading fuel history data.';
    }
  }

  drawFuelGraph();
  setInterval(drawFuelGraph, 60000); // refresh every minute
</script>
</body>
</html>
)HTML";

const char TODAY_GRAPH_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>30-Day Daily Usage History</title>
<style>
  html { font-size: 32px; }
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent2: #ffb020; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 48px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0 0 20px 0; text-align: center; }
  .wrap { max-width: 960px; margin: 0 auto; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 40px 44px; }
  .back-btn {
    display: inline-block; margin-bottom: 24px; color: var(--muted);
    text-decoration: none; font-size: 0.8rem;
  }
  .back-btn:hover, .back-btn:visited, .back-btn:active { color: var(--text); text-decoration: none; }
  canvas { width: 100%; height: 350px; display: block; margin-top: 20px; }
  .info { color: var(--muted); font-size: 0.75rem; text-align: center; margin-top: 16px; }
</style>
</head>
<body>
<div class="wrap">
  <a href="/" class="back-btn">&larr; Back to Dashboard</a>
  <h1>30-Day Max Daily Consumption (Liters)</h1>
  <div class="card">
    <canvas id="chart"></canvas>
    <div class="info" id="status">Loading daily history&hellip;</div>
  </div>
</div>

<script>
  async function drawTodayGraph() {
    try {
      const res = await fetch('/today-history');
      if (!res.ok) throw new Error('Failed to load today history');
      const history = await res.json();
      
      const canvas = document.getElementById('chart');
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      canvas.width = rect.width * dpr;
      canvas.height = rect.height * dpr;
      
      const ctx = canvas.getContext('2d');
      ctx.scale(dpr, dpr);
      
      const w = rect.width;
      const h = rect.height;
      const padding = 40;
      
      ctx.clearRect(0, 0, w, h);
      
      if (!history || history.length === 0) {
        document.getElementById('status').textContent = 'No 30-day historical usage recorded yet.';
        return;
      }

      let maxVal = Math.max(...history, 1.0); 
      maxVal = Math.ceil(maxVal);   

      ctx.strokeStyle = '#24384a';
      ctx.lineWidth = 1;
      ctx.fillStyle = '#8ea0b3';
      ctx.font = '12px sans-serif';
      
      const steps = 4;
      for (let i = 0; i <= steps; i++) {
        const y = padding + (h - 2 * padding) * (1 - i / steps);
        const val = (maxVal * (i / steps)).toFixed(1) + ' L';
        ctx.beginPath();
        ctx.moveTo(padding, y);
        ctx.lineTo(w - padding, y);
        ctx.stroke();
        ctx.fillText(val, 5, y + 4);
      }

      ctx.beginPath();
      ctx.strokeStyle = '#ffb020';
      ctx.lineWidth = 3;

      const stepX = (w - 2 * padding) / (history.length - 1 || 1);
      
      history.forEach((val, i) => {
        const x = padding + i * stepX;
        const normY = val / maxVal;
        const y = (h - padding) - normY * (h - 2 * padding);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();

      ctx.fillText('-30d', padding, h - 10);
      ctx.fillText('-15d', w / 2 - 12, h - 10);
      ctx.fillText('Yesterday', w - padding - 40, h - 10);

      document.getElementById('status').textContent = `Showing last ${history.length} days of daily consumption`;
    } catch (e) {
      document.getElementById('status').textContent = 'Error loading 30-day history data.';
    }
  }

  drawTodayGraph();
</script>
</body>
</html>
)HTML";

void handleTodayGraph() {
  server.send_P(200, "text/html", TODAY_GRAPH_HTML);
}

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleGraph() {
  server.send_P(200, "text/html", GRAPH_HTML);
}

void handleFuelGraph() {
  server.send_P(200, "text/html", FUEL_GRAPH_HTML);
}

void handleHistory() {
  DynamicJsonDocument doc(4096);
  JsonArray arr = doc.to<JsonArray>();

  for (int i = 0; i < historyCount; i++) {
    int idx = (historyHead - historyCount + i + HISTORY_SIZE) % HISTORY_SIZE;
    arr.add(historyBuffer[idx]);
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleFuelHistory() {
  DynamicJsonDocument doc(4096);
  JsonArray arr = doc.to<JsonArray>();

  for (int i = 0; i < fuelHistoryCount; i++) {
    int idx = (fuelHistoryHead - fuelHistoryCount + i + HISTORY_SIZE) % HISTORY_SIZE;
    arr.add(fuelHistoryBuffer[idx]);
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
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

  if (timeSyncedWithGPS) {
    time_t now = time(nullptr);
    struct tm t;
    localtime_r(&now, &t);
    char timeBuf[16];
    snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d", t.tm_hour, t.tm_min, t.tm_sec);
    doc["time_str"] = timeBuf;
  } else {
    doc["time_str"] = (char*)nullptr;
  }

  double tankLitres = currentTankLitres();
  bool stale = tankDataIsStale();
  doc["tank_seen"]       = tankEverSeen;
  doc["tank_stale"]      = stale;
  doc["tank_pct"]        = tankLevelPercent;
  doc["tank_litres"]     = tankLitres;
  doc["tank_capacity_l"] = tankCapacityLitres;

  double maxPct = tankLevelMaxLast1h(millis());
  if (maxPct >= 0) {
    doc["tank_pct_max_1h"] = maxPct;
    if (tankCapacityLitres >= 0) {
      doc["tank_litres_max_1h"] = tankCapacityLitres * (maxPct / 100.0);
    } else {
      doc["tank_litres_max_1h"] = (char*)nullptr;
    }
  } else {
    doc["tank_pct_max_1h"] = (char*)nullptr;
    doc["tank_litres_max_1h"] = (char*)nullptr;
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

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
  pinMode(PULSE_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(PULSE_PIN), onPulse, FALLING);

  prefs.begin("heater", false);
  totalLitresLifetime = prefs.getFloat("total_l", 0.0f);
  totalLitresToday = prefs.getFloat("today_l", 0.0f);

  server.on("/today-graph", handleTodayGraph);
  server.on("/today-history", handleTodayHistory);

  WiFi.setHostname(DEVICE_NAME);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");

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

  // Set permanent Pacific Time zone (BC, Canada)
  setenv("TZ", TIMEZONE, 1);
  tzset();

  // Start UDP listener for GPS sentences on port 10110
  nmeaUdp.begin(NMEA_UDP_PORT);
  Serial.printf("Listening for NMEA GPS UDP time on port %u\n", NMEA_UDP_PORT);

  // ---- NMEA2000 setup (listen-only) ----
  NMEA2000.SetMsgHandler(HandleNMEA2000Msg);
  NMEA2000.SetMode(tNMEA2000::N2km_ListenOnly);
  NMEA2000.EnableForward(false); 
  NMEA2000.Open();

  server.on("/", handleRoot);
  server.on("/graph", handleGraph);
  server.on("/history", handleHistory);
  server.on("/fuel-graph", handleFuelGraph);
  server.on("/fuel-history", handleFuelHistory);
  server.on("/data", handleData);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("Web server started");

  telemetryUdp.begin(0); 
  Serial.printf("Telemetry UDP -> %s:%u every %lus\n",
                DASHBOARD_IP.toString().c_str(), TELEMETRY_UDP_PORT, PUBLISH_INTERVAL_MS / 1000);

  esp_task_wdt_init(20, true); 
  esp_task_wdt_add(NULL);
  Serial.println("Task watchdog armed (20s).");
}

void loop() {
  esp_task_wdt_reset(); 
  maintainWiFi();
  server.handleClient();
  processGpsUdp(); 
  checkMidnightReset();

  NMEA2000.ParseMessages(); 

  unsigned long nowMs = millis();

  // Record history point every 5 minutes
  if (nowMs - lastHistorySampleMs >= HISTORY_SAMPLE_INTERVAL_MS || historyCount == 0) {
    lastHistorySampleMs = nowMs;
    recordHistorySample((float)lastLitresPerHour);

    double maxPct1h = tankLevelMaxLast1h(nowMs);
    float pctToRecord = (maxPct1h >= 0) ? (float)maxPct1h : ((tankEverSeen && tankLevelPercent >= 0) ? (float)tankLevelPercent : 0.0f);
    recordFuelHistorySample(pctToRecord);
  }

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

    if (newPulses > 0) {
      prefs.putFloat("total_l", totalLitresLifetime);
      prefs.putFloat("today_l", totalLitresToday);
    }

    Serial.printf("Pulses: %u total, +%u this period | %.3f L/hr | today %.3f L | lifetime %.3f L\n",
                  currentPulses, newPulses, lastLitresPerHour, totalLitresToday, totalLitresLifetime);

    broadcastTelemetry();
  }
}