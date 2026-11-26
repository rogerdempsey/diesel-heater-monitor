/*
 * Diesel Heater Fuel Pulse & NMEA2000 Monitor - Standalone Web Dashboard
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
#include <esp_sntp.h>
#include <math.h>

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
const unsigned long DEBOUNCE_US = 80000UL;  
const unsigned long PUBLISH_INTERVAL_MS = 2000UL; 

// POSIX TZ string for BC Pacific Time 
const char* TIMEZONE = "MST7";
const char* NTP_SERVER1 = "pool.ntp.org";
const char* NTP_SERVER2 = "time.nist.gov";

bool timeSyncedWithNTP = false;
unsigned long lastNtpSyncMs = 0;

void timeSyncCallback(struct timeval *tv) {
  timeSyncedWithNTP = true;
  lastNtpSyncMs = millis();
  Serial.println(">>> NTP TIME SYNC SUCCESS <<<");
}

// N2K Fuel Tank Config
const uint8_t N2K_FUEL_TANK_INSTANCE = 0;
const tN2kFluidType N2K_FUEL_TYPE = N2kft_Fuel;
const bool FILTER_BY_FLUID_TYPE = true;
const unsigned long TANK_STALE_MS = 30000UL;

// N2K Magnetic Heading Config
const unsigned long HEADING_STALE_MS = 10000UL;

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

double magneticHeadingDeg = -1.0;
unsigned long lastHeadingMsgMs = 0;
bool headingEverSeen = false;

const unsigned long TANK_LEVEL_BUCKET_MS = 2UL * 60 * 1000UL; 
const int TANK_LEVEL_NUM_BUCKETS = 30;                         

double tankLevelMaxPct[TANK_LEVEL_NUM_BUCKETS] = {0};
uint32_t tankLevelBucketEpoch[TANK_LEVEL_NUM_BUCKETS] = {0}; 

// ---------- 24-HOUR BURN RATE & FUEL LEVEL HISTORY BUFFERS ----------
const int HISTORY_SIZE = 288; // 288 samples * 5 minutes = 24 hours
float historyPulseBuffer[HISTORY_SIZE] = {0.0f};
int historyHead = 0;
int historyCount = 0;

float fuelHistoryBuffer[HISTORY_SIZE] = {0.0f};
int fuelHistoryHead = 0;
int fuelHistoryCount = 0;

double windowLitresPulse = 0.0; // Window accumulator for 5-min history samples

// Persistence for 24-Hour Burn Rate History
void save24hHistory() {
  prefs.putBytes("hist_p", historyPulseBuffer, sizeof(historyPulseBuffer));
  prefs.putInt("hist_head", historyHead);
  prefs.putInt("hist_cnt", historyCount);
}

void load24hHistory() {
  if (prefs.isKey("hist_cnt")) {
    prefs.getBytes("hist_p", historyPulseBuffer, sizeof(historyPulseBuffer));
    historyHead = prefs.getInt("hist_head", 0);
    historyCount = prefs.getInt("hist_cnt", 0);
    Serial.printf("Loaded 24-hour burn rate history from NVS (%d samples recorded)\n", historyCount);
  }
}

// ---------- 30-DAY DAILY USAGE BUFFERS ----------
const int TODAY_HISTORY_SIZE = 30;
float todayHistoryBuffer[TODAY_HISTORY_SIZE] = {0.0f};
int todayHistoryHead = 0;
int todayHistoryCount = 0;

void saveTodayHistory() {
  prefs.putBytes("today_hist", todayHistoryBuffer, sizeof(todayHistoryBuffer));
  prefs.putInt("today_head", todayHistoryHead);
  prefs.putInt("today_cnt", todayHistoryCount);
}

void loadTodayHistory() {
  if (prefs.isKey("today_cnt")) {
    prefs.getBytes("today_hist", todayHistoryBuffer, sizeof(todayHistoryBuffer));
    todayHistoryHead = prefs.getInt("today_head", 0);
    todayHistoryCount = prefs.getInt("today_cnt", 0);
    Serial.printf("Loaded 30-day history from NVS (%d days recorded)\n", todayHistoryCount);
  }
}

void recordTodayHistorySample(float litres) {
  todayHistoryBuffer[todayHistoryHead] = litres;
  todayHistoryHead = (todayHistoryHead + 1) % TODAY_HISTORY_SIZE;
  if (todayHistoryCount < TODAY_HISTORY_SIZE) todayHistoryCount++;
}

void handleTodayHistory() {
  StaticJsonDocument<1024> doc;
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

void recordHistorySample(float pulseLph) {
  historyPulseBuffer[historyHead] = pulseLph;
  historyHead = (historyHead + 1) % HISTORY_SIZE;
  if (historyCount < HISTORY_SIZE) historyCount++;
  
  save24hHistory();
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

// ---------- HOUR METER STATE ----------
uint32_t totalRunSeconds = 0;
unsigned long lastPulseSeenMs = 0;
const unsigned long RUNNING_TIMEOUT_MS = 30000UL; 

void checkMidnightReset() {
  if (!timeSyncedWithNTP) return; 

  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  if (t.tm_year < 100) return;

  if (lastResetDay == -1) {
    lastResetDay = t.tm_mday;
    return;
  }

  if (t.tm_mday != lastResetDay) {
    float finalYesterdayLitres = (float)totalLitresToday;

    recordTodayHistorySample(finalYesterdayLitres);

    totalLitresToday = 0.0;
    lastResetDay = t.tm_mday;
    prefs.putFloat("today_l", 0.0f);

    saveTodayHistory();

    Serial.printf("Midnight reset complete. Recorded yesterday: %.3f L\n", finalYesterdayLitres);
  }
}

double lastLitresPerHour = 0.0;

// ---------- ISR ----------
void IRAM_ATTR onPulse() {
  unsigned long now = micros();
  if (now - lastPulseMicros > DEBOUNCE_US) {
    pulseCount++;
    lastPulseMicros = now;
  }
}

// ---------- NMEA2000 ----------
void HandleNMEA2000Msg(const tN2kMsg &N2kMsg) {
  if (N2kMsg.PGN == 127505L) {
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
  } else if (N2kMsg.PGN == 127250L) {
    unsigned char sid;
    double headingRad, deviationRad, variationRad;
    tN2kHeadingReference ref;

    if (!ParseN2kHeading(N2kMsg, sid, headingRad, deviationRad, variationRad, ref)) return;
    if (ref != N2khr_magnetic && ref != N2khr_true) return;
    if (isnan(headingRad)) return;

    double deg = headingRad * 180.0 / PI;
    while (deg < 0.0) deg += 360.0;
    while (deg >= 360.0) deg -= 360.0;

    magneticHeadingDeg = deg;
    lastHeadingMsgMs = millis();
    headingEverSeen = true;
  }
}

double currentTankLitres() {
  if (!tankEverSeen || tankLevelPercent < 0 || tankCapacityLitres < 0) return -1.0;
  return tankCapacityLitres * (tankLevelPercent / 100.0);
}

bool tankDataIsStale() {
  if (!tankEverSeen) return true;
  return (millis() - lastTankMsgMs) > TANK_STALE_MS;
}

bool headingDataIsStale() {
  if (!headingEverSeen) return true;
  return (millis() - lastHeadingMsgMs) > HEADING_STALE_MS;
}

// ---------- Web Dashboard (Main Layout) ----------
const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Diesel Heater Telemetry</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&family=JetBrains+Mono:wght@500;700&display=swap" rel="stylesheet">
<script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
<style>
  :root {
    --bg: #0b0f17;
    --surface: #151c28;
    --surface-border: #222d3d;
    --text-primary: #f0f4f8;
    --text-muted: #7e8b9b;
    --accent-orange: #ff6b35;
    --accent-green: #10b981;
    --accent-blue: #3b82f6;
    --accent-red: #ef4444;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background-color: var(--bg);
    color: var(--text-primary);
    font-family: 'Inter', -apple-system, BlinkMacSystemFont, sans-serif;
    padding: 24px 16px;
    min-height: 100vh;
  }
  .container { max-width: 1000px; margin: 0 auto; }
  header {
    display: flex; justify-content: space-between; align-items: center;
    margin-bottom: 24px; padding-bottom: 16px; border-bottom: 1px solid var(--surface-border);
  }
  .brand { display: flex; align-items: center; gap: 12px; }
  .brand h1 { font-size: 1.25rem; font-weight: 700; letter-spacing: -0.02em; }
  .badge {
    padding: 4px 10px; border-radius: 20px; font-size: 0.75rem;
    font-weight: 600; text-transform: uppercase; letter-spacing: 0.05em;
  }
  .badge-status { background: rgba(16, 185, 129, 0.15); color: var(--accent-green); border: 1px solid rgba(16, 185, 129, 0.3); }
  .badge-status.offline { background: rgba(239, 68, 68, 0.15); color: var(--accent-red); border: 1px solid rgba(239, 68, 68, 0.3); }
  .time-display { font-family: 'JetBrains Mono', monospace; font-size: 0.875rem; color: var(--text-muted); }
  
  .kpi-grid {
    display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr));
    gap: 16px; margin-bottom: 24px;
  }
  .kpi-card {
    background: var(--surface); border: 1px solid var(--surface-border);
    border-radius: 12px; padding: 20px; display: flex; flex-direction: column; justify-content: space-between;
  }
  .kpi-label { font-size: 0.8rem; font-weight: 500; color: var(--text-muted); text-transform: uppercase; letter-spacing: 0.05em; margin-bottom: 8px; }
  .kpi-value { font-family: 'JetBrains Mono', monospace; font-size: 1.75rem; font-weight: 700; }
  .kpi-value.orange { color: var(--accent-orange); }
  .kpi-value.green { color: var(--accent-green); }
  .kpi-value.blue { color: var(--accent-blue); }
  .kpi-unit { font-size: 0.9rem; color: var(--text-muted); font-weight: 500; margin-left: 4px; }
  
  .panel { background: var(--surface); border: 1px solid var(--surface-border); border-radius: 12px; padding: 20px 24px; margin-bottom: 24px; }
  .panel-header { font-size: 1rem; font-weight: 600; margin-bottom: 16px; display: flex; align-items: center; justify-content: space-between; color: var(--text-primary); }
  .panel-header a { color: var(--accent-blue); text-decoration: none; font-size: 0.8rem; font-weight: 500; }
  .panel-header a:hover { text-decoration: underline; }
  
  .data-list { display: flex; flex-direction: column; gap: 12px; margin-bottom: 24px; }
  .data-row { display: flex; justify-content: space-between; align-items: center; padding-bottom: 10px; border-bottom: 1px solid rgba(255, 255, 255, 0.04); }
  .data-row:last-child { border-bottom: none; padding-bottom: 0; }
  .data-label { font-size: 0.875rem; color: var(--text-muted); }
  .data-val { font-family: 'JetBrains Mono', monospace; font-size: 0.95rem; font-weight: 500; }

  .chart-section { border-top: 1px solid var(--surface-border); padding-top: 20px; margin-top: 8px; }
  .chart-title { font-size: 0.875rem; font-weight: 600; color: var(--text-muted); margin-bottom: 16px; text-transform: uppercase; letter-spacing: 0.05em; }
  .chart-container { position: relative; height: 300px; width: 100%; }
  
  footer { margin-top: 32px; text-align: center; font-size: 0.75rem; color: var(--text-muted); }
</style>
</head>
<body>
<div class="container">
  <header>
    <div class="brand">
      <span style="font-size: 1.4rem;">🔥</span>
      <h1>Diesel Heater Telemetry</h1>
      <span id="statusBadge" class="badge badge-status">Connected</span>
    </div>
    <div class="time-display" id="timePill">--:--:--</div>
  </header>

  <div class="kpi-grid">
    <div class="kpi-card">
      <div class="kpi-label">Burn Rate</div>
      <div class="kpi-value orange"><span id="rate">0.00</span><span class="kpi-unit">L/h</span></div>
    </div>
    <div class="kpi-card">
      <div class="kpi-label">Used Today</div>
      <div class="kpi-value green"><span id="today">0.000</span><span class="kpi-unit">L</span></div>
    </div>
    <div class="kpi-card">
      <div class="kpi-label"><a href="/fuel-graph" style="color:inherit;text-decoration:none;">Fuel Level (1h Max) &rarr;</a></div>
      <div class="kpi-value blue"><span id="fuelLevel1h">--</span><span class="kpi-unit">%</span></div>
    </div>
  </div>

  <div class="panel">
    <div class="panel-header">
      <span>System & Consumption</span>
      <a href="/today-graph">30-Day History &rarr;</a>
    </div>
    <div class="data-list">
      <div class="data-row"><span class="data-label">Lifetime Fuel</span><span class="data-val" id="total">&mdash;</span></div>
      <div class="data-row"><span class="data-label">Total Run Time</span><span class="data-val" id="runHours">&mdash;</span></div>
      <div class="data-row"><span class="data-label">Fuel Capacity (Max)</span><span class="data-val" id="tankLitres">&mdash;</span></div>
      <div class="data-row"><span class="data-label">Fuel Level (Realtime)</span><span class="data-val" id="tankPctRealtime">&mdash;</span></div>
      <div class="data-row"><span class="data-label">Heading</span><span class="data-val" id="heading">&mdash;</span></div>
      <div class="data-row"><span class="data-label">Metering Pulses</span><span class="data-val" id="pulses">&mdash;</span></div>
      <div class="data-row"><span class="data-label">Wi-Fi Signal</span><span class="data-val" id="rssi">&mdash;</span></div>
    </div>
    <div class="chart-section">
      <div class="chart-title">24-Hour Burn Rate History (L/h)</div>
      <div class="chart-container">
        <canvas id="burnRateChart"></canvas>
      </div>
    </div>
  </div>

  <footer>
    <span id="sys-stats">Uptime &mdash;</span> &middot; Refreshing live every 2s
  </footer>
</div>

<script>
  let burnRateChart = null;

  async function loadBurnRateChart() {
    try {
      const res = await fetch('/history');
      if (!res.ok) return;
      const history = await res.json();

      const labels = history.map((_, idx) => idx % 12 === 0 ? `-${Math.round((history.length - idx) * 5 / 60)}h` : '');

      const ctx = document.getElementById('burnRateChart').getContext('2d');
      if (burnRateChart) {
        burnRateChart.data.labels = labels;
        burnRateChart.data.datasets[0].data = history;
        burnRateChart.update();
      } else {
        burnRateChart = new Chart(ctx, {
          type: 'line',
          data: {
            labels: labels,
            datasets: [{
              label: 'Pulse Burn Rate (L/h)',
              borderColor: '#ff6b35',
              backgroundColor: 'rgba(255, 107, 53, 0.1)',
              data: history,
              borderWidth: 2,
              tension: 0.3,
              fill: true
            }]
          },
          options: {
            responsive: true,
            maintainAspectRatio: false,
            plugins: { legend: { display: false } },
            scales: {
              x: { grid: { color: '#222d3d' }, ticks: { color: '#7e8b9b' } },
              y: { grid: { color: '#222d3d' }, ticks: { color: '#7e8b9b' }, beginAtZero: true }
            }
          }
        });
      }
    } catch (e) {}
  }

  async function refresh() {
    try {
      const res = await fetch('/data');
      if (!res.ok) throw new Error();
      const d = await res.json();

      document.getElementById('rate').textContent = d.rate_lph.toFixed(2);
      document.getElementById('today').textContent = d.today_l.toFixed(3);
      document.getElementById('total').textContent = d.total_l.toFixed(3) + ' L';
      document.getElementById('runHours').textContent = d.hours_run.toFixed(1) + ' hrs';
      document.getElementById('pulses').textContent = d.pulses;
      document.getElementById('rssi').textContent = d.rssi + ' dBm';

      const hdgEl = document.getElementById('heading');
      if (!d.heading_seen || d.hdg_mag_deg === null || d.hdg_mag_deg === undefined) {
        hdgEl.textContent = '--';
      } else {
        hdgEl.textContent = d.hdg_mag_deg.toFixed(1) + '°' + (d.heading_stale ? ' (stale)' : '');
      }

      document.getElementById('timePill').textContent = d.time_str ? d.time_str : 'No NTP';
      document.getElementById('sys-stats').textContent = 'Uptime: ' + Math.floor(d.uptime_s / 3600) + 'h ' + Math.floor((d.uptime_s % 3600) / 60) + 'm';

      const tankPctRealtimeEl = document.getElementById('tankPctRealtime');
      if (!d.tank_seen) {
        tankPctRealtimeEl.textContent = '--';
        document.getElementById('tankLitres').textContent = 'N/A';
        document.getElementById('fuelLevel1h').textContent = '--';
      } else {
        tankPctRealtimeEl.textContent = d.tank_pct.toFixed(0) + '%';
        document.getElementById('tankLitres').textContent = d.tank_litres_max_1h ? d.tank_litres_max_1h.toFixed(1) + ' L' : '--';
        document.getElementById('fuelLevel1h').textContent = d.tank_pct_max_1h ? d.tank_pct_max_1h.toFixed(0) : '--';
      }

      const badge = document.getElementById('statusBadge');
      badge.textContent = 'Connected';
      badge.className = 'badge badge-status';
    } catch (e) {
      const badge = document.getElementById('statusBadge');
      badge.textContent = 'Offline';
      badge.className = 'badge badge-status offline';
    }
  }

  window.addEventListener('DOMContentLoaded', () => {
    refresh();
    loadBurnRateChart();
    setInterval(refresh, 2000);
    setInterval(loadBurnRateChart, 60000); // refresh graph data every minute
  });
</script>
</body>
</html>
)HTML";

// ---------- Web Dashboard 24h Burn Rate Graph ----------
const char GRAPH_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>24-Hour Burn Rate History</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&display=swap" rel="stylesheet">
<script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
<style>
  :root {
    --bg: #0b0f17; --surface: #151c28; --surface-border: #222d3d;
    --text-primary: #f0f4f8; --text-muted: #7e8b9b;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: var(--bg); color: var(--text-primary); font-family: 'Inter', sans-serif; padding: 32px 16px; }
  .container { max-width: 1000px; margin: 0 auto; }
  .back-btn { display: inline-block; margin-bottom: 20px; color: var(--text-muted); text-decoration: none; font-size: 0.9rem; }
  .back-btn:hover { color: var(--text-primary); }
  .card { background: var(--surface); border: 1px solid var(--surface-border); border-radius: 12px; padding: 24px; }
  h1 { font-size: 1.25rem; font-weight: 600; margin-bottom: 20px; }
  .chart-container { position: relative; height: 450px; width: 100%; }
</style>
</head>
<body>
<div class="container">
  <a href="/" class="back-btn">&larr; Back to Dashboard</a>
  <div class="card">
    <h1>24-Hour Burn Rate History (L/h)</h1>
    <div class="chart-container">
      <canvas id="chart"></canvas>
    </div>
  </div>
</div>
<script>
  async function drawGraph() {
    try {
      const res = await fetch('/history');
      if (!res.ok) return;
      const history = await res.json();

      const labels = history.map((_, idx) => idx % 12 === 0 ? `-${Math.round((history.length - idx) * 5 / 60)}h` : '');

      const ctx = document.getElementById('chart').getContext('2d');
      new Chart(ctx, {
        type: 'line',
        data: {
          labels: labels,
          datasets: [
            { label: 'Pulse Burn Rate (L/h)', borderColor: '#ff6b35', backgroundColor: 'rgba(255, 107, 53, 0.1)', data: history, borderWidth: 2, tension: 0.3, fill: true }
          ]
        },
        options: {
          responsive: true,
          maintainAspectRatio: false,
          plugins: { legend: { labels: { color: '#7e8b9b' } } },
          scales: {
            x: { grid: { color: '#222d3d' }, ticks: { color: '#7e8b9b' } },
            y: { grid: { color: '#222d3d' }, ticks: { color: '#7e8b9b' }, beginAtZero: true }
          }
        }
      });
    } catch (e) {}
  }
  window.addEventListener('DOMContentLoaded', drawGraph);
</script>
</body>
</html>
)HTML";

const char FUEL_GRAPH_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Fuel Level History</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&display=swap" rel="stylesheet">
<script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
<style>
  :root {
    --bg: #0b0f17; --surface: #151c28; --surface-border: #222d3d;
    --text-primary: #f0f4f8; --text-muted: #7e8b9b;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: var(--bg); color: var(--text-primary); font-family: 'Inter', sans-serif; padding: 32px 16px; }
  .container { max-width: 1000px; margin: 0 auto; }
  .back-btn { display: inline-block; margin-bottom: 20px; color: var(--text-muted); text-decoration: none; font-size: 0.9rem; }
  .back-btn:hover { color: var(--text-primary); }
  .card { background: var(--surface); border: 1px solid var(--surface-border); border-radius: 12px; padding: 24px; }
  h1 { font-size: 1.25rem; font-weight: 600; margin-bottom: 20px; }
  .chart-container { position: relative; height: 450px; width: 100%; }
</style>
</head>
<body>
<div class="container">
  <a href="/" class="back-btn">&larr; Back to Dashboard</a>
  <div class="card">
    <h1>24-Hour Fuel Level History (%)</h1>
    <div class="chart-container">
      <canvas id="chart"></canvas>
    </div>
  </div>
</div>
<script>
  async function drawFuelGraph() {
    try {
      const res = await fetch('/fuel-history');
      if (!res.ok) return;
      const history = await res.json();

      const labels = history.map((_, idx) => idx % 12 === 0 ? `-${Math.round((history.length - idx) * 5 / 60)}h` : '');

      const ctx = document.getElementById('chart').getContext('2d');
      new Chart(ctx, {
        type: 'line',
        data: {
          labels: labels,
          datasets: [{
            label: 'Fuel Level (%)',
            borderColor: '#3b82f6',
            backgroundColor: 'rgba(59, 130, 246, 0.1)',
            data: history,
            borderWidth: 2,
            tension: 0.3,
            fill: true
          }]
        },
        options: {
          responsive: true,
          maintainAspectRatio: false,
          plugins: { legend: { labels: { color: '#7e8b9b' } } },
          scales: {
            x: { grid: { color: '#222d3d' }, ticks: { color: '#7e8b9b' } },
            y: { grid: { color: '#222d3d' }, ticks: { color: '#7e8b9b' }, min: 0, max: 100 }
          }
        }
      });
    } catch (e) {}
  }
  window.addEventListener('DOMContentLoaded', drawFuelGraph);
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
<title>30-Day Usage History</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&display=swap" rel="stylesheet">
<script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
<style>
  :root {
    --bg: #0b0f17; --surface: #151c28; --surface-border: #222d3d;
    --text-primary: #f0f4f8; --text-muted: #7e8b9b;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: var(--bg); color: var(--text-primary); font-family: 'Inter', sans-serif; padding: 32px 16px; }
  .container { max-width: 1000px; margin: 0 auto; }
  .back-btn { display: inline-block; margin-bottom: 20px; color: var(--text-muted); text-decoration: none; font-size: 0.9rem; }
  .back-btn:hover { color: var(--text-primary); }
  .card { background: var(--surface); border: 1px solid var(--surface-border); border-radius: 12px; padding: 24px; }
  h1 { font-size: 1.25rem; font-weight: 600; margin-bottom: 20px; }
  .chart-container { position: relative; height: 450px; width: 100%; }
</style>
</head>
<body>
<div class="container">
  <a href="/" class="back-btn">&larr; Back to Dashboard</a>
  <div class="card">
    <h1>30-Day Daily Fuel Consumption (Liters)</h1>
    <div class="chart-container">
      <canvas id="chart"></canvas>
    </div>
  </div>
</div>
<script>
  async function drawTodayGraph() {
    try {
      const res = await fetch('/today-history');
      if (!res.ok) return;
      const history = await res.json();

      const labels = history.map((_, idx) => `-${history.length - idx}d`);

      const ctx = document.getElementById('chart').getContext('2d');
      new Chart(ctx, {
        type: 'bar',
        data: {
          labels: labels,
          datasets: [{
            label: 'Daily Fuel (L)',
            backgroundColor: '#10b981',
            data: history,
            borderRadius: 4
          }]
        },
        options: {
          responsive: true,
          maintainAspectRatio: false,
          plugins: { legend: { labels: { color: '#7e8b9b' } } },
          scales: {
            x: { grid: { color: '#222d3d' }, ticks: { color: '#7e8b9b' } },
            y: { grid: { color: '#222d3d' }, ticks: { color: '#7e8b9b' }, beginAtZero: true }
          }
        }
      });
    } catch (e) {}
  }
  window.addEventListener('DOMContentLoaded', drawTodayGraph);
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
  StaticJsonDocument<5120> doc;
  JsonArray arr = doc.to<JsonArray>();

  for (int i = 0; i < historyCount; i++) {
    int idx = (historyHead - historyCount + i + HISTORY_SIZE) % HISTORY_SIZE;
    arr.add(historyPulseBuffer[idx]);
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleFuelHistory() {
  StaticJsonDocument<5120> doc;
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
  StaticJsonDocument<512> doc;
  noInterrupts();
  uint32_t currentPulses = pulseCount;
  interrupts();

  doc["rate_lph"]          = lastLitresPerHour;
  doc["today_l"]           = totalLitresToday;
  doc["total_l"]           = totalLitresLifetime;
  doc["hours_run"]         = totalRunSeconds / 3600.0;
  doc["pulses"]            = currentPulses;
  doc["uptime_s"]          = millis() / 1000;
  doc["rssi"]              = WiFi.RSSI();

  bool isFresh = timeSyncedWithNTP && ((millis() - lastNtpSyncMs) < 7200000UL);
  doc["time_ok"] = isFresh;

  if (timeSyncedWithNTP) {
    time_t now = time(nullptr);
    struct tm t;
    localtime_r(&now, &t);
    char timeBuf[16];
    
    int hour12 = t.tm_hour % 12;
    if (hour12 == 0) hour12 = 12;
    const char* ampm = (t.tm_hour >= 12) ? "PM" : "AM";
    
    snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d %s", hour12, t.tm_min, t.tm_sec, ampm);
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

  bool hdgStale = headingDataIsStale();
  doc["heading_seen"]  = headingEverSeen;
  doc["heading_stale"] = hdgStale;
  if (headingEverSeen && magneticHeadingDeg >= 0.0) {
    doc["hdg_mag_deg"] = magneticHeadingDeg;
  } else {
    doc["hdg_mag_deg"] = (char*)nullptr;
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

void broadcastTelemetry() {
  StaticJsonDocument<384> doc;
  noInterrupts();
  uint32_t currentPulses = pulseCount;
  interrupts();

  doc["rate_lph"] = lastLitresPerHour;
  doc["today_l"]  = totalLitresToday;
  doc["total_l"]  = totalLitresLifetime;
  doc["pulses"]   = currentPulses;

  doc["tank_seen"]       = tankEverSeen;
  doc["tank_stale"]      = tankDataIsStale();
  doc["tank_pct"]        = tankLevelPercent;
  doc["tank_capacity_l"] = tankCapacityLitres;

  doc["heading_seen"]  = headingEverSeen;
  doc["heading_stale"] = headingDataIsStale();
  doc["hdg_mag_deg"]   = magneticHeadingDeg;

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
  totalRunSeconds = prefs.getUInt("run_sec", 0);
  loadTodayHistory();
  load24hHistory();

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

  sntp_set_time_sync_notification_cb(timeSyncCallback);
  configTzTime(TIMEZONE, NTP_SERVER1, NTP_SERVER2);
  Serial.println("Configured NTP internet time synchronization");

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
  checkMidnightReset();

  NMEA2000.ParseMessages(); 

  unsigned long nowMs = millis();

  // Handle 5-minute sampling interval for 24-hour historical logs
  if (nowMs - lastHistorySampleMs >= HISTORY_SAMPLE_INTERVAL_MS || historyCount == 0) {
    // Calculate average L/h over the 5-minute window from accumulated litres
    float pulseLph5min = (float)((windowLitresPulse / (HISTORY_SAMPLE_INTERVAL_MS / 1000.0)) * 3600.0);

    recordHistorySample(pulseLph5min);

    // Reset window accumulator for the next 5-minute bucket
    windowLitresPulse = 0.0;

    lastHistorySampleMs = nowMs;

    double maxPct1h = tankLevelMaxLast1h(nowMs);
    float pctToRecord = (maxPct1h >= 0) ? (float)maxPct1h : ((tankEverSeen && tankLevelPercent >= 0) ? (float)tankLevelPercent : 0.0f);
    recordFuelHistorySample(pctToRecord);
  }

  // Handle 2-second publish interval & continuous window accumulation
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

    // Accumulate volume for the current 5-minute history window
    windowLitresPulse += litresThisPeriod;

    lastLitresPerHour = (elapsedS > 0) ? (litresThisPeriod / elapsedS) * 3600.0 : 0.0;

    if (newPulses > 0) {
      lastPulseSeenMs = nowMs;
      prefs.putFloat("total_l", totalLitresLifetime);
      prefs.putFloat("today_l", totalLitresToday);
    }

    if (nowMs - lastPulseSeenMs <= RUNNING_TIMEOUT_MS) {
      totalRunSeconds += (uint32_t)elapsedS;
      if (newPulses > 0) {
        prefs.putUInt("run_sec", totalRunSeconds);
      }
    }

    broadcastTelemetry();
  }
}