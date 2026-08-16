# Diesel Heater Fuel Monitor (ESP32)

Counts pump-drive pulses on a Chinese diesel air heater's fuel metering
pump to track burn rate and total fuel used, listens (passively) on the
boat's existing NMEA2000 bus for the diesel tank's level, and serves a
live dashboard at **http://192.168.8.65/** (also reachable at
**http://Heater.local**).

It also pushes its live readings over UDP to a separate Victron BLE
Monitor dashboard board on the same boat network, so everything shows up
in one place — see **How this connects to the Victron dashboard** below.
This board's own page keeps working independently either way.

Wi-Fi credentials go in `include/secrets.h` (gitignored, kept out of
version control) — see step 2 below.

## 1. Install PlatformIO

Easiest path: install the **PlatformIO IDE extension** in VS Code
(Extensions -> search "PlatformIO IDE" -> Install). It will handle the
ESP32 toolchain and libraries automatically based on `platformio.ini`
(`ArduinoJson`, `NMEA2000-library`, `NMEA2000_esp32`).

**This project pins an older platform version deliberately**
(`espressif32 @ 6.9.0`, the official registry package, rather than the
newer pioarduino build the Victron dashboard and icebox boards use) and
gives itself an isolated package cache (`core_dir = .pio_core` in
`platformio.ini`). Building the Victron dashboard and this project back
to back used to corrupt each other's shared PlatformIO cache and break
whichever one you built second — this keeps them fully independent
regardless of build order. One-time cost: this project downloads its own
full toolchain (a few hundred MB) the first time you build it.

## 2. Set up your credentials

Wi-Fi credentials live in `include/secrets.h`, which is gitignored so
they never end up committed anywhere. Copy the template and fill it in:

```bash
cp include/secrets.h.example include/secrets.h
```

Then open `include/secrets.h` and fill in:

```cpp
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
```

## 3. Calibrate for your specific pump

**You must set `ML_PER_PULSE` near the top of `src/main.cpp` by
measuring your own pump's actual output, not by trusting the datasheet
figure.** Individual dosing pumps on these heaters vary enough between
units that the nominal spec (roughly 0.02-0.03 mL/pulse on typical 5kW
units) isn't reliable enough for accurate totals. Run the heater a known
amount of time or fuel volume, compare against the pulse count reported
on the dashboard, and adjust `ML_PER_PULSE` until the numbers agree.

## 4. Configure your N2K tank instance

Fuel tank level comes from listening to your boat's *existing* NMEA2000
network — this board doesn't have its own tank sender, it just reads
whatever your boat's tank sensor is already broadcasting (PGN 127505,
"Fluid Level"). Boats commonly have several tanks (fuel, fresh water,
waste) each broadcasting their own instance number, so you need to tell
this board which one is the diesel tank:

1. Use an N2K diagnostic tool (Actisense NMEA Reader, a CAN Reader phone
   app, or your MFD's network/device list) to find your diesel tank
   sender's **Instance** number.
2. Set `N2K_FUEL_TANK_INSTANCE` near the top of `src/main.cpp` to match.
3. If your tank sender reports a `FluidType` other than "Fuel" (some
   installations get mislabeled), either set `N2K_FUEL_TYPE` to match or
   set `FILTER_BY_FLUID_TYPE` to `false` to accept any fluid type on
   that instance (useful for initial debugging, but worth narrowing back
   down once you've confirmed the right instance).

If you don't have a way to check this and just want to see whether
*anything* is coming through first, set `FILTER_BY_FLUID_TYPE` to
`false` and watch what shows up — the dashboard's tank card will start
reading once any matching-instance PGN 127505 arrives.

## 5. Check your network range

The static IP is set to `192.168.8.65`. If your router's network isn't
`192.168.8.x`, this board doesn't use `WiFi.config()` for a static IP the
way the other two boards do — it relies on your router's DHCP, so make
sure your router hands out addresses in a range compatible with the
`DASHBOARD_IP` (`192.168.8.66`, near the top of `src/main.cpp`) it sends
telemetry to. If your Victron dashboard board's IP ever changes, update
`DASHBOARD_IP` here to match.

## 6. Build & upload

With the project folder open in VS Code / PlatformIO:

- Click the checkmark (Build) icon, then the right-arrow (Upload) icon,
  with the ESP32 plugged in via USB.
- Or from a terminal in this folder: `pio run -t upload`
- Open the Serial Monitor (115200 baud) to watch it connect to Wi-Fi,
  open the NMEA2000 bus, and start its telemetry push.

## 7. View the dashboard

Once connected, open:

**http://192.168.8.65/** (or **http://Heater.local**)

It shows one main card, auto-refreshing every 2 seconds:

- **[Burn rate](/graph)**: current fuel consumption in L/hr, highlighted in green. Clicking this label opens a dedicated **24-Hour Burn Rate Graph** page (`/graph`).
- **[Used today](/today-graph)**: resets automatically at local midnight. Clicking this label opens a dedicated **30-Day Daily Usage Graph** page (`/today-graph`).
- **Lifetime used**: persists across reboots/power cuts (see **Persistence** below).
- **Tank level**: the raw, current percentage reading from the N2K bus, flagged "(stale)" if no PGN 127505 update has arrived recently.
- **Liters (Max)**: tank level converted to litres using the tank's reported capacity.
- **[Fuel Level (Max)](/fuel-graph)**: the highest tank level percentage seen in the last hour to smooth out wave sloshing. Clicking this label opens a dedicated **24-Hour Fuel Level Graph** page (`/fuel-graph`).
- **Pulses**: raw lifetime pulse count from the fuel pump sensor.
- **Wi-Fi signal**: RSSI in dBm.

A footer shows uptime and time synchronized from NMEA GPS if available.

### Web Endpoints & History Pages

The web server hosts interactive graphing pages and JSON data endpoints:

- **`/`**: Main Dashboard.
- **`/graph`**: 24-Hour Burn Rate chart (renders 288 samples recorded at 5-minute intervals).
- **`/history`**: JSON array endpoint feeding the burn rate graph.
- **`/today-graph`**: 30-Day Daily Consumption chart (renders peak liters consumed each day across 30 days).
- **`/today-history`**: JSON array endpoint feeding the 30-day daily usage graph.
- **`/fuel-graph`**: 24-Hour Fuel Level chart (renders 288 fuel level percentage samples recorded at 5-minute intervals).
- **`/fuel-history`**: JSON array endpoint feeding the fuel level graph.
- **`/data`**: Real-time JSON telemetry stream for the dashboard.

## Wiring

### Fuel pump pulse sensing

A PC817 optocoupler taps **in parallel** across the pump's switched
12V/5V drive wire — never in series, since the pump needs to keep
running even if this sensor fails or is disconnected.

- **LED side**: pump drive wire → 1kΩ resistor → opto pin 1 (anode);
  opto pin 2 (cathode) → ground/return. A **1N4148 diode**, connected in
  reverse (anti-parallel) across the LED, protects against the reverse
  voltage spike the pump's coil generates every time it de-energizes —
  without it, that spike's ringing can register as multiple pulses for
  a single real pump click. This is easy to miss since the circuit
  *works* without it most of the time, just noisily.
- **Transistor side**: collector → 3.3V through a 10kΩ pull-up;
  collector also → `PULSE_PIN` (GPIO27); emitter → ESP32 GND.
- **Idle state is HIGH**, each pump pulse drives it LOW — the interrupt
  is configured for `FALLING`. A 4ms software debounce
  (`DEBOUNCE_US`) filters fast switching noise on top of the diode's
  electrical protection; real pump pulses are far slower than this (at
  most a few Hz), so this doesn't risk losing genuine pulses.

**If you're getting multiple pulses per actual pump click** and you have
the 1kΩ series resistor but not the 1N4148, that's almost certainly your
cause — see the note above. The software debounce alone isn't
necessarily enough to filter out the inductive ringing this diode is
meant to clamp.

### NMEA2000 tank listening

A Waveshare SN65HVD230 (or equivalent) CAN transceiver connects this
board to the boat's existing N2K backbone:

| SN65HVD230 pin | Wire it to |
|-----------------|------------|
| VCC | ESP32 3.3V |
| GND | ESP32 GND |
| CTX | ESP32 GPIO5 (`ESP32_CAN_TX_PIN`) |
| CRX | ESP32 GPIO4 (`ESP32_CAN_RX_PIN`) |
| CANH / CANL | N2K backbone, via a drop cable/T-connector |

This board is a **passive listener only** — it never transmits onto the
bus (`N2km_ListenOnly` mode) and doesn't claim a network address, since
it isn't a certified N2K product and shouldn't put anything new on the
bus. The N2K backbone is already powered and terminated by your boat's
existing network; this board just taps in and draws no bus power.
Most Waveshare SN65HVD230 boards have no onboard 120Ω termination
resistor, which is correct here since this device sits mid-network, not
at a physical end of the backbone — don't add one unless you know this
board is genuinely at a bus endpoint.

## Fuel Level & Graphing

The tank card displays two different level-related numbers:

- **Tank level**: the current, raw instantaneous reading from the N2K
  bus. Under way, fuel sloshing can make this jump around noticeably.
- **Fuel Level (Max)**: the highest percentage seen in the last hour, smoothing
  out that sloshing into a steadier number — same bucketed-max approach
  used for the equivalent figure on the Victron dashboard.

Both **Burn Rate** and **Fuel Level** log samples every 5 minutes into circular history buffers (`historyBuffer` and `fuelHistoryBuffer`, holding 288 samples for a rolling 24-hour period). **Daily Usage** logs completed daily totals at midnight resets into a 30-entry circular buffer (`todayHistoryBuffer`).

**Fuel Level history, 30-day usage history, and 1h max figures are local to this board's web pages.** They are never included in the UDP telemetry pushed to the Victron dashboard (see `broadcastTelemetry()` in `src/main.cpp`) — only the raw tank level/capacity are sent there.

## Persistence

`totalLitresLifetime` and `totalLitresToday` are saved to flash (via the
`Preferences`/NVS library) whenever new pulses come in, and reloaded at
boot — a reboot or power cut doesn't lose your running totals. Writes
only happen when the count actually changes (not on every publish cycle
regardless), specifically to avoid wearing the flash with years of
pointless writes while the heater's off and nothing's changing.

## How this connects to the Victron dashboard

This board pushes its live readings to a separate Victron BLE Monitor
dashboard board over UDP unicast every 2 seconds — fire-and-forget, no
TCP connection or socket lifecycle, sent straight to that board's IP on
port **2000** (`DASHBOARD_IP`/`TELEMETRY_UDP_PORT` near the top of
`src/main.cpp`). It shares that port with an icebox monitor board that
also pushes telemetry there; the dashboard board tells the two apart by
sender IP.

This is one-directional and this board doesn't care whether the
dashboard board is even running — if it's down or unreachable, sending
UDP packets into the void costs nothing and this board's own dashboard
keeps working normally regardless.

If the *dashboard* board's static IP ever changes, `DASHBOARD_IP` here
needs updating to match, or the telemetry has nowhere to go. As noted in
**Fuel Level** above, the smoothed 1-hour-max figure and graph history are intentionally
excluded from what gets sent — only the raw tank reading crosses over.

## Reliability

This board runs unattended, so it's set up to recover from the most
common failure modes on its own:

- **Task watchdog**: if a single pass through the main loop ever takes
  longer than 20 seconds, the watchdog reboots the board automatically.
  Normal operation never comes close to this. Note for anyone comparing
  this code against the Victron dashboard/icebox boards: the watchdog
  setup code here looks different from theirs because this project pins
  an older ESP32 Arduino core (see step 1) which only has the older,
  simpler `esp_task_wdt_init(seconds, panic)` two-argument API, not the
  newer struct-based one — this isn't an inconsistency, it's a real API
  difference between core versions.
- **Wi-Fi connect timeout**: at boot, if Wi-Fi hasn't connected within
  60 seconds, the board reboots and tries the whole boot sequence again
  rather than sitting there forever with nothing running.
- **Active reconnect monitoring**: if Wi-Fi drops during normal
  operation, this retries a reconnect every 15 seconds, and does a full
  reboot if it's been continuously down for 3 minutes straight — rather
  than silently sitting disconnected until someone notices the data's
  gone missing.

## Troubleshooting

- **Getting multiple pulses per actual pump click**: see **Fuel pump
  pulse sensing** above — almost always the missing 1N4148 flyback
  diode across the opto LED, not a software debouncing issue.
- **Tank level never shows / stays at "no data"**: double-check
  `N2K_FUEL_TANK_INSTANCE` actually matches your tank sender's instance
  (see step 4) — a mismatched instance means this board is correctly
  listening but simply never sees a PGN 127505 message that passes its
  filter. Try `FILTER_BY_FLUID_TYPE = false` temporarily to rule out a
  fluid-type mismatch too.
- **Tank level flagged "(stale)"**: no PGN 127505 update for this tank
  in the last 30 seconds (`TANK_STALE_MS`) — check the N2K bus and tank
  sender itself, this board is only ever a passive listener and can't
  cause this on its own.
- **Burn rate / totals look wrong**: revisit calibration (step 3) —
  `ML_PER_PULSE` needs to be measured against your actual pump, not
  assumed from a datasheet.
- **No data reaching the Victron dashboard**: check this board's own
  Serial Monitor for a "Telemetry UDP -> ..." line at boot (confirms
  it's at least trying), confirm `DASHBOARD_IP` matches that board's
  actual current static IP, and check whether your router has a
  "client isolation"/"AP isolation" setting enabled (blocks
  device-to-device traffic, common on guest networks).
- **Board keeps rebooting**: check the Serial Monitor — a watchdog
  reboot logs a distinctive block before restarting (search for
  `task_wdt`); repeated Wi-Fi-down restarts print "WiFi down for 3+
  minutes" first, which points at a Wi-Fi/RF problem rather than a
  software one.
- **Compile error mentioning `esp_task_wdt_config_t`**: means the
  project accidentally picked up watchdog code written for the newer
  core API — see the note under **Reliability** above about why this
  project's watchdog code intentionally looks different from the other
  two boards'.

## Project structure

```
diesel-heater-monitor/
├── platformio.ini      # Board + library config (isolated core_dir - see step 1)
├── .gitignore           # Keeps include/secrets.h out of version control
├── include/
│   ├── secrets.h.example  # Template - copy to secrets.h and fill in
│   └── secrets.h           # Your real Wi-Fi credentials (gitignored)
├── src/
│   └── main.cpp           # WiFi + pulse counting + NMEA2000 tank listening + web dashboard + graph pages + UDP telemetry
└── README.md
```
