# Diesel Heater Fuel Monitor

ESP32 firmware for monitoring a Chinese diesel air heater's fuel consumption, with a
built-in web dashboard and optional NMEA2000 fuel tank integration. No SensESP or
SignalK server required — the ESP32 serves its own dashboard directly.

## Features

- Counts pump-drive pulses from the heater's fuel metering pump and converts them to
  volume using a calibrated mL-per-pulse constant.
- Computes instantaneous burn rate (L/hr) and a running daily total (L), persisted
  across reboots/power cuts.
- Serves a live dashboard at `http://CDHeater.local` (or the IP printed on Serial) —
  no app or third-party server needed.
- Listens to the boat's existing NMEA2000 bus for fuel tank level (PGN 127505) and
  combines it with the measured burn rate to estimate **hours of runtime remaining**.

## Hardware

### Fuel pulse sensor

- ESP32 dev board
- PC817 opto-isolator tapped **in parallel** across the pump's switched 12V/5V drive
  wire — never wired in series, so the pump keeps working even if this sensor fails.
- Opto LED side: pump wire → 1k resistor → opto pin 1 (anode), opto pin 2 (cathode) →
  ground/return. 1N4148 anti-parallel across the LED for reverse-spike protection.
- Opto transistor side: collector → 3.3V through a 10k pull-up, collector also → ESP32
  `PULSE_PIN` (GPIO 27), emitter → ESP32 GND.
- Idle state is HIGH; each pump pulse drives it LOW, so the firmware interrupts on the
  FALLING edge.

### NMEA2000 (Waveshare SN65HVD230 CAN transceiver)

- Board VCC → ESP32 3.3V, GND → GND.
- Board CTX → ESP32 GPIO 5, CRX → ESP32 GPIO 4.
- CANH/CANL → the boat's existing NMEA2000 backbone, via a drop cable/T-connector.
  The bus is already powered and terminated by the boat's network — this device just
  taps in, it doesn't power or terminate anything.
- The SN65HVD230 has no built-in 120Ω termination on most Waveshare boards, which is
  correct here since this device sits mid-network, not at a physical end of the
  backbone.

**This device is a passive listener, not a sender.** It never transmits or claims a
bus address — it only reads PGN 127505 (Fluid Level) messages that your boat's
existing tank sender is already broadcasting. It puts nothing new on the bus.

## Libraries required

Install via the Arduino Library Manager (or PlatformIO):

- **ArduinoJson** by Benoit Blanchon (v6.x)
- **NMEA2000** by Timo Lappalainen ([ttlappalainen/NMEA2000](https://github.com/ttlappalainen/NMEA2000))
- **NMEA2000_esp32** by Timo Lappalainen ([ttlappalainen/NMEA2000_esp32](https://github.com/ttlappalainen/NMEA2000_esp32))

`WiFi`, `WebServer`, `ESPmDNS`, `Preferences`, and `time.h` ship with the ESP32
Arduino core and need no extra install.

## Setup

1. Open `diesel_heater_pulse_monitor.ino` in the Arduino IDE (or your PlatformIO
   project) with the libraries above installed.
2. Edit the **USER CONFIG** block at the top of the file:
   - `WIFI_SSID` / `WIFI_PASSWORD` — your network credentials.
   - `DEVICE_NAME` — network hostname (default `CDHeater`, reachable at
     `http://CDHeater.local`).
   - `TIMEZONE` — POSIX TZ string for your location (used for the daily reset).
3. **Calibrate `ML_PER_PULSE`** for your specific pump — see [Calibration](#calibration)
   below. Do not trust the nominal datasheet figure; individual pumps vary.
4. Find your fuel tank's NMEA2000 instance — see [NMEA2000 tank setup](#nmea2000-tank-setup)
   below — and set `N2K_FUEL_TANK_INSTANCE` to match.
5. Flash the ESP32, wire up the opto-isolator and CAN transceiver as described above,
   and power it on. Watch the Serial monitor (115200 baud) for the assigned IP address.
6. Browse to `http://CDHeater.local` (or the printed IP) to see the dashboard.

## Calibration

Chinese diesel air heater dosing pumps nominally deliver roughly 0.02–0.03 mL per
pulse, but individual units vary enough that the datasheet number isn't reliable for
accurate totals. To calibrate:

1. Run the heater and count a known number of pump pulses (watch the Serial log, or
   time a fixed period at a steady burn rate).
2. Measure the actual fuel consumed over that period (e.g. by weighing the fuel
   reservoir before/after, or draining and refilling a measured volume).
3. Set `ML_PER_PULSE = measured_mL / pulse_count` in the sketch and reflash.

## NMEA2000 tank setup

Boats commonly have several tanks (fuel, fresh water, waste) each broadcasting PGN
127505 on their own **instance** number. Before the fuel-remaining/runtime estimate
will work, you need to identify which instance is your diesel tank:

1. Use an N2K diagnostic tool — e.g. Actisense NMEA Reader, a "CAN Reader" phone app,
   or your chartplotter/MFD's network/device list — to find PGN 127505 messages on
   the bus.
2. Note the **Instance** and **Fluid Type** your diesel tank sender reports.
3. Set `N2K_FUEL_TANK_INSTANCE` in the sketch to that instance number.
4. If the sender reports a fluid type other than "Fuel" (0) — some installations get
   mislabeled — set `N2K_FUEL_TYPE` to match, or set `FILTER_BY_FLUID_TYPE = false`
   temporarily while debugging to accept any fluid type on that instance.

If no PGN 127505 update for the configured tank is seen for `TANK_STALE_MS`
(default 30s), the dashboard marks the tank reading as stale instead of showing a
frozen number.

## Dashboard

The built-in web page (auto-refreshing every 2 seconds) shows:

| Card | Description |
|---|---|
| Burn Rate | Current fuel consumption, L/hr |
| Today | Fuel used since the last midnight reset, L |
| Lifetime | Total fuel used since first boot, L |
| Tank Level | Current tank level from NMEA2000, % |
| Fuel Remaining | Estimated litres left in the tank |
| Est. Runtime Left | Estimated hours the heater can run before the tank runs dry, at the current burn rate |
| Pulses | Raw pump pulse count |
| Uptime | Time since last boot |
| Wi-Fi Signal | RSSI, dBm |

"Est. Runtime Left" only populates when there's a fresh tank reading *and* the
heater is actively burning fuel (rate > 0); otherwise it shows `--`.

## JSON API

`GET /data` returns the current state as JSON, used by the dashboard and available
for your own scripting/integrations:

```json
{
  "rate_lph": 0.18,
  "today_l": 1.243,
  "total_l": 42.7,
  "pulses": 18432,
  "uptime_s": 3612,
  "rssi": -58,
  "tank_seen": true,
  "tank_stale": false,
  "tank_pct": 64.0,
  "tank_litres": 32.0,
  "tank_capacity_l": 50.0,
  "hours_remaining": 177.8
}
```

`tank_seen` is `false` until the first valid PGN 127505 message for the configured
instance arrives. `hours_remaining` is `null` when there's no fresh tank reading or
the heater isn't currently burning fuel.

## Notes / limitations

- This device only reads NMEA2000 tank data; it does not transmit anything to the
  bus, so it won't appear as a device in your MFD's network list and can't be used
  to *feed* tank data to other instruments.
- Daily totals reset at local midnight based on `TIMEZONE`; this requires NTP time
  sync to succeed on boot (needs internet/Wi-Fi access at startup).
- Persisted totals (`Preferences`/NVS) survive reboots and power loss but will be
  lost if the ESP32's flash is erased or the sketch is re-flashed with a different
  partition scheme that wipes NVS.
