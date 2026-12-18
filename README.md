# AntTracker - Web Edition

Antenna tracker for following a model aircraft or drone with a small high-gain antenna. This is a fork of [zs6buj/AntTracker](https://github.com/zs6buj/AntTracker) (Eric Stockenstrom, ZS6BUJ). It adds a **web-configurable ESP32 version** with **ELRS backpack support for Betaflight, iNav and ArduPilot**, and **smooth predictive tracking**.

[![Release](https://img.shields.io/github/v/release/MehmetAkifTSKRN/AntTracker?include_prereleases&label=release)](https://github.com/MehmetAkifTSKRN/AntTracker/releases)
[![Wiki](https://img.shields.io/badge/docs-wiki-blue)](https://github.com/MehmetAkifTSKRN/AntTracker/wiki)

> **Pre-release:** builds for all ESP32 targets. Field-tested with ArduPilot (MAVLink) and iNav (CRSF) through an ELRS backpack in the tracker-only WiFi setup.

## Features

**Web interface, no reflashing**
- The tracker broadcasts an open WiFi network, **AAT-Tracker**. Open **http://10.0.0.2** in a browser.
- Change every setting in the browser: input, protocol, heading source, ELRS binding phrase, servo limits and PWM, reverse, pins, WiFi and tracking tuning.
- Live status page, Set Home, motor test and jog sliders for calibration, settings export/import, and firmware update over WiFi.
- The display shows `10.0.0.2 AAT-Tracker open`.

**ELRS Backpack: CRSF and MAVLink**
- The tracker listens to the backpack over **ESPNOW and WiFi at the same time**.
- **CRSF** (Betaflight / iNav) and **MAVLink** (ArduPilot) are recognised packet by packet, so you don't change any setting when you switch aircraft.
- **Tracker-only setup:** the tracker joins the backpack's own WiFi and keeps tracking while QGroundControl / Mission Planner talk to the backpack directly. Nothing changes on the backpack or the ground station. Works for ArduPilot MAVLink and Betaflight/iNav CRSF alike.
- The ground station's WiFi session key is remembered, so after a tracker reboot tracking resumes at once without reconnecting the ground station or restarting the radio.
- Alternatively, an optional **ground-station relay** lets the ground station use the backpack link through the tracker's WiFi.

**Smooth tracking**
- Between telemetry packets the tracker predicts the aircraft's position and updates the servos 50 times a second, instead of jumping once per packet.
- In simulation: about 5x lower pointing error, and steps of about 1° instead of jumps up to 7.6°.
- Servos are driven in fine steps, with flip hysteresis for 180/180 servo pairs.

**Also**
- MAVLink, CRSF, FrSky S.Port / F.Port, LTM and NMEA over UART.
- Heading sources: FC GPS, FC compass, tracker compass, or tracker GPS + compass.
- Home position saved, and restored after a power loss.

## Quick start
1. Flash the `*-factory.bin` from [Releases](https://github.com/MehmetAkifTSKRN/AntTracker/releases) at address `0x0`, or build from source (see below).
2. Join the WiFi **AAT-Tracker** (no password) and open **http://10.0.0.2**.
3. Go to *Settings → Telemetry input*, enter your **ELRS binding phrase**, then click *Save & reboot*.
4. Place the aircraft next to the tracker with its nose pointing the same way as the antenna at rest. Wait for a GPS fix, then press the **Set button** (or *Actions → Set Home*).
5. Fly.

**Backpack in WiFi mode, ground station connected as usual:** in *Settings → Join ELRS backpack WiFi*, tick **Join the backpack's own WiFi** and *Save & reboot*. The tracker's own WiFi then moves to **http://10.0.1.2**. For ArduPilot, switch the tracker on before your phone/PC first connects to the backpack. Details and alternatives: [ELRS Backpack Setup](https://github.com/MehmetAkifTSKRN/AntTracker/wiki/ELRS-Backpack-Setup).

> The join-backpack-WiFi mode is newer than the `v3.0.0-web` release binaries. Build from source to use it.

## Build from source
```
git clone https://github.com/MehmetAkifTSKRN/AntTracker.git
cd AntTracker/source/pio/Web/v3.0.0
pio run -e esp32-devkit-v1 -t upload
```
Supported boards: ESP32 DevKit / WROOM, NodeMCU-32S, TTGO T-Display, ESP32-S2 (Mini / DevKit), ESP32-S3, ESP32-C3. See [Installation and Flashing](https://github.com/MehmetAkifTSKRN/AntTracker/wiki/Installation-and-Flashing).

Desk test without an aircraft: `python tools/telemetry_sim.py --proto mavlink` (see [Desk Testing](https://github.com/MehmetAkifTSKRN/AntTracker/wiki/Desk-Testing)).

## Documentation
- [Wiki home](https://github.com/MehmetAkifTSKRN/AntTracker/wiki)
- [Web Interface](https://github.com/MehmetAkifTSKRN/AntTracker/wiki/Web-Interface)
- [Settings Reference](https://github.com/MehmetAkifTSKRN/AntTracker/wiki/Settings-Reference)
- [ELRS Backpack Setup](https://github.com/MehmetAkifTSKRN/AntTracker/wiki/ELRS-Backpack-Setup)
- [Tracking and Prediction](https://github.com/MehmetAkifTSKRN/AntTracker/wiki/Tracking-and-Prediction)

## Repository layout
| Path / branch | Contents |
|---|---|
| `web-config` branch, `source/pio/Web/v3.0.0/` | This web edition (PlatformIO project, ESP32) |
| `source/pio/Beta/…`, `source/arduino/…`, `archives/` | ZS6BUJ's original versions, unchanged |
| `master` branch | Identical to the original repository |

The original firmware also supports Teensy, STM32 and ESP8266. This web edition is ESP32 only.

## Credits and license
Original AntTracker by **Eric Stockenstrom (ZS6BUJ)**, see [zs6buj/AntTracker](https://github.com/zs6buj/AntTracker) and its wiki.
Licensed under the GNU General Public License: see [LICENSE](LICENSE), which is GPL v3. The original source file headers refer to GPL v2. Provided as-is, without any warranty.
