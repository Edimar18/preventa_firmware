# PREVENTA firmware

ESP32 Main and ESP32-CAM source for the post-defense revision of 29 November 2026.

## Build and flash

Use ESP32 Arduino core 2.0.17, ArduinoJson 7.4.3, DHT sensor library 1.4.7,
Adafruit Unified Sensor 1.1.15 and TensorFlowLite_ESP32 1.0.0.

- Main: `ESP32-MAIN-FINAL/PREVENTA_ESP32_Main`, ESP32 Dev Module, Huge APP partition.
- Camera: `ESP32-CAM-FINAL/PREVENTA_ESP32_CAM`, AI Thinker ESP32-CAM, PSRAM enabled.
- Flash **both boards** for the new UART protocol. The existing MobileNetV1 weights
  and center 96 x 96 model input are preserved.
- Keep the unit's existing private `secrets.h`. Public builds use placeholders.
  A new compiled device ID clears old Wi-Fi/owner cache; do not change identity
  during an ordinary update. After an ownership transfer, the operational key
  and AP password live in the saved configuration. **Do not erase flash/NVS**
  when updating a transferred unit; the factory key is intentionally revoked.

```
arduino-cli compile --fqbn esp32:esp32:esp32:PartitionScheme=huge_app ESP32-MAIN-FINAL/PREVENTA_ESP32_Main
arduino-cli compile --fqbn esp32:esp32:esp32cam ESP32-CAM-FINAL/PREVENTA_ESP32_CAM
python3 -m unittest discover -s firmware_tests -v
node firmware_tests/ap_setup_test.cjs
```

No device API key, personal recipient, Wi-Fi password, service-account file or
VPS private key belongs in this repository. TLS origin/CA are in `remote_config.h`.

## User setup

The PWA at https://preventa.zhoulopagalan13.workers.dev is the only account UI.
Sign up/sign in there; open Devices and scan the activation QR. Hold GPIO33 for
at least 3 seconds and release to open the protected AP. Use its Wi-Fi QR/details
and open http://192.168.4.1. Save home 2.4 GHz Wi-Fi; keep the AP open until it
reports Connected, then reconnect the phone to the internet and finish adding
the device. The physical authorization window lasts 5 minutes; no typed PIN.
Old printed https://preventa.duckdns.org/setup/#device=...&code=... links redirect
to the PWA while preserving the private fragment.

AP contains only Wi-Fi setup, live readings and three calibration buttons.
Tier simulations, SMS/relay tests and image-preview HTTP routes are removed.
Activated devices keep readings, push eligibility and alert-image uploads available while the AP is open and home Wi-Fi is connected. Serial development commands remain. The camera reset adjusts exposure and white
balance; it does not train the model to recognize the room.

Below Tier 3, a short button press retains software standby/resume. At Tier 3+
it acknowledges/hushes the buzzer for 120 seconds without stopping monitoring;
escalation cancels the hush. The buzzer begins at Tier 4. Standby pauses monitoring
and has the existing 45-minute automatic resume; it is not a physical power off.

## Current measurement

Unplug all monitored loads, use the normal supply and let it settle. Set zero
current in AP setup. Five 200 ms windows estimate median offset/noise, rejecting
clipping, drift and excessive RMS noise; a failed attempt keeps the saved value.
Live AC current uses RMS around the calibrated zero and subtracts measured
unloaded noise power. ADC divider compensation remains 3.0; verify actual wiring.

In PWA Devices, select 05B/5A (185 mV/A), 20A (100 mV/A), or 30A (66 mV/A) **only
after checking the chip**. Unknown retains the legacy 185 mV/A assumption and is
not a verified current measurement. Zero calibration cannot identify the range,
repair wiring or establish the circuit/relay's safe rating. The inherited current
alarm bands (8/10/12 A) were not validated for an unknown/5A module in this release.

## Local camera policy and uploads

CAM targets one local inference every 2 seconds and skips work while busy; this
is a scheduling target, not measured end-to-end latency. Normal frames stay on
CAM. Main counts 3 of the last 5 fresh >=80% fire results, expires evidence after
12 seconds and clears confirmation after 3 fresh <60% results. Duplicate frame
IDs do not count. Confirmed visual-only evidence creates at least Tier 3; physical
corroboration/fusion can escalate. Severe physical-sensor rules remain independent.
A persistently wrong model output can still cause a false alert; these are new
engineering settings requiring ambient/fire field validation.

After an alert reading has been acknowledged, Main requests a fresh alert frame
and its matching score. There are at most 3 attempts per incident, minimum 15 s
apart, for onset/escalation or retries. Backend stores only a fresh current-owner
Tier3+ alert context, links the event and deduplicates capture IDs. Cloud images
are private authenticated API resources; routine captures are rejected.

## Ownership transfer

Seller creates a private 15-minute invitation in PWA, confirming their password.
Buyer uses their own account, scans it and supplies a new room/home/recipient.
Hold the device button to open the physical setup window. Keep the device online.
It receives an empty-recipient handover config, atomically saves the new key/AP
password, and ACKs with the new key. Backend then changes ownership and revokes
the old key; a second config ACK enables buyer alerts. Offline is pending, never
complete. Historical data remains scoped to the seller's ownership period.
The buyer can retrieve the new AP password inside PWA. Factory claim QR is never
reused; Wi-Fi reset does not release ownership.

Software tests and compilation do not prove physical performance, SMS delivery,
camera field accuracy or electrical safety. Complete the physical acceptance
checks after flashing. Do not repeat old firmware measurements as results of
this revised algorithm.
