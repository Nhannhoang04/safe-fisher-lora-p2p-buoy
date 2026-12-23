# Heltec V4 replacement buoy, SF8/BW62.5

This is an additional buoy sketch for the standard Heltec WiFi LoRa 32 V4
(not the V4 R8). Node ID is `01`. It uses the canonical SF8 protocol headers
through forwarding includes, so ACK, TTL, dedup and retry behavior stay shared
with the existing RAK buoy. Upload the complete folder.

Board: `esp32:esp32:heltec_wifi_lora_32_V4:CDCOnBoot=cdc,LORA_FEM_TYPE=1`.
Profile: 922 MHz, SF8, BW62.5, CR4/5, configured TX 20 dBm, private sync 0x12.
The configured chip TX setting is not a measurement of V4 antenna-port power;
the V4 has an external RF front end. RF comparison requires matched conditions.

> **BẮT BUỘC trước mỗi lần Upload từ Arduino IDE:** chọn
> `Tools > LoRa FEM Type > USE_KCT8103L_PA`. Menu mặc định là
> `USE_NONE_PA`; `build.options.json` cũ **không** thay thế lựa chọn menu.
> Nếu để mặc định, FEM bị compile out và bản mới sẽ không điều khiển KCT8103L.
> Giữ `LoRa External FEM Receive Gain: Disabled (default)` cho baseline LNA tắt.

Current FEM build (2026-11-01): `7DE4388BC1B6390B...` flashed with
`USE_KCT8103L_PA`; direct close-range DATA/ACK_MOTHER PASS. Host suite:
2403 regression / 5672 KPI PASS. 10–15 km is **NOT RUN**. LNA remains
bypassed (`LORA_RX_LNA=1`) as the baseline.

## OLED current-session fix (2026-10-15)

The V4 buoy display now accepts only source01 frames whose session matches
its own current boot session. Old DATA/receipts still reach the mesh core as
before, but cannot retire the local display session or pin OLED to an old ID.
Regression reproduces AD6B6EC1/ID1 followed by relayed C79A00DF/ID3 and
checks the current display can advance to ID5. Other-source frames and
duplicates cannot replace/refresh it. No mesh/ACK/PHY/GNSS changes.
Historical host suite at that time: 2361 targeted assertions PASS (simulation,
not OLED hardware proof; current suite is 2403/5672 above).
Separate build directory: .build_v43_oled_session_fix. No automatic upload.
Arduino compile PASS: flash365909 bytes, staticRAM38520 bytes; versus the
saved KCT8103L baseline, flash+20 bytes and staticRAM unchanged. FQBN:
esp32:esp32:heltec_wifi_lora_32_V4:CDCOnBoot=cdc,LORA_FEM_TYPE=1.
The merged.bin in that separate build directory is for standard V4.3 only
(flash offset0x0); it is not a V3/R8 or SF9 image. No RF/OLED validation was
claimed for that historical build until it was uploaded and tested.

## GNSS wiring

The V4 has a connector, not a built-in GNSS receiver. Attach a compatible
3.3 V UART NMEA module. Standard V4 wiring in `BuoyHardware.h`:

- Module TX -> ESP GPIO39 (UART RX).
- Module RX <- ESP GPIO38 (UART TX).
- INIT=4 corrects reversed UART pins in INIT=1..3. Verified with Heltec's
  installed WiFi_LoRa_32_V4_FactoryTest gps_test(): Serial1.begin(9600,
  SERIAL_8N1,39,38), and Meshtastic GPS::createGps(), which passes
  GPS_RX_PIN=39 as ESP RX and GPS_TX_PIN=38 as ESP TX. The variant comments
  are misleading; use the actual UART begin call rather than those comments.
- GNSS power enable: GPIO34, active LOW.
- L76K wake: GPIO40 HIGH; reset: GPIO42 active LOW. At boot, enable power,
  wait 1 second, pulse reset LOW for 150 ms and release HIGH. These waits
  occur before radio initialization, not in the RX/TX loop.
- GPIO initialization revision 2 sets pinMode before digitalWrite. ESP32
  Arduino 3.3.11 rejects writes to pins not yet registered as GPIO; the previous
  order could leave wake40 LOW. Look for `[GPS GPIO] INIT=4` after upload,
  with POWER34=0 WAKE40=1 RESET42=1. These are GPIO readings, not a measurement
  of the module supply voltage or proof of received NMEA data.
- INIT=3 also waits 500 ms after UART begin, sends PCAS03 to enable GGA/RMC,
  waits 250 ms and sends PCAS06 to query L76K software version. TX-only flush
  preserves received bytes. These startup commands follow the Meshtastic L76K
  command strings; the firmware does not assume that transmission means success.
- UART: 9600 baud. Change `BUOY_GNSS_BAUD` if the module uses another baud.
- Common ground; verify the connector pin order before attaching a module.

References:
https://resource.heltec.cn/download/WiFi_LoRa_32_V4/datasheet/WiFi_LoRa_32_V4.2.0.pdf
https://github.com/meshtastic/firmware/blob/master/variants/esp32s3/heltec_v4/variant.h

The inherited SOS button configuration is unchanged: when the button pin is
disabled, this experimental sketch publishes ALERT on boot. FIRST_FIX is
published when a valid GNSS fix becomes available. GNSS absence does not
prevent radio testing, but coordinates are unavailable.

GPS diagnostics now include `UART_BYTES`, `NMEA_OK`, `NMEA_BAD` and
`UART_AGE_MS`. Increasing NMEA_OK without a fix proves valid GPS messages
arrive, not that satellites are acquired. Zero UART_BYTES means no received
serial data; inspect power/connector/module before blaming sky visibility.

## Boot and packet IDs

Both RAK and this buoy start sourceId at zero in RAM; the first published
packet after a real MCU restart is ID=1 in a new random session. No packet
counter is restored from flash. Relays preserve the source packet key.
Removing USB while external power remains does not necessarily restart the
MCU, and must not reset its packet sequence. To test, press RESET or remove
all power sources, reconnect and look for `[BUOY BOOT] S=... NEXT_ID=1`.
Old relay echoes can still carry IDs from an earlier session: compare S too.

## Radio and ACK testing

Turn the RAK buoy off before using this board: both use node ID `01`.
Keep R1/R2/Mother on matching SF8/BW62.5 firmware. A V4 flashed as this buoy
is no longer Mother; end-to-end testing needs another board running Mother.
Do not use this SF8 image in the SF12 network.

1. Buoy + R2 only: match `(source, session, ID)` in DATA/echo logs and inspect
   `[IACK]`, `NEXT=1`, RX errors and timeout counts. `MOTHER=0` is expected.
2. Add Mother: inspect `ACK_MOTHER`, `MOTHER=1` and E2E latency at the buoy.
3. Disconnect the route temporarily: critical SOS/FIRST_FIX must remain pending
   and use slow probes; reconnect and check eventual confirmation.

`ACK%` is recent observed delivery evidence, not a promise of 100% RF delivery.
The observer retains the last 32 distinct transmitted packet keys in fixed
memory. Interleaved packets remain independent; a 60-second deadline records
a failure, and matching late echo/Mother proof repairs that retained sample.
Duplicates do not add successes. RETRY and ACKTO keep their historical counts.
The displayed ACK percentage is eventual observed evidence within this bounded
history, not first-attempt success or end-to-end Mother confirmation.
Use matched packet keys and the E2E state for field delivery conclusions.

Compilation and host simulations do not establish RF performance on hardware.

## Verified build (2026-10-14, historical)

At that time (historical), the full host suite passed with 2351 targeted
regression assertions and the replacement-buoy test separating implicit hop
confirmation from Mother proof.
The actual GNSS initializer now runs in the host tests; GPIO simulation checks
that writes occur after pinMode and wake stays HIGH during the reset sequence.
The SF8 lossy models report 99/100 deliveries within the simulated deadline;
this is not a 100% RF delivery claim.

Hardware compile with ESP32 core 3.3.11 and Heltec library 2.1.6: PASS.
Historical L76K GPIO INIT=4 build (2026-10-14): flash 365237 bytes
(27%), static RAM 38520 bytes (11%). Compilation PASS. The keyed ACK observer
adds 600 static RAM bytes compared with the preceding GPS diagnostic build.
RAK hardware compile also passes: flash 120576 bytes, static RAM 28200 bytes.
Use Heltec's bundled `HT_TinyGPS++.h`, avoiding duplicate TinyGPSPlus symbols.

Firmware artifacts for the current FEM build:

- `build/esp32.esp32.heltec_wifi_lora_32_V4/SAFE_FISHER_HELTEC_V4_BUOY.ino.bin`:
  application image.
- `build/esp32.esp32.heltec_wifi_lora_32_V4/SAFE_FISHER_HELTEC_V4_BUOY.ino.merged.bin`:
  whole image for esptool at address `0x0` (includes bootloader and partitions).

Normal Arduino upload: open `SAFE_FISHER_HELTEC_V4_BUOY.ino`, select standard
Heltec V4 with USB CDC and `LORA_FEM_TYPE=1`, select its COM port and upload.
No hardware upload or RF field test was performed during the historical
2026-10-14 build; the current FEM build status is stated above.
