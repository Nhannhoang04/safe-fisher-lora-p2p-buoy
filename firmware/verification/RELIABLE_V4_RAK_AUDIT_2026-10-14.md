# SF8 buoy reliability comparison and ACK observer recovery

Scope: standard Heltec V4 buoy, L76K on its 8-pin GNSS connector, and the
canonical RAK buoy. SF12 was not changed.

Both buoy adapters use the same protocol/configuration headers and source
packet creation logic. Source IDs start at 1 after a real MCU restart, with
a random session. USB removal with continued external power need not restart
the MCU. Relays preserve the original source/session/ID.

`SAFE_FISHER_IMPLICIT_NEXT_ACK=1` disables the scheduleAck call. Legacy type-2
decoding remains for compatibility; current nodes do not schedule ACK_NEXT.
A matching relay DATA rebroadcast confirms the next hop only. ACK_MOTHER
confirms end-to-end delivery. Critical SOS continues slow probes until Mother
confirmation; a FIRST_FIX can supersede an earlier ALERT. No mesh scheduler,
retry timing, packet format or PHY changes were needed in this audit.

The previous observer had one pending delivery, so interleaved heartbeat/SOS
could prematurely fail it. All four distributed SF8 AdaptiveSfManager headers
now retain 32 distinct transmitted keys in a fixed array. Open deliveries are
independent. A 60-second deadline records failure; matching late proof repairs
that sample while retained. Already confirmed keys and duplicate echoes cannot
create extra successes. Attempt timeouts/retries remain cumulative. Evicted
keys cannot be repaired by late proof. ACK% does not replace E2E Mother KPIs.
All five sketch adapters only print IACK MATCH for a newly credited observer
confirmation; RX logs still show duplicate echoes.

L76K setup remains RX38/TX39 at 9600, power34 LOW, wake40 HIGH, reset42 LOW
for 150 ms then HIGH after a 1-second power warmup. Initialization delays occur
before radio operation. UART_BYTES/NMEA_OK/NMEA_BAD/UART_AGE_MS distinguish
serial reception from location acquisition. The bundled Heltec parser accepts
GN as well as GP RMC/GGA sentences. Real GNSS reception remains unverified.

Verification:

- Complete verification/run.ps1 PASS; distributed header checks PASS.
- 445 targeted assertions; identical RAK/V4 frames and schedules during
  180 seconds of lost connectivity, then echo and Mother receipt recovery.
- Wrong-session receipt does not confirm the active SOS; no ACK_NEXT scheduled.
- Observer tests cover interleaving, late proof, duplicate proof, bounded
  eviction, retry accounting and millis rollover.
- Existing recovery model 80/80; collision model 240/240; lossy/strict model
  99/100 within its deadline. These are simulations, not RF measurements.
- V4 hardware compile PASS: flash 364817, static RAM 38520 bytes.
- RAK hardware compile PASS: flash 120576, static RAM 28200 bytes.
- R1/R2/Mother changed observer/log source passes host compilation; their
  existing hardware binaries were not rebuilt in this audit.

Current V4 image: .build_heltec_v4_buoy/SAFE_FISHER_HELTEC_V4_BUOY.ino.merged.bin
(flash at 0x0), or upload its sketch with standard V4 and USB CDC enabled.
No board was flashed automatically. Test with Mother present to evaluate E2E.

## GPS follow-up: GPIO INIT=2

Field log S=A0A38B50 at uptime 245-395 seconds reports UART_BYTES=0,
NMEA_OK=0. This confirms no UART input, not weak satellite acquisition.
Inspection of installed ESP32 core 3.3.11 esp32-hal-gpio.c found digitalWrite
rejects pins not yet registered by pinMode. The previous V4 initializer wrote
wake HIGH before pinMode and never reasserted it afterwards.

Fixed only V4 GNSS initialization to call pinMode before writes; added boot
GPIO readings with INIT=2. Real hardware initializer is now used by host
verification instead of a no-op GNSS stub. Strict GPIO simulation checks
ordering, wake during warmup/reset and the 150 ms reset pulse. Full host suite
PASS (1598 targeted assertions), V4 compile PASS: flash 364917, static RAM
38520 bytes. Other node firmware and ACK/mesh/PHY sources were not changed
in this follow-up. UART/NMEA reception still needs confirmation after upload.

## Staged GNSS correction: INIT=4

The user-supplied review identified reversed ESP UART pins. Verified against
installed official Heltec Factory_Test/WiFi_LoRa_32_V4_FactoryTest gps_test(),
which calls Serial1.begin(9600,SERIAL_8N1,39,38). Meshtastic runtime uses
GPS_RX_PIN=39/GPS_TX_PIN=38 and passes them as ESP RX/TX; its variant comments
are inconsistent. Prior documentation based on those comments was wrong.

Changed only V4 BuoyHardware UART mapping to RX39/TX38 and boot marker to
INIT=4, with test stub capturing actual UART begin arguments. Full host suite
PASS (2351 targeted assertions), V4 hardware compile PASS: flash 365237,
static RAM 38520 bytes. Original four sketches and shared mesh/observer/PHY
sources were not modified in this stage. Field reception is still unverified.
See SAFE_FISHER_STAGED_PLAN.md for GPS/baseline/ACK-V2/PHY stage gates.
