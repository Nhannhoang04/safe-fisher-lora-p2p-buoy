# SAFE FISHER – Maritime Rescue Positioning Buoy

Graduation Thesis (2026, Team of 2) — *University of Technical Education – The University of Da Nang*.  
A maritime rescue positioning buoy prototype using **LoRa P2P Multi-hop (922 MHz)** communication to relay distress signals and GNSS coordinates to a shore/mother receiver.

> **Note:** This system uses a custom **LoRa P2P Multi-hop** application-layer protocol (not LoRa Mesh).

---

## My Contributions
- - **Hardware & RF Testing:** Jointly designed/integrated the hardware and conducted outdoor RF field tests with my teammate.
- **Firmware:** Co-developed the LoRa P2P Multi-hop firmware and protocol logic collaboratively across a team of two.

## Hardware Architecture
- **Beacon Node (Buoy):** Heltec WiFi LoRa 32 V4/V4.3 (`ESP32-S3`, `SX1262`) + `L76K` GNSS + external antenna
- **Relay Nodes (×2) & Mother Node (×1):** Heltec WiFi LoRa 32 V3.2 (`ESP32-S3`, `SX1262`, OLED)
- **Prior Evaluation:** RAK4630 / RAK4631 (`nRF52840 + SX1262`)
- **Safety & Power:**
  - Dual `KY-024` Hall-effect sensors (`GPIO4`, `GPIO6`) with consensus logic before entering `DOCKED`/Deep Sleep (single-sensor mismatch does not cancel SOS)
  - Warning LED driven via `SS8050` BJT transistor (`GPIO47`)
  - Qi 5 V/1 A docking charger, 2S battery pack with BMS, DC-DC buck converter
  - Multi-tier 3D-printed PETG buoy enclosure with mica lid, rubber gasket, and SMA/cable glands

## RF & Protocol Overview
- **RF Parameters:** 922 MHz (920–923 MHz LPWAN band, ref. QCVN 122:2020/BTTTT), `SF8`, `BW 62.5 kHz`, `CR 4/5`, configured Tx power `20 dBm`
- **Multi-hop Protocol (max 2 relays, fixed PHY):**
  - Packet ID (`source_id`, `session_id`, `seq_num`), TTL/hop-limit, deduplication cache, suppression/backoff, bounded retries
  - Mother-only end-to-end `ACK_MOTHER` (relay nodes do not generate ACKs)
  - Supports comparing `ACK_MODE` vs. `DATA_ONLY`
- **Message Sequence:** `ALERT/SOS` (sent immediately before GNSS lock) → `FIRST_FIX` → `POSITION` (drift update + data age) → `HEARTBEAT` (context recovery if Mother powers on late)

## Preliminary Test Results & Known Notes
- **Beach handheld RF tests (Nov 2026):**
  - ~1 km: RSSI ≈ `-90 dBm`
  - ~3 km: RSSI ≈ `-110 dBm`, SNR ≈ `2–3 dB`
- **In Progress:** Synchronized logging setup to measure PDR, end-to-end latency, retry count, and Time-on-Air.
- **Known Hardware Note:** Measured `KY-024` `D0` output at ~5.6 V (at ~5.7 V supply) vs. ESP32-S3's 3.3 V GPIO limit — logic-level protection/shifting is required in hardware revision.

## Repository Structure
- `firmware/` – Source code for Beacon, Relay, and Mother nodes
- `hardware/` – Wiring diagrams, power notes, and 3D enclosure files
- `docs/` – Block/FSM diagrams and RF beach test notes
- `media/` – Hardware photos and test setup images

## How to Build & Run
- Arduino IDE / PlatformIO, board target, và tên các thư viện đã dùng)*
