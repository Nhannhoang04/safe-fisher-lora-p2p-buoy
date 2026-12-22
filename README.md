# SAFE FISHER – Maritime Rescue Positioning Buoy

Graduation Thesis (2026, Team of 2) — *University of Technology and Education – The University of Da Nang*, Vietnam.

**SAFE FISHER** is a local maritime rescue positioning buoy **prototype** for vessel groups (e.g., fishing boats or tour vessels operating off-grid without cellular/Internet coverage). Using **LoRa P2P Multi-hop (922 MHz)** over a partial mesh topology with controlled flooding, it sends early distress alerts before GNSS lock, forwards position updates across up to two relays, and provides end-to-end receipt confirmation (`ACK_MOTHER`) to the buoy.

> **Scope & Disclaimer:** SAFE FISHER is a **supplementary local rescue prototype** — it does **not** replace certified maritime safety equipment (`EPIRB 406 MHz`, `AIS` / `AIS-MOB` / `AIS-SART`, `VHF/DSC`). The protocol is custom **LoRa P2P Multi-hop** (partial mesh + controlled flooding), **not** LoRaWAN, **not** a full mesh, and **not** a dynamic pre-computed routing protocol (Dijkstra/AODV/OLSR). Documentation below reflects the firmware analysis notes (`Mesh V8`), hardware logs, and host verification report as of **December 2026**.

---

## My Contributions

- **Hardware & RF Testing:** Jointly integrated the hardware and conducted outdoor RF field tests with my teammate.
- **Firmware:** Co-developed the LoRa P2P Multi-hop firmware and protocol logic collaboratively across a team of two.

---

## System Architecture

```text
  Buoy (0x01)  <------- LoRa P2P (922 MHz) ------->  Mother (0xF0)
     |  \                                               /  |     |
     |   \                                             /   |     +--> USB / Serial bridge
     |    +------>  Relay 1 (0x21) <--> Relay 2 (0x22) +   |               |
     |                                                     |               v
     +------------- feasible logical links ----------------+         Dashboard JC
                                                                 (480x272 LCD, SD map)

  [ESP32-C3 + INA226] : Independent high-side power monitor (decoupled from SOS control)
```

*Arrows represent feasible RF links, not guaranteed simultaneous connectivity. Broadcast address: `0xFF`.*

| Subsystem | Node ID / Role | Hardware | Key Responsibility & Boundary |
| :--- | :--- | :--- | :--- |
| **Buoy (Beacon)** | `0x01` | Heltec WiFi LoRa 32 V4/V4.3 (`ESP32-S3`, `SX1262`, `KCT8103L` FEM), `L76K` GNSS, OLED, dual dock sensors, `1 W` LED (`XL4001` + `SS8050`) | Triggers SOS, acquires GNSS, flashes warning LED, awaits `ACK_MOTHER`, manages dock/sleep lifecycle. *Receiving ACK does not confirm victim safety.* |
| **Relay 1 & Relay 2** | `0x21`, `0x22` | Heltec WiFi LoRa 32 V3.2 (`ESP32-S3`, `SX1262`, OLED) | Equal forwarding peers for `DATA` and `ACK_MOTHER`. R1 has timing priority on direct Buoy frames; R2 runs independently (not failover-only). |
| **Mother** | `0xF0` | Heltec WiFi LoRa 32 V3.2 | Receives rescue packets, issues `ACK_MOTHER`, streams telemetry over USB/serial. *Not a LoRaWAN gateway; cannot determine real vs. false alarms.* |
| **Dashboard JC** | Operator HMI | `JC482` (`480×272` LCD, `303×153` SD map), `SAFE_FISHER_JC_V34_IN_V33` | 4 tabs (*Rescue, Devices, Incidents, Technical*), bounded `IncidentStore` (8 active / 8 archived / 2 pending), dual-slot journal (`sf-jc-v34` a/b, CRC + readback). *Operator verdict does **not** remotely turn off SOS.* |
| **Power Monitor** | Measurement only | `ESP32-C3` + `INA226` (`R100` `0.100 Ω` shunt, `I2C SDA4/SCL5`, USB powered) | Logs high-side voltage, current, power, and energy independently. *Zero control over SOS state.* |

*Prior hardware evaluation:* `RAK4630` / `RAK4631` (`nRF52840 + SX1262`) was initially evaluated prior to adopting Heltec boards.

---

## Key Features & Protocol Design (`Mesh V8`)

*Values in this section are taken from the firmware analysis documentation for the active Hall branches (`DOCKED_REPORTED_V1` and `DOCKED_REPORTED_V1_SF9_BW125`).*

### Routing & Multi-Hop Topology
- **5 feasible `DATA` paths:** `P→M`, `P→R1→M`, `P→R2→M`, `P→R1→R2→M`, `P→R2→R1→M`.
- **Hop Limit:** `MAX_HOPS = 3` (at most 2 intermediate relays; source starts at `hop = 0`, `ttl = 3`). Relays digitally decode and retransmit frames (not analog RF repeaters).
- **Bidirectional Round-Trip:** `ACK_MOTHER` may return via any viable link (not locked to the reverse `DATA` path). In a worst-case 3-hop link each way, one full exchange requires at least **6 sequential transmissions** (excluding duplicates/retries).
- **Illustrative Reliability Trade-off** *(theoretical independent-hop assumption only)*: at `p = 0.95` per hop and `H = 3`, one-way probability is `0.95³ ≈ 85.74%` and round-trip is `0.95⁶ ≈ 73.51%`. Actual marine links experience correlated fading, collisions, and retries.

### Frame Formats & Packet Identity
- **Protocol header:** Magic `0xD8`, version `8`, `DATA` (type `1`, **44 B**), legacy `ACK_NEXT` (type `2`, **18 B**, decode/diagnostic only — not scheduled in implicit mode), `ACK_MOTHER` (type `3`, **44 B** full-frame receipt).
- **Source Key:** `(origin/source, session, message ID)` remains unchanged across relays; `sender`, `hop`, `TTL`, and per-hop `token` update per transmission. `session` is generated non-zero via `esp_random()` on each cold boot / deep-sleep wake.
- **Rescue Event Sequence:**
  1. `ALERT` — transmitted immediately upon SOS trigger without waiting for GNSS lock.
  2. `FIRST_FIX` — first valid buoy coordinate after activation; supersedes pending `ALERT` retry responsibility while keeping the old entry for dedup/late-ACK matching.
  3. `POSITION` — periodic every **60 s** after `gotFix` *(check `flags` and `age`, as stale coordinates can still be transmitted if fix drops)*.
  4. `HEARTBEAT` — periodic every **60 s** when no GNSS fix has ever been acquired (liveness indicator).
- **Advisory Frame (`DOCKED_REPORTED_V1`):** Separate envelope (`magic 0xDA`, `v1`, `22 B`, `CRC-16`, default `1` attempt) notifying Mother that dock conditions were detected. Informational only — never cancels SOS or closes an incident.

### Three-Layer Confirmation & Reliability Mechanics
1. **`TX_DONE` (Local Radio):** Confirms SX1262 finished transmitting; proves nothing about reception.
2. **`Implicit ACK` (Intermediate):** Buoy overhears a rescue node rebroadcast the exact same `DATA` key; proves a relay received and forwarded it, **not** Mother reception.
3. **`ACK_MOTHER` (End-to-End):** Generated strictly by Mother referencing the exact key; halts retry/probe for that key only — **never turns off SOS, LED, or confirms rescue**.

- **Contention Control & Recovery:** Single half-duplex radio per node with `RX busy guard` (~`4.5 s`), `TX watchdog` (`9 s`), bounded queues (`48` data entries, `12` ACK job slots, `8`-slot RX ring), random backoff (`250 ms` guard + `500–2299 ms` standard relay; `250 ms` + `4200–6199 ms` R2 direct from Buoy), `6200 ms` receipt reservation, retry window `7.7–11.199 s` post-TX (threshold `6`), critical probes (`45–60 s` Buoy / `60 s` quiet relay), `30 s` minimum receipt re-arm, and `120 s` E2E SLA (`MOTHER_FAIL` logs an SLA miss while still accepting late ACKs). Priority order: `FIRST_FIX → ALERT → POSITION → HEARTBEAT`; ACK jobs preempt opportunistic advisory/OLED updates (no mid-TX preemption).

---

## RF Profiles (Adaptive Switching Disabled)

Both branches operate at **922 MHz** (920–923 MHz LPWAN band referenced in QCVN 122:2020/BTTTT & 01/VBHN-BKHCN 2025; *applicable P2P licensing/limits must be re-verified before outdoor transmission*), `CR 4/5`, configured `20 dBm` *(not measured antenna-port power, especially with V4 FEM)*, private sync `0x12` (register `0x1424`), with adaptive switching **off**.

| Parameter | Baseline (`DOCKED_REPORTED_V1`) | Test Target (`SF9_BW125`) |
| :--- | :---: | :---: |
| Frequency / CR / Sync | `922 MHz` / `4/5` / `0x12` | `922 MHz` / `4/5` / `0x12` |
| SF / BW | `SF8` / `62.5 kHz` | `SF9` / `125 kHz` |
| `Tsym` / Bitrate `Rb` | `4.096 ms` / `1562.5 bps` | `4.096 ms` / `1757.8 bps` (`+12.5%`) |
| Theoretical `ToA` (44 B, `Npre=8`, `CRC=1`, `IH=0`, `DE=0`) | `328.704 ms` | `287.744 ms` (`−12.46%`) |
| Ideal 6-tx airtime (3 DATA + 3 ACK) | `1.972 s` | `1.726 s` |

*Note:* Doubling BW raises integrated noise by ~`3.01 dB` vs. ~`2.5 dB` assumed SF9 SNR advantage; `SF9/BW125` is targeted for network airtime/energy trade-off testing, **not** assumed longer range.

---

## Hardware Branches (Strictly Separated)

### 1. Active Hall-Sensor Branch (`DOCKED_REPORTED_V1` / `SF9_BW125`)
- **Dock Sensors:** Dual `KY-024` (`GPIO4`, `GPIO6`, `INPUT_PULLUP`), magnet = `HIGH`, no magnet = `LOW`; `5000 ms` dock verification, `200 ms` undock/mismatch verification, `EXT1 ANY_LOW` wake.
- **GNSS (`L76K`):** UART (`ESP RX=39`, `TX=38`, `PWR=34` active-`LOW`, `WAKE=40`, `RST=42` active-`LOW`, `9600` baud) parsed via `TinyGPSPlus`.
- **Warning LED (`GPIO47`):** `SS8050` NPN controlling `XL4001` constant-current driver for `1 W` LED; updated 01 Dec 2026 to non-blocking `100 ms ON / 59,900 ms OFF` (`60 s` period, `0.167%` duty).
- **Power & Mechanics:** 2S `2200 mAh` Li-ion (`7.4 V` nom / `8.4 V` full), BMS, `MP1584` buck (`~5 V` rail), Qi `5 V / 1 A` coil *(cannot directly charge 2S `8.4 V` without boost/CC-CV 2S charger + power-path)*, multi-tier 3D-printed PETG enclosure with mica lid, O-ring gasket, SMA/cable glands.
- **Known Hardware Limitations:** `KY-024` `D0` measured **`~5.6 V`** (at `~5.7 V` supply) vs. ESP32-S3 `3.3 V` GPIO limit (requires logic-level shifting/protection); dual `HIGH` cannot distinguish broken wires or power loss (`LAB_ONLY / DEPLOYMENT_BLOCKED`).

### 2. Separate Reed NO Branch (`REED_NO`, Report 28 Nov 2026 — **Hardware Not Tested**)
- **Sensors:** Dual `Y213` normally-open reed switches (`GPIO4`/`GPIO6` to `GND`, `INPUT_PULLUP`), closed/magnet = `LOW`, open = `HIGH`; `50 ms` contact, `200 ms` both-open, `3000 ms` mismatch fail-safe (when inactive), `5000 ms` dock verify, `8000 ms` uncertainty budget, `EXT1 ANY_HIGH` wake.
- **Status:** Host software test suites & clean native build passed; default `REED_AUTO_NO_SLEEP` performs local close to `LOCAL_IDLE` (LED OFF, CPU awake), while `REED_FULL_AUTO_BENCH` keeps all sleep/HW permissions locked (`0`). **Hardware verification pending.**

---

## Test Evidence, Measurements & Current Limitations

| Category | Status | Verified Notes / Figures |
| :--- | :---: | :--- |
| **Beach RF Test (04–05 Nov 2026)** | Preliminary | Handheld `SF8 / BW 62.5 kHz`: `~1 km` (`RSSI ≈ −90 dBm`), `~3 km` (`RSSI ≈ −110 dBm`, `SNR ≈ 2–3 dB`). No raw PDR/latency logs yet; does **not** prove `10–15 km` or `30–50 km`. |
| **Power Profile `T1` (`SOS_WITHOUT_LED`, 29 Nov 2026)** | Measured | `ESP32-C3 + INA226`, `624.212 s`, `99.992%` coverage, Hall branch, no LED (`VBS=IN_MINUS_USER_CONFIRMED`, `CAL=NOMINAL`): **`544.644 mW`** avg (`7.9886 V`, `68.143 mA`, obs. peak `273.300 mA`, `94.429 mWh`). |
| **Power Profile `T2` (`DEEP_SLEEP_WITHOUT_LED` label)** | Measured (unverified state) | `900 s`, `99.994%` coverage: **`98.423 mW`** avg (`8.0331 V`, `12.250 mA`, `24.604 mWh`) — `−81.93%` vs. `T1`. Deep-sleep entry was not independently confirmed by wake logs; other peripherals remain powered. |
| **Power Profiles `T3` / `T4` (With LED)** | Not measured | Pending bench test. |
| **Battery Runtime (`2S 2200 mAh`, `85%` = `13.838 Wh`)** | Extrapolated | `T1` + modeled LED (`5 V`, `250 mA` ON, `1 mA` OFF, `0.167%` duty, `η=85%` → `~8.324 mW` source) = `~552.968 mW` → **`~25.03 h`**. **Below `48–72 h` target** (`≤ 0.288 W` for 48 h, `≤ 0.192 W` for 72 h). |
| **3-Hop / A-B RF Matrix** | Pending | Needs synchronized ground-truth logging (unique source IDs, shortcut exclusion, reverse R2→R1 order, `SF8` vs. `SF9`). |
| **Waterproofing / Buoyancy** | Not passed | No IP67/IP68 claim. Mid-tier O-ring/fastener leak observed during 29–30 Nov 2026 trials; final ballast mass pending measurement. |
| **Security / Crypto** | Not implemented | Header validation & CRC detect framing errors only; **no cryptographic authentication, anti-spoofing, or encryption**. |

### Critical Engineering Boundaries
- `TX_DONE` ≠ reception or `ACK_MOTHER`
- `Implicit ACK` ≠ `ACK_MOTHER` (end-to-end)
- `ACK_MOTHER` ≠ SOS cleared / victim rescued
- `DOCKED` ≠ Deep Sleep; ESP32 Deep Sleep ≠ full-buoy low power
- `DOCKED_REPORTED_V1` advisory ≠ incident closure or cancel command
- Host software test `PASS` ≠ hardware validation; short power window ≠ `48 h` endurance proof

---

## Repository Structure

```text
safe-fisher-lora-p2p-buoy/
├── firmware/
│   ├── beacon_node/          # Buoy firmware (ESP32-S3 + SX1262 + L76K)
│   ├── relay_node/           # Relay 1 & 2 firmware (Heltec V3.2)
│   └── mother_node/          # Mother receiver & ACK_MOTHER firmware
├── hardware/
│   ├── schematics/           # Wiring, Hall/Reed, SS8050 & power notes
│   └── enclosure_3d/         # PETG enclosure CAD / STL files (if uploaded)
├── docs/                     # Block/FSM diagrams & RF/power test logs
├── media/                    # Hardware & beach test photos
└── README.md
```

## Build Notes

- **Target board (Buoy, verified native flag):** `esp32:esp32:heltec_wifi_lora_32_V4:CDCOnBoot=cdc,LORA_FEM_TYPE=1` (`esp32` core `3.3.11`, Xtensa GCC `14.2.0` noted for the Reed native build).
- **Known library:** `TinyGPSPlus` for L76K NMEA parsing *(ensure exact RadioLib / Heltec driver versions and matching RF profile across all 4 nodes before flashing).*

---

## Team

- **Hoang Nguyen Trong Nhan** & Teammate — Electronics & Telecommunications Engineering, *University of Technology and Education – The University of Da Nang* (2026).
