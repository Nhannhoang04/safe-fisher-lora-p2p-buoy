# SAFE FISHER – Maritime Rescue Positioning Buoy

Graduation Thesis (2026, Team of 2) — *University of Technical Education – The University of Da Nang*, Vietnam.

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
