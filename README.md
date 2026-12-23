# SAFE FISHER · LoRa rescue buoy

An ESP32-S3 buoy sends a distress alert **before it has a GNSS fix**. Once it has coordinates, it sends them over the same local LoRa link. A receiving station called Mother confirms individual messages, even when the buoy needs a relay to reach it.

![Buoy enclosure, internal electronics and antenna assembly](media/prototype.jpg)

[Receiver on the bridge · 5 s](media/receiver.mp4) · [Floating buoy · 17 s](media/buoy.mp4) · [Project brief (PDF)](docs/project-brief.pdf)

## How a distress message travels

~~~mermaid
flowchart LR
 B[Buoy] -->|Direct| M[Mother]
 B --> R1[Relay 1]
 R1 --> M
 R1 --> R2[Relay 2]
 R2 --> M
 M -. End-to-end receipt .-> B
~~~

The arrows illustrate possible paths. The dashed arrow is a logical receipt and may also travel through relays. Controlled flooding supports up to two intermediate nodes. Each relay recognizes repeated packets by origin, session and message ID.

- **At the buoy** · A confirmed dock release triggers `ALERT`. `FIRST_FIX` carries the first valid position. Later messages carry position updates or a heartbeat when a fix is unavailable.
- **At a relay** · Hearing a matching rebroadcast gives the sender evidence of forwarding. Local `TX_DONE` only records completion of transmission.
- **At Mother** · Only Mother generates `ACK_MOTHER`. A matching receipt confirms delivery of that message. The SOS remains active.

[Read the shared protocol](firmware/SAFE_FISHER_RAK_V82_OBSERVER/SafeFisherMeshV8.h) · [Inspect the radio configuration](firmware/SAFE_FISHER_RAK_V82_OBSERVER/SafeFisherConfig.h)

## Field and bench results

| Observation | Evidence and scope |
| --- | --- |
| **Approx. 7–8 km** | In one coastal trial, a handheld receiver on a bridge picked up the floating buoy near shore after about 10–15 s. The relay path was not logged. |
| **−115 to −109 dBm** | Three reported receiver readings, with SNR between −9 and 0 dB. |
| **544.6 mW** | Average source power during a 624-second SOS measurement with the LED off. |

[Field notes and power measurements](docs/field-tests.md) · [Hardware photos and pin map](docs/hardware.md)

## Run the prototype

Start with a [Heltec V4 buoy](firmware/SAFE_FISHER_HELTEC_V4_BUOY/) and [Mother](firmware/SAFE_FISHER_MOTHER_V4_V82_OBSERVER/). Keep the complete firmware tree because the buoy imports shared headers from the RAK folder. Add relays after checking the direct link.

**[Build, flash and verify each node](docs/build.md)** · [Host tests](firmware/verification/)

## Team and scope

Hoang Nguyen Trong Nhan and a teammate shared hardware integration, embedded C++ development and testing for this graduation project at the University of Technology and Education, The University of Da Nang.

This academic prototype tracks the buoy. Dock release alone cannot establish that someone has fallen overboard. The system has no certified rescue range or waterproof rating and does not replace approved maritime safety equipment.
