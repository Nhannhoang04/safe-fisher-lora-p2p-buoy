# Field observations and power measurements

[Project overview](../README.md) · [Blank trial log](trial-log.csv)

## Coastal trial with a floating buoy

One team member held Mother on a bridge while the other floated the buoy close to shore. The team estimated 7–8 km between endpoints. The first signal appeared after roughly 10–15 seconds. Mother updated device IDs. GNSS signal acquisition was observed at about 10 seconds. These are separate observations with no synchronized time base.

| Reported sample | RSSI (dBm) | SNR (dB) |
| --- | ---: | ---: |
| A | −110 | −2 |
| B | −109 | 0 |
| C | −115 | −9 |

The pairs come from team notes. The [receiver clip](../media/receiver.mp4) and [buoy clip](../media/buoy.mp4) illustrate the equipment. Neither establishes distance, hop count or packet delivery rate. The radio settings and antenna heights for this trial were not recorded here. First reception includes startup effects and cannot establish per-packet latency.

## Earlier handheld beach measurements

The project report records approximately −90 dBm near 1 km and −110 dBm near 3 km, with one SNR observation around 2–3 dB at 3 km. The reference settings were 922 MHz, SF8, 62.5 kHz, CR 4/5 and 20 dBm configured TX. Different antenna positions prevent a direct range comparison with the bridge trial.

## Source power

An independent ESP32-C3 read an INA226 upstream of the converter. Both test windows excluded the LED.

| Mode | Duration (s) | Mean power (mW) | Energy (mWh) |
| --- | ---: | ---: | ---: |
| T1 · SOS | 624.212 | 544.644 | 94.429 |
| T2 · Sleep | 900 | 98.423 | 24.604 |

![Source-side measurement diagram from the project report](../media/fig26.png)

The report estimates about 25 hours under its battery and LED duty-cycle assumptions. A full discharge test is still needed. The two windows do not establish operating life.

## Repeatable follow-up

1. Record actual firmware revision, PHY, measured distance, antenna heights and active relays for each run. Start with the direct link.
2. Capture synchronized serial logs at each node. Match origin, session and message ID across nodes. Keep retries separate from new messages.
3. Count unique messages received at Mother divided by unique messages sent. Report matching receipts at the buoy separately. Include sample counts and observation windows.
4. Repeat with one and two relays. Claim a three-hop path only when the same message can be traced through both relays to Mother.
