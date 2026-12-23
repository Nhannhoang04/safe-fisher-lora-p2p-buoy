# Build and bring-up

[Overview](../README.md) · [Wiring](hardware.md) · [Test notes](field-tests.md)

## Select a sketch

Open the matching .ino in each linked folder. Keep all sibling directories together. Several V4 files forward directly to headers under the RAK sketch, even when no RAK board is connected.

| Node | Source and role constant | Board selection |
| --- | --- | --- |
| Buoy | [Heltec buoy](../firmware/SAFE_FISHER_HELTEC_V4_BUOY/) · 1 | Standard Heltec WiFi LoRa 32 V4, excluding R8 |
| Mother | [Receiver](../firmware/SAFE_FISHER_MOTHER_V4_V82_OBSERVER/) · 240 | Match the physical Heltec V3 or V4 board. The sketch accepts both board macros. |
| Relay 1 | [Forwarder](../firmware/SAFE_FISHER_RELAY1_V82_OBSERVER/) · 33 | Match the Heltec board revision |
| Relay 2 | [Second forwarder](../firmware/SAFE_FISHER_RELAY2_V31_V82_OBSERVER/) · 34 | Check the V3.1 folder label against the installed board |
| Alternative buoy | [RAK4631](../firmware/SAFE_FISHER_RAK_V82_OBSERVER/) · 1 | RAK nRF52 core 1.3.3, WisCoreRAK4631Board |

Use one buoy at a time with these defaults. The RAK sketch defaults to ACK mode. See [RAK build variants](../firmware/verification/RAK_MODES_2026-11-06.md). The dashboard under `future/` is separate from the serial demonstration.

## Arduino setup

1. In Arduino IDE install ESP32 board support and the Heltec ESP32 library. The [V4 build notes](../firmware/SAFE_FISHER_HELTEC_V4_BUOY/README.md) record ESP32 core 3.3.11 and Heltec library 2.1.6. The buoy uses the bundled HT_TinyGPS++, display and LoRaWan_APP headers. For RadioLib code paths the sketch references API 7.7.1. RAK builds use the nRF52 BSP, Adafruit TinyUSB, SX126x-Arduino and TinyGPS++.
2. For the standard V4 buoy enable USB CDC on boot, select **LoRa FEM Type → USE_KCT8103L_PA** and leave external receive gain disabled for the recorded baseline. Check the selection again before upload.
3. Select the board port, verify the sketch, then upload. Repeat with the correct sketch and board for Mother and each relay. Connect a suitable antenna before powering a transmitting board.
4. Check the startup logs at **115200 baud**. Confirm the same 922 MHz, SF8, 62.5 kHz bandwidth and CR 4/5 profile. The default 20 dBm is a configured value. Adaptive control and switching default to off.

Equivalent V4 buoy compile command from the repository root, with the board packages and libraries already installed

~~~sh
arduino-cli compile --fqbn esp32:esp32:heltec_wifi_lora_32_V4:CDCOnBoot=cdc,LORA_FEM_TYPE=1 firmware/SAFE_FISHER_HELTEC_V4_BUOY
~~~

## Bench checks

Start Mother first. With relays off, simulate dock release on the buoy and watch for an alert before the first position. Check Mother for the original message key and the buoy for the matching receipt. Once GNSS has a valid fix, verify the position update. Repeat with relays and capture the forwarding node IDs. An early receipt does not end the SOS lifecycle.

## Host checks

Run from the repository root. The Python check regenerates `all.inc`. The full suite requires Bash, Python 3 and a C++11 compiler such as g++.

~~~sh
python3 firmware/verification/build_sketch_checks.py
bash firmware/verification/run.sh
~~~

The Python header consistency check passed during packaging. The full C++ suite, board compilation and hardware upload were not rerun for this snapshot. Earlier test results in the firmware folders belong to their recorded builds.
