# Buoy hardware

[Build guide](build.md) · [Power measurements](field-tests.md)

| Internal mount | Lid and antenna | Enclosure |
| --- | --- | --- |
| ![Controller, GNSS and battery](../media/electronics.jpg) | ![Antenna tube and top plate](../media/antenna.jpg) | ![3D-printed enclosure](../media/housing.jpg) |

## Heltec V4 buoy pin assignments

From [BuoyHardware.h](../firmware/SAFE_FISHER_HELTEC_V4_BUOY/BuoyHardware.h) and [HallLedNoSleepConfig.h](../firmware/SAFE_FISHER_HELTEC_V4_BUOY/HallLedNoSleepConfig.h). Pin names use the MCU perspective.

| Signal | GPIO | Function |
| --- | --- | --- |
| GNSS RX / TX | 39 / 38 | L76K TX to 39, RX to 38, UART at 9600 baud |
| Power enable | 34 | Active low |
| Wake / reset | 40 / 42 | Wake high, reset active low |
| Dock inputs | 4 / 6 | Two Hall channels, pull-ups enabled, magnet level high in this snapshot |
| LED control | 47 | Logic output to driver stage |

Check the Hall output voltage before connecting it. Earlier measurements found a digital output near 5.6 V. Use a verified 3.3 V interface. Confirm both dock states and the LED polarity on the assembled board. The code marks this configuration as a bench prototype.

## Design drawings from the Vietnamese project report

These drawings document design options. Check the installed revision and wiring before use. The reed alternative has different contact behavior from the Hall configuration.

![Module interconnect](../media/fig21.png)

[Dock options](../media/fig23.png) · [LED driver](../media/fig28.png) · [Buoy supply](../media/fig24.png) · [Station supply](../media/fig25.png) · [Power monitor](../media/fig26.png)

## Assembly photos

![Buoy installation](../media/fig2.png)

[Mounting stages](../media/fig6.png) · [Top assembly](../media/fig12.png) · [Housing assembly](../media/fig14.png) · [Network topology](../media/fig0.png) · [Receipt diagram](../media/fig27.png)
