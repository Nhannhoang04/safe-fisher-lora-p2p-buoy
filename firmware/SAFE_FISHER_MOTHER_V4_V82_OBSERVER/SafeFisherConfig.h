#ifndef SAFE_FISHER_CONFIG_H
#define SAFE_FISHER_CONFIG_H

// Fixed experimental PHY. All four nodes must run the same image family;
// SX1262 cannot receive SF8 and SF12 simultaneously on this single channel.
#define SAFE_FISHER_PHY_SF 8
#define SAFE_FISHER_PHY_BW_KHZ 62.5
#define SAFE_FISHER_PHY_BW_LABEL "62.5"
// SX126x-Arduino maps bandwidth index 3 to LORA_BW_062 (62.5 kHz).
// Keep this separate from the kHz value consumed by RadioLib on Heltec.
#define SAFE_FISHER_RAK_BW_INDEX 3
#define SAFE_FISHER_PHY_CR_DENOMINATOR 5
#define SAFE_FISHER_ACK_WAIT_MS 9500UL

// Common conservative power profile for RAK4631, Heltec V3 and Heltec V4.
// Keep this below the per-board maximum so the same firmware family can be
// field-tested on all four nodes before introducing role-specific power.
#ifndef SAFE_FISHER_TX_POWER_DBM
#define SAFE_FISHER_TX_POWER_DBM 20
#endif

// No adaptive/control-plane frames are transmitted in the fixed-SF8 build.
// A keyed DATA rebroadcast is the hop acknowledgement. ACK_NEXT remains
// decodable for backwards-compatible diagnostics, but this build does not
// schedule new ACK_NEXT packets. ACK_MOTHER remains explicit end-to-end proof.
#define SAFE_FISHER_IMPLICIT_NEXT_ACK 1
#ifndef SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL
#define SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL 0
#endif
#ifndef SAFE_FISHER_ENABLE_ADAPTIVE_SWITCH
#define SAFE_FISHER_ENABLE_ADAPTIVE_SWITCH 0
#endif

// An ALERT that has no keyed Mother confirmation inside this interval counts
// as an SLA miss. Critical quiet retry remains active, so a later confirmation
// is still recorded as delivery after retry.
#define SAFE_FISHER_E2E_SLA_MS 120000UL
// Set this to the wired buoy button GPIO in a local build configuration.
// -1 keeps boot-time ALERT behavior and prevents accidental use of a guessed
// hardware pin. The input is active-low when enabled.
#ifndef SAFE_FISHER_SOS_BUTTON_PIN
#define SAFE_FISHER_SOS_BUTTON_PIN -1
#endif
#ifndef SAFE_FISHER_SOS_BUTTON_ACTIVE_LOW
#define SAFE_FISHER_SOS_BUTTON_ACTIVE_LOW 1
#endif

#endif
