// SAFE FISHER V8.2 ADAPTIVE OBSERVER - SAFE_FISHER_RELAY1_V82_OBSERVER
#define SF8_ROLE 33
// HELTEC V3.2 OLED/LED FIX: Vext=GPIO36, LED=GPIO35, OLED=17/18/21.
// Hardware/application adapter. Protocol state lives in SafeFisherMeshV8.h.
// Upload the entire sketch folder; do not mix V8 with older firmware.
#include "SafeFisherConfig.h"
#include "SafeFisherVersion.h"
#include "DockReportV1.h"
#include "SafeFisherMeshV8.h"
#include "AdaptiveSfManager.h"
#include "AdaptiveControlPlane.h"
#include "SosButton.h"
// Stage C additions are confined to this Relay 21 experiment.
#ifndef SAFE_FISHER_RELAY_SOS_OBSERVER
#define SAFE_FISHER_RELAY_SOS_OBSERVER 1
#endif
#ifndef SAFE_FISHER_RELAY_WIFI
#define SAFE_FISHER_RELAY_WIFI 0
#endif
#if SAFE_FISHER_RELAY_WIFI
#error "Stage C requires Wi-Fi OFF"
#endif
#if SAFE_FISHER_RELAY_SOS_OBSERVER
#include "RelaySosObserver.h"
#endif
#include <Arduino.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#if SF8_ROLE == 1
#include <Adafruit_TinyUSB.h>
#include <SPI.h>
#include <SX126x-Arduino.h>
#include <TinyGPS++.h>
#include <nrf.h>
#else
#include <esp_system.h>
#if SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
#include "HT_SSD1306Wire.h"
#include "LoRaWan_APP.h"
#include "driver/board-config.h"
#include "driver/rtc_io.h"
#include "driver/sx126x.h"
#if !defined(WIFI_LoRa_32_V3) && !defined(WIFI_LORA_32_V4) &&               \
    !defined(SAFE_FISHER_HOST_TEST)
#error "Select Tools > Board > Heltec WiFi LoRa 32(V3) or (V4) before compiling"
#endif
// Official V3/V3.2 pins: SDA=17, SCL=18, RST=21, Vext=36, LED=35.
SSD1306Wire screen(0x3c, 100000, SDA_OLED, SCL_OLED, GEOMETRY_128_64,
                   RST_OLED);
#include "HeltecBoardUi.h"
sfheltec::BoardUi heltecUi;
#else
#include <RadioLib.h>
#include <SPI.h>
#include <U8g2lib.h>
SPIClass loraSPI(HSPI);
SX1262 radio = new Module(8, 14, 12, 13, loraSPI);
U8G2_SSD1306_128X64_NONAME_F_HW_I2C screen(U8G2_R0, 21, 18, 17);
#endif
#endif

// All nodes: PRIVATE sync 0x12 (Radio.SetPublicNetwork(false)).
// CRC, explicit header, normal IQ. One radio, one fixed receive configuration.
static const uint32_t RF_HZ = 922000000UL;
static const uint32_t POSITION_INTERVAL_MS = 60000UL,
                      HEARTBEAT_INTERVAL_MS = 60000UL;
static const uint32_t TX_WATCHDOG_MS = 9000UL;
#if SF8_ROLE == 1 && !defined(SAFE_FISHER_HOST_TEST)
// The radio driver's IRQ worker is outside loop(). A stalled driver call can
// therefore also prevent the software TX watchdog from running. Keep an
// independent nRF52 watchdog so the buoy cannot remain silent indefinitely.
static const uint32_t RAK_HARD_WATCHDOG_SECONDS = 20UL;
uint32_t rakResetReason = 0;
uint8_t rakResetPhase = 0;
void platformWatchdogBegin() {
  rakResetReason = NRF_POWER->RESETREAS;
  rakResetPhase = uint8_t(NRF_POWER->GPREGRET2);
  NRF_POWER->RESETREAS = rakResetReason;
  NRF_POWER->GPREGRET2 = 0;
  if (!NRF_WDT->RUNSTATUS) {
    NRF_WDT->CONFIG =
        (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) |
        (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
    NRF_WDT->CRV = RAK_HARD_WATCHDOG_SECONDS * 32768UL - 1UL;
    NRF_WDT->RREN = WDT_RREN_RR0_Msk;
    NRF_WDT->TASKS_START = 1;
  }
  NRF_WDT->RR[0] = WDT_RR_RR_Reload;
}
void platformWatchdogFeed() { NRF_WDT->RR[0] = WDT_RR_RR_Reload; }
void platformWatchdogMark(uint8_t phase) { NRF_POWER->GPREGRET2 = phase; }
bool platformWasWatchdogReset() {
  return (rakResetReason & POWER_RESETREAS_DOG_Msk) != 0;
}
#elif SF8_ROLE == 1
uint32_t rakResetReason = 0;
uint8_t rakResetPhase = 0;
void platformWatchdogBegin() {}
void platformWatchdogFeed() {}
void platformWatchdogMark(uint8_t) {}
bool platformWasWatchdogReset() { return false; }
#else
void platformWatchdogBegin() {}
void platformWatchdogFeed() {}
void platformWatchdogMark(uint8_t) {}
bool platformWasWatchdogReset() { return false; }
#endif
static const uint8_t RX_RING_SIZE = 8;
static const size_t RF_PACKET_MAX_LEN =
    sfcontrol::CONTROL_LEN > sf8::DATA_LEN ? sfcontrol::CONTROL_LEN
                                           : sf8::DATA_LEN;
sf8::Mesh mesh(SF8_ROLE);
sfadapt::AdaptiveSfManager adapt(SF8_ROLE);
sfcontrol::AdaptiveControlPlane control(SF8_ROLE);
sfsos::SosButton sosButton;
#if SAFE_FISHER_RELAY_SOS_OBSERVER
sfrelay::Observer relaySos;
uint32_t observerHookMaxUs = 0, observerServiceMaxUs = 0, observerReportAt = 0;
uint8_t observerSlot = 0;
#endif

struct RxItem {
  uint8_t bytes[RF_PACKET_MAX_LEN];
  uint16_t len;
  int16_t rssi, rawRssi;
  int8_t snr;
  uint32_t at;
};
RxItem rxRing[RX_RING_SIZE];
volatile uint8_t rxHead = 0, rxTail = 0;
volatile uint32_t rxOverflow = 0;
volatile uint32_t rxErrors = 0, rxTimeouts = 0, rxBadLength = 0;
uint32_t rxCrcErrors = 0, rxReadErrors = 0, rxArmErrors = 0, rxGuardResets = 0;
volatile uint32_t txCallbackTimeouts = 0, txEventAt = 0;
uint32_t txWatchdogs = 0, rxArmedAt = 0, lastRFAt = 0, uiMaxMs = 0;
uint32_t lastQualityEvidenceAt = 0;
uint32_t lastRxErrorLogged = 0, lastTimeoutLogged = 0;
// Raw SX1262 IRQ status bits from its datasheet, common to both drivers.
static const uint16_t RF_IRQ_HEADER_ERR = 0x0020, RF_IRQ_CRC_ERR = 0x0040,
                      RF_IRQ_TIMEOUT = 0x0200;

volatile bool txDoneFlag = false, txFailedFlag = false, rxRestartFlag = false;
bool hwTransmitting = false, rxArmed = false;
bool hwTxIsControl = false;
#if DOCKED_REPORTED_V1
dockreport::Engine dockReport(SF8_ROLE);
bool hwTxIsDockReport=false;
uint32_t dockReportHealthAt=0;
#endif
uint32_t hwTxAt = 0, rxBusyAt = 0;
bool rxBusySeen = false;
uint8_t txBytes[RF_PACKET_MAX_LEN];
uint32_t controlTx = 0, controlTxErrors = 0, lastProposalCheck = 0;
uint32_t lastUiAt = 0, lastLogAt = 0;
uint32_t sosTx = 0, motherFirstTry = 0, motherAfterRetry = 0,
         motherFail = 0, e2eLastMs = 0, e2eMaxMs = 0;
uint32_t activeSosId = 0;
bool activeSosCounted = false, activeSosSlaMiss = false;
int16_t lastRSSI = 0;
int8_t lastSNR = 0;
bool haveRSSI = false;
bool haveQualityEvidence = false;
// Mother V4 may occasionally report callback RSSI=0. 0 is not accepted as a
// usable field RSSI measurement here. Keep SNR untouched and display/log R:NA.
static const int16_t RSSI_INVALID = INT16_MAX;
uint32_t rssiInvalidCount = 0;
sf8::Frame displayed = {};
bool haveDisplay = false;
uint32_t displayAt = 0;
uint32_t retiredSessions[8] = {};
uint8_t retiredCursor = 0;

// Bounded nonblocking serial log queue. Main context only; never called in IRQ.
// A disconnected/slow USB host must not stall a scheduled RF ACK.
static const uint16_t LOG_CAPACITY = 4096;
static const uint16_t LOG_TELEMETRY_RESERVE = 1536;
char logBytes[LOG_CAPACITY];
uint16_t logHead = 0, logTail = 0;
uint32_t logDropped = 0;
uint32_t logTelemetryDropped = 0, logFiltered = 0;
void queueLog(const char *fmt, ...) {
#if SF8_ROLE == 240
  // Mother is the dashboard gateway. Routine duplicate debug is optional;
  // retain RX/SOS/STATE, health, link diagnostics and actual error reports.
  if (!strncmp(fmt, "[ACKDBG]", 8) || !strncmp(fmt, "[ACK COUNTER]", 13) ||
      !strncmp(fmt, "[ACK EVIDENCE]", 14) || !strncmp(fmt, "[TX]", 4) ||
      !strncmp(fmt, "[TX DONE]", 9)) {
    logFiltered++;
    return;
  }
#endif
  const bool telemetry = !strncmp(fmt, "[RX]", 4) ||
      !strncmp(fmt, "[SOS]", 5) || !strncmp(fmt, "[STATE]", 7) ||
      !strncmp(fmt, "[HEALTH]", 8);
  char line[640];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  if (n <= 0)
    return;
  uint16_t used = uint16_t((logHead + LOG_CAPACITY - logTail) % LOG_CAPACITY);
  const uint16_t room = uint16_t(LOG_CAPACITY - used - 1);
  if (size_t(n) >= sizeof(line) || n > room ||
      (!telemetry && n + LOG_TELEMETRY_RESERVE > room)) {
    logDropped++;
    if (telemetry)
      logTelemetryDropped++;
    return;
  }
  for (int i = 0; i < n; i++) {
    logBytes[logHead] = line[i];
    logHead = uint16_t((logHead + 1) % LOG_CAPACITY);
  }
}
void flushLog() {
  if (!Serial || !mesh.uiAllowed(millis(), 5))
    return;
  int room = Serial.availableForWrite();
  if (room <= 0)
    return;
  uint16_t n = logHead >= logTail ? logHead - logTail : LOG_CAPACITY - logTail;
  if (n > 64)
    n = 64;
  if (n > room)
    n = uint16_t(room);
  if (!n)
    return;
  size_t sent =
      Serial.write(reinterpret_cast<const uint8_t *>(logBytes + logTail), n);
  if (sent > n)
    sent = n;
  logTail = uint16_t((logTail + sent) % LOG_CAPACITY);
}

// Explicit prototypes also keep Arduino's generated declarations unambiguous.
void armReceive();
void radioPoll();
bool radioBusy();
bool launchFrame(const sf8::Frame &f);
bool launchControl(const sfcontrol::ControlFrame &f);
bool applyRadioSf(uint8_t sf);
void updateDisplayFrame(const sf8::Frame &f, uint32_t at);
void serviceApplication();
void showStatus();
void queueRx(const uint8_t *bytes, uint16_t len, int16_t rssi, int8_t snr);
void printTxResult(bool ok, uint32_t eventAt, bool watchdog);
void printState(const sf8::Frame &frame);
void printAdaptStatus();
sfcontrol::QualitySample localQualitySample();

void queueRx(const uint8_t *bytes, uint16_t len, int16_t rssi, int8_t snr) {
#if DOCKED_REPORTED_V1
  const bool advisory=dockreport::tagged(bytes,len);
  if(advisory && len>sizeof(rxRing[0].bytes)){++dockReport.oversized;return;}
#endif
  if (
#if DOCKED_REPORTED_V1
      !advisory &&
#endif
      len != sf8::DATA_LEN && len != sf8::ACK_LEN
#if SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL
      && len != sfcontrol::CONTROL_LEN
#endif
  ) {
    rxBadLength++;
    return;
  }
  uint8_t next = uint8_t((rxHead + 1) % RX_RING_SIZE);
  if (next == rxTail) {
    rxOverflow++;
    return;
  }
  RxItem &r = rxRing[rxHead];
  memcpy(r.bytes, bytes, len);
  r.len = len;
  r.rawRssi = rssi;
#if SF8_ROLE != 1
  if (rssi >= 0) {
    rssi = RSSI_INVALID;
    rssiInvalidCount++;
  }
#endif
  r.rssi = rssi;
  r.snr = snr;
  r.at = millis();
  __atomic_thread_fence(__ATOMIC_RELEASE);
  rxHead = next;
}

#if SF8_ROLE == 1 || SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
static RadioEvents_t radioEvents;
void onTxDone() {
  txEventAt = millis();
  txDoneFlag = true;
}
void onTxTimeout() {
  txCallbackTimeouts++;
  txEventAt = millis();
  txFailedFlag = true;
}
void onRxTimeout() {
  rxTimeouts++;
  rxRestartFlag = true;
}
void onRxError() {
  rxErrors++;
  rxRestartFlag = true;
}
void onRxDone(uint8_t *p, uint16_t n, int16_t rssi, int8_t snr) {
  // Preserve the callback measurement per packet before validation in queueRx.
  // Do not perform a second radio read or fabricate a negative RSSI.
  queueRx(p, n, rssi, snr);
  rxRestartFlag = true;
}
void armReceive() {
  Radio.Standby();
  SX126xClearIrqStatus(IRQ_RADIO_ALL);
  Radio.Rx(0);
  const uint16_t events =
      IRQ_RX_DONE | IRQ_RX_TX_TIMEOUT | IRQ_HEADER_ERROR | IRQ_CRC_ERROR;
  SX126xSetDioIrqParams(events | IRQ_PREAMBLE_DETECTED | IRQ_HEADER_VALID,
                        events, IRQ_RADIO_NONE, IRQ_RADIO_NONE);
  rxArmed = true;
  rxArmedAt = millis();
  rxBusySeen = false;
}
void configureRadio() {
  Radio.Init(&radioEvents);
  Radio.SetChannel(RF_HZ);
  Radio.SetTxConfig(MODEM_LORA, SAFE_FISHER_TX_POWER_DBM, 0,
                    SAFE_FISHER_RAK_BW_INDEX,
                    SAFE_FISHER_PHY_SF, 1, 8, false,
                    true, 0, 0, false,
                    8000);
  Radio.SetRxConfig(MODEM_LORA, SAFE_FISHER_RAK_BW_INDEX,
                    SAFE_FISHER_PHY_SF, 1, 0, 8, 0, false,
                    0, true, 0, 0, false, true);
  Radio.SetPublicNetwork(false);
}
bool applyRadioSf(uint8_t sf) {
  if (sf != SAFE_FISHER_PHY_SF)
    return false;
  Radio.Standby();
  Radio.SetTxConfig(MODEM_LORA, SAFE_FISHER_TX_POWER_DBM, 0,
                    SAFE_FISHER_RAK_BW_INDEX, sf, 1, 8,
                    false, true, 0, 0,
                    false, 8000);
  Radio.SetRxConfig(MODEM_LORA, SAFE_FISHER_RAK_BW_INDEX, sf, 1, 0, 8, 0,
                    false, 0, true, 0, 0,
                    false, true);
  adapt.setCurrentSf(sf);
  armReceive();
  return true;
}
void radioPoll() {
#if SF8_ROLE != 1
  Radio.IrqProcess();
#endif
  // RAK SX126x-Arduino BSP uses its background IRQ task. Do not run a second
  // IRQ worker concurrently. Callbacks only publish data/flags; loop owns
  // radio.
  if (hwTransmitting &&
      (txDoneFlag || txFailedFlag || millis() - hwTxAt > TX_WATCHDOG_MS)) {
    bool watchdog = !txDoneFlag && !txFailedFlag;
    if (watchdog)
      txWatchdogs++;
    uint32_t completedAt = watchdog ? millis() : txEventAt;
    bool ok = txDoneFlag && !txFailedFlag;
    txDoneFlag = txFailedFlag = false;
    hwTransmitting = false;
    platformWatchdogMark(0);
    Radio.Standby();
    armReceive();
#if DOCKED_REPORTED_V1
    if(hwTxIsDockReport){
      hwTxIsDockReport=false;
      queueLog("[DOCK_REPORT_TX_DONE] origin=%02X S=%08lX TXN=%lu ok=%u TIMEOUT_OR_ERROR=%u REMOTE_CONFIRMED=UNAVAILABLE\n",
        dockReport.active.origin,(unsigned long)dockReport.active.session,
        (unsigned long)dockReport.active.transaction,unsigned(ok),unsigned(!ok));
      dockReport.finished(millis(),ok,true);
    } else
#endif
    if (hwTxIsControl) {
      controlTx++;
      if (!ok)
        controlTxErrors++;
      hwTxIsControl = false;
    } else {
      mesh.txFinished(millis(), ok);
      printTxResult(ok, completedAt, watchdog);
    }
  }
  if (!hwTransmitting && rxRestartFlag) {
    rxRestartFlag = false;
    armReceive();
  }
}
bool radioBusy() {
  if (hwTransmitting || rxHead != rxTail)
    return true;
  uint16_t irq = SX126xGetIrqStatus();
  bool busy =
      (irq & (IRQ_PREAMBLE_DETECTED | IRQ_HEADER_VALID | IRQ_RX_DONE)) != 0;
  if (!busy) {
    rxBusySeen = false;
    return false;
  }
  if (!rxBusySeen) {
    rxBusySeen = true;
    rxBusyAt = millis();
  }
  if (millis() - rxBusyAt > 4500UL) {
    rxGuardResets++;
    armReceive();
    return true;
  }
  return true;
}
bool launchFrame(const sf8::Frame &f) {
  size_t n = sf8::encode(f, txBytes);
  txDoneFlag = txFailedFlag = false;
  hwTxIsControl = false;
  hwTransmitting = true;
  rxArmed = false;
  hwTxAt = millis();
  platformWatchdogMark(0xD1);
  platformWatchdogFeed();
  Radio.Send(txBytes, uint8_t(n));
  return true;
}
bool launchControl(const sfcontrol::ControlFrame &f) {
  size_t n = sfcontrol::encode(f, txBytes);
  txDoneFlag = txFailedFlag = false;
  hwTxIsControl = true;
  hwTransmitting = true;
  rxArmed = false;
  hwTxAt = millis();
  platformWatchdogMark(0xC1);
  platformWatchdogFeed();
  Radio.Send(txBytes, uint8_t(n));
  return true;
}
#if DOCKED_REPORTED_V1
bool launchDockReport(const dockreport::Frame&f){
  if(hwTransmitting || mesh.transmitting)return false;
  const size_t n=dockreport::encode(f,txBytes);
  txDoneFlag=txFailedFlag=false;hwTxIsControl=false;hwTxIsDockReport=true;
  hwTransmitting=true;rxArmed=false;hwTxAt=millis();
  platformWatchdogMark(0xC2);platformWatchdogFeed();
  Radio.Send(txBytes,uint8_t(n));return true;
}
void logDockReport(){
  if(dockReport.logReady(millis())){
    queueLog("[DOCK_REPORT_%s] origin=%02X S=%08lX TXN=%lu REF=%lu ATTEMPT=%u HOP=%u TTL=%u HISTORY_ONLY=1\n",
      dockReport.reason,dockReport.last.origin,(unsigned long)dockReport.last.session,
      (unsigned long)dockReport.last.transaction,(unsigned long)dockReport.last.event,
      dockReport.last.attempt,dockReport.last.hop,dockReport.last.ttl);
    dockReport.reason=nullptr;
  }
  if(millis()-dockReportHealthAt>=10000 && (dockReport.stats.tx || dockReport.stats.rx || dockReport.stats.rejected || dockReport.stats.created || dockReport.oversized)){
    dockReportHealthAt=millis();
    queueLog("[DOCK_REPORT_HEALTH] RF_TX_TOTAL=%lu ADVISORY_TX=%lu ADVISORY_RX=%lu BAD=%lu OVERSIZE=%lu DUP=%lu FULL=%lu EXPIRED=%lu FAILED=%lu HISTORY_ONLY=UNVERIFIED\n",
      (unsigned long)(mesh.stats.tx+controlTx+dockReport.stats.tx),(unsigned long)dockReport.stats.tx,
      (unsigned long)dockReport.stats.rx,(unsigned long)dockReport.stats.rejected,(unsigned long)dockReport.oversized,
      (unsigned long)dockReport.stats.duplicate,(unsigned long)dockReport.stats.full,
      (unsigned long)dockReport.stats.expired,(unsigned long)dockReport.stats.failed);
  }
}
#endif
#else
volatile bool dioFlag = false;
volatile uint32_t dioAt = 0;
void setDioFlag() {
  dioAt = millis();
  dioFlag = true;
}
void armReceive() {
  dioFlag = false;
  // RadioLib 7.7.1 API: record preamble/header IRQs, DIO1 only RX/error events.
  int16_t err = radio.startReceive(0,
                                   RADIOLIB_IRQ_RX_DEFAULT_FLAGS |
                                       (1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED) |
                                       (1UL << RADIOLIB_IRQ_HEADER_VALID),
                                   RADIOLIB_IRQ_RX_DEFAULT_MASK);
  rxArmed = err == RADIOLIB_ERR_NONE;
  rxBusySeen = false;
  if (!rxArmed) {
    rxArmErrors++;
    // Avoid saturating USB/UART when the radio repeatedly refuses RX.
    if (rxArmErrors == 1 || millis() - lastRxErrorLogged >= 1000) {
      lastRxErrorLogged = millis();
      queueLog("[RADIO RX ERROR] node=%02X err=%d count=%lu\n", SF8_ROLE, err,
               (unsigned long)rxArmErrors);
    }
  } else
    rxArmedAt = millis();
}
bool applyRadioSf(uint8_t sf) {
  if (sf != SAFE_FISHER_PHY_SF)
    return false;
  radio.standby();
  int16_t err = radio.setSpreadingFactor(sf);
  if (err != RADIOLIB_ERR_NONE) {
    queueLog("[ADAPT PHY ERROR] target=SF%u err=%d\n", sf, err);
    armReceive();
    return false;
  }
  adapt.setCurrentSf(sf);
  armReceive();
  return true;
}
void radioPoll() {
  uint32_t irq = radio.getIrqFlags();
  if (hwTransmitting) {
    if ((irq & RADIOLIB_SX126X_IRQ_TX_DONE) ||
        millis() - hwTxAt > TX_WATCHDOG_MS) {
      bool ok = (irq & RADIOLIB_SX126X_IRQ_TX_DONE) != 0;
      uint32_t completedAt = dioFlag ? dioAt : millis();
      if (!ok)
        txWatchdogs++;
      radio.finishTransmit();
      hwTransmitting = false;
      armReceive();
      if (hwTxIsControl) {
        controlTx++;
        if (!ok)
          controlTxErrors++;
        hwTxIsControl = false;
      } else {
        mesh.txFinished(millis(), ok);
        printTxResult(ok, completedAt, !ok);
      }
    }
    return;
  }
  if (dioFlag || (irq & (RADIOLIB_SX126X_IRQ_RX_DONE | RF_IRQ_CRC_ERR |
                         RF_IRQ_HEADER_ERR | RF_IRQ_TIMEOUT))) {
    dioFlag = false;
    if (irq & RF_IRQ_TIMEOUT)
      rxTimeouts++;
    if (irq & (RF_IRQ_CRC_ERR | RF_IRQ_HEADER_ERR)) {
      rxErrors++;
      if (irq & RF_IRQ_CRC_ERR)
        rxCrcErrors++;
    } else if (irq & RADIOLIB_SX126X_IRQ_RX_DONE) {
      size_t n = radio.getPacketLength();
      uint8_t p[RF_PACKET_MAX_LEN];
      if (n == sf8::DATA_LEN || n == sf8::ACK_LEN ||
          n == sfcontrol::CONTROL_LEN) {
        int16_t err = radio.readData(p, n);
        if (err == RADIOLIB_ERR_NONE)
          queueRx(p, uint16_t(n), int16_t(radio.getRSSI()),
                  int8_t(radio.getSNR()));
        else {
          rxErrors++;
          rxReadErrors++;
        }
      } else
        rxBadLength++;
    }
    armReceive();
  }
  if (!rxArmed)
    armReceive();
}
bool radioBusy() {
  if (hwTransmitting || rxHead != rxTail)
    return true;
  uint32_t irq = radio.getIrqFlags();
  bool busy = (irq & (RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED |
                      RADIOLIB_SX126X_IRQ_HEADER_VALID |
                      RADIOLIB_SX126X_IRQ_RX_DONE)) != 0;
  if (!busy) {
    rxBusySeen = false;
    return false;
  }
  if (!rxBusySeen) {
    rxBusySeen = true;
    rxBusyAt = millis();
  }
  if (millis() - rxBusyAt > 4500UL) {
    rxGuardResets++;
    armReceive();
    return true;
  }
  return true;
}
bool launchFrame(const sf8::Frame &f) {
  size_t n = sf8::encode(f, txBytes);
  dioFlag = false;
  hwTxIsControl = false;
  int16_t err = radio.startTransmit(txBytes, n);
  if (err != RADIOLIB_ERR_NONE) {
    queueLog("[RADIO TX ERROR] %d\n", err);
    armReceive();
    return false;
  }
  hwTransmitting = true;
  rxArmed = false;
  hwTxAt = millis();
  return true;
}
bool launchControl(const sfcontrol::ControlFrame &f) {
  size_t n = sfcontrol::encode(f, txBytes);
  dioFlag = false;
  hwTxIsControl = true;
  int16_t err = radio.startTransmit(txBytes, n);
  if (err != RADIOLIB_ERR_NONE) {
    hwTxIsControl = false;
    queueLog("[CTRL TX ERROR] %d\n", err);
    armReceive();
    return false;
  }
  hwTransmitting = true;
  rxArmed = false;
  hwTxAt = millis();
  return true;
}
#endif

void printTxResult(bool ok, uint32_t eventAt, bool watchdog) {
  const sf8::Frame &f = mesh.active;
  if (!ok && f.type == sf8::DATA)
    adapt.onRadioTxFailure(f.key.session, f.key.id, f.token);
  if (f.type == sf8::ACK_NEXT)
    queueLog("[ACKDBG] ACK_TX_DONE node=%02X to=%02X S=%08lX ID=%lu "
             "token=%u ok=%u\n",
             SF8_ROLE, f.destination, (unsigned long)f.key.session,
             (unsigned long)f.key.id, f.token, ok);
  queueLog("[TX DONE] t=%lu node=%02X type=%u SRC=%02X to=%02X S=%08lX "
           "ID=%lu token=%u ok=%u elapsed=%lums RX_READY=%u "
           "RX_ARM_DELAY=%lums WATCHDOG=%u\n",
           (unsigned long)millis(), SF8_ROLE, f.type, f.key.source,
           f.destination, (unsigned long)f.key.session, (unsigned long)f.key.id,
           f.token, ok, (unsigned long)(eventAt - hwTxAt), rxArmed,
           (unsigned long)(rxArmedAt - eventAt), watchdog);
}
void printState(const sf8::Frame &frame) {
  int idx = mesh.find(frame.key);
  if (idx < 0)
    return;
  const sf8::Entry &en = mesh.entries[idx];
  queueLog("[STATE] t=%lu node=%02X SRC=%02X S=%08lX ID=%lu token=%u LOCAL=%u "
           "NEXT=%u MOTHER=%u FWD=%u RETRY=%u CRITICAL=%u PROBE_MODE=%u\n",
           (unsigned long)millis(), SF8_ROLE, frame.key.source,
           (unsigned long)frame.key.session, (unsigned long)frame.key.id,
           frame.token, en.localReceived, en.nextHopConfirmed,
           en.motherConfirmed, en.forwardPending, en.retryCount,
           en.criticalPending, en.probeMode);
}

sfcontrol::QualitySample localQualitySample() {
  sfadapt::Snapshot s = adapt.snapshot();
  sfcontrol::QualitySample q = {};
  const char *quality = adapt.qualityText();
  q.quality = strcmp(quality, "GOOD") == 0
                  ? sfcontrol::GOOD
              : strcmp(quality, "FAIR") == 0
                  ? sfcontrol::FAIR
              : strcmp(quality, "BAD") == 0 ? sfcontrol::BAD
                                             : sfcontrol::LEARNING;
  q.recommendedSf = s.recommendedSf;
  q.pdrPermille = s.pdrPermille;
  q.avgSnr10 = s.avgSnr10;
  q.minSnr = s.minSnr;
  q.ackSamples = s.ackSamples;
  q.ackMode = adapt.getAckMode();
  q.ackPermille = s.ackPermille;
  q.retries = s.retries;
  q.ackTimeouts = s.ackTimeouts;
  // One control-plane evidence window represents at least eight new RF
  // observations; three GOOD windows therefore cannot be satisfied by three
  // duplicate/near-simultaneous packets.
  q.evidenceSequence = (s.rxFrames + s.txDataAttempts) / 8U;
  // Control traffic may refresh the RF indicator, but it must not make old
  // observer metrics look fresh. Only mesh DATA/ACK evidence updates this age.
  uint32_t age = haveQualityEvidence
                     ? (millis() - lastQualityEvidenceAt) / 1000UL
                     : 65535UL;
  q.metricsAgeSec = uint16_t(age > 65535UL ? 65535UL : age);
  return q;
}

void printAdaptStatus() {
  sfadapt::Snapshot s = adapt.snapshot();
#if SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL
  sfcontrol::Snapshot c = control.snapshot(millis());
#endif
  queueLog("[ACK EVIDENCE] MODE=%u DATA=%u/%u CTRLTX=%lu\n",
           adapt.getAckMode(), adapt.ackSuccessesFor(sfadapt::ACK_DATA),
           adapt.ackSamplesFor(sfadapt::ACK_DATA),
           (unsigned long)controlTx);
  int16_t avg = s.avgSnr10;
  bool neg = avg < 0;
  uint16_t mag = uint16_t(neg ? -avg : avg);
  if (!s.ackSamples)
    queueLog("[LINK] node=%02X PHY=FIXED SF%u TXP=%ddBm "
             "PDR=%u.%u%% OBS=%u/%u SNR_AVG=%s%u.%u SNR_MIN=%d "
             "ACK=N/A ACKN=0 RETRY=%lu ACKTO=%lu RINV=%lu\n",
             SF8_ROLE, SAFE_FISHER_PHY_SF, SAFE_FISHER_TX_POWER_DBM,
             s.pdrPermille / 10, s.pdrPermille % 10, s.observedUnique,
             s.observedSpan, neg ? "-" : "", mag / 10, mag % 10, s.minSnr,
             (unsigned long)s.retries, (unsigned long)s.ackTimeouts,
             (unsigned long)s.rssiInvalid);
  else
    queueLog("[LINK] node=%02X PHY=FIXED SF%u TXP=%ddBm "
             "PDR=%u.%u%% OBS=%u/%u SNR_AVG=%s%u.%u SNR_MIN=%d "
             "ACK=%u.%u%% ACKN=%u RETRY=%lu ACKTO=%lu RINV=%lu\n",
             SF8_ROLE, SAFE_FISHER_PHY_SF, SAFE_FISHER_TX_POWER_DBM,
             s.pdrPermille / 10, s.pdrPermille % 10, s.observedUnique,
             s.observedSpan, neg ? "-" : "", mag / 10, mag % 10, s.minSnr,
             s.ackPermille / 10, s.ackPermille % 10, s.ackSamples,
             (unsigned long)s.retries, (unsigned long)s.ackTimeouts,
             (unsigned long)s.rssiInvalid);
#if SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL
  queueLog("[CONTROL] node=%02X STATE=%s NET=%s C=%s CUR=SF%u TARGET=SF%u "
           "EPOCH=%lu SEEN=%02X GOOD=%02X LEARN=%02X FAIR=%02X "
           "BAD=%02X STALE=%02X VOTES=%02X CACK=%02X REASON=%u "
           "READY_SF9=%u SWITCH_ENABLED=%u\n",
           SF8_ROLE, sfcontrol::stateName(c.state),
           sfcontrol::qualityName(c.networkQuality),
           sfcontrol::controlHealthName(c.controlHealth), c.currentSf,
           c.targetSf,
           (unsigned long)c.epoch, c.seenMask, c.goodMask, c.learningMask,
           c.fairMask, c.badMask, c.staleMask, c.votesMask, c.commitAckMask,
           c.lastReason, c.readyForSf9, c.switchingEnabled);
#if SF8_ROLE == 240
  const uint8_t memberIds[4] = {0x01, 0x21, 0x22, 0xF0};
  const uint32_t now = millis();
  for (uint8_t i = 0; i < 4; ++i) {
    const sfcontrol::MemberReport &r = control.member(i);
    if (r.seen)
      queueLog("[QMODE] id=%02X AMODE=%u\n", memberIds[i], r.frame.ackMode);
    const uint8_t bit = uint8_t(1U << i);
    if (!r.seen) {
      queueLog("[QNODE] id=%02X CLASS=UNSEEN\n", memberIds[i]);
      continue;
    }
    const char *classification =
        (c.staleMask & bit) ? "STALE"
        : (c.badMask & bit) ? "BAD"
        : (c.learningMask & bit) ? "LEARN"
        : (c.fairMask & bit) ? "FAIR"
                             : "GOOD";
    uint32_t ageSec = r.frame.metricsAgeSec;
    const uint32_t transportSec = uint32_t(now - r.receivedAt) / 1000UL;
    ageSec = UINT32_MAX - ageSec < transportSec ? UINT32_MAX
                                                 : ageSec + transportSec;
    const int16_t memberAvg = r.frame.avgSnr10;
    const bool memberNeg = memberAvg < 0;
    const uint16_t memberMag =
        uint16_t(memberNeg ? -memberAvg : memberAvg);
    if (r.frame.ackSamples) {
      queueLog("[QNODE] id=%02X BOOT=%08lX Q=%s CLASS=%s GW=%u AGE=%lus REC=SF%u "
               "PDR=%u.%u%% SNR=%s%u.%u MIN=%d ACK=%u.%u%% ACKN=%u "
               "RETRY=%lu ACKTO=%lu\n",
               memberIds[i], (unsigned long)r.frame.bootId,
               sfcontrol::qualityName(r.frame.quality),
               classification, r.frame.goodWindows, (unsigned long)ageSec,
               r.frame.targetSf, r.frame.pdrPermille / 10,
               r.frame.pdrPermille % 10, memberNeg ? "-" : "",
               memberMag / 10, memberMag % 10, r.frame.minSnr,
               r.frame.ackPermille / 10,
               r.frame.ackPermille % 10, r.frame.ackSamples,
               (unsigned long)r.frame.retries,
               (unsigned long)r.frame.ackTimeouts);
    } else {
      queueLog("[QNODE] id=%02X BOOT=%08lX Q=%s CLASS=%s GW=%u AGE=%lus REC=SF%u "
               "PDR=%u.%u%% SNR=%s%u.%u MIN=%d ACK=NA ACKN=0 "
               "RETRY=%lu ACKTO=%lu\n",
               memberIds[i], (unsigned long)r.frame.bootId,
               sfcontrol::qualityName(r.frame.quality),
               classification, r.frame.goodWindows, (unsigned long)ageSec,
               r.frame.targetSf, r.frame.pdrPermille / 10,
               r.frame.pdrPermille % 10, memberNeg ? "-" : "",
               memberMag / 10, memberMag % 10, r.frame.minSnr,
               (unsigned long)r.frame.retries,
               (unsigned long)r.frame.ackTimeouts);
    }
  }
#endif
#endif
}

void updateDisplayFrame(const sf8::Frame &f, uint32_t at) {
  if (f.type == sf8::ACK_NEXT)
    return;
  if (haveDisplay && f.key.session != displayed.key.session) {
    for (uint8_t i = 0; i < 8; i++)
      if (retiredSessions[i] == f.key.session)
        return;
    retiredSessions[retiredCursor++ % 8] = displayed.key.session;
    haveDisplay = false;
  }
  if (haveDisplay && int32_t(f.key.id - displayed.key.id) <= 0)
    return;
  sf8::Frame next = f;
  if (haveDisplay && (displayed.flags & sf8::HAS_FIRST) &&
      !(next.flags & sf8::HAS_FIRST)) {
    next.flags |= sf8::HAS_FIRST;
    next.firstLat = displayed.firstLat;
    next.firstLon = displayed.firstLon;
  }
  displayed = next;
  haveDisplay = true;
  displayAt = at;
  queueLog("[SOS] node=%02X from=%02X S=%08lX ID=%lu EVT=%u hop=%u ttl=%u "
           "LAT=%.7f LON=%.7f FIRST=%.7f,%.7f flags=%u age=%us\n",
           SF8_ROLE, f.sender, (unsigned long)f.key.session,
           (unsigned long)f.key.id, f.event, f.hop, f.ttl, double(f.lat) / 1e7,
           double(f.lon) / 1e7, double(next.firstLat) / 1e7,
           double(next.firstLon) / 1e7, next.flags, f.age);
}

#if SF8_ROLE == 1
TinyGPSPlus gps;
uint32_t sourceSession = 0, sourceId = 0, lastPublishAt = 0, lastGpsLog = 0;
bool gotFix = false, currentFix = false, firstFixPublished = false;
int32_t firstLat = 0, firstLon = 0, lastLat = 0, lastLon = 0;
uint32_t fixAt = 0, gpsUtc = 0;
uint8_t satellites = 0, hdop10 = 255;
uint32_t hardwareRandom32() {
  uint32_t v = 0;
#if defined(NRF_RNG)
  NRF_RNG->TASKS_START = 1;
  for (uint8_t i = 0; i < 4; i++) {
    NRF_RNG->EVENTS_VALRDY = 0;
    while (!NRF_RNG->EVENTS_VALRDY)
      delayMicroseconds(10);
    v |= uint32_t(NRF_RNG->VALUE) << (8 * i);
  }
  NRF_RNG->TASKS_STOP = 1;
#else
  randomSeed(micros());
  v = uint32_t(random(0x7FFFFFFF)) ^ micros();
#endif
  return v ? v : 1;
}
int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  int era = (y >= 0 ? y : y - 399) / 400;
  unsigned yoe = unsigned(y - era * 400);
  unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  return int64_t(era) * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
}
uint32_t gpsEpoch() {
  if (!gps.date.isValid() || !gps.time.isValid() || gps.date.year() < 2020)
    return 0;
  int64_t t =
      daysFromCivil(gps.date.year(), gps.date.month(), gps.date.day()) * 86400 +
      int64_t(gps.time.hour()) * 3600 + gps.time.minute() * 60 +
      gps.time.second();
  return t > 0 && t <= 0xFFFFFFFFLL ? uint32_t(t) : 0;
}
bool publishEvent(uint8_t event) {
  sf8::Frame f = {};
  f.key = {sf8::BUOY, sourceSession, sourceId + 1};
  f.event = event;
  if (gotFix) {
    f.flags = sf8::HAS_FIRST | sf8::HAS_LATEST;
    f.firstLat = firstLat;
    f.firstLon = firstLon;
    f.lat = lastLat;
    f.lon = lastLon;
    uint32_t age = (millis() - fixAt) / 1000;
    f.age = uint16_t(age > 65535 ? 65535 : age);
    f.utc = gpsUtc;
    if (gpsUtc)
      f.flags |= sf8::HAS_UTC;
    f.satellites = satellites;
    f.hdop10 = hdop10;
  }
  int idx = mesh.originate(f, millis());
  if (idx < 0)
    return false;
  sourceId++;
  if (event == sf8::ALERT) {
    activeSosId = sourceId;
    activeSosCounted = false;
    activeSosSlaMiss = false;
    sosTx++;
    control.setSosActive(true, millis());
  }
  lastPublishAt = millis();
  updateDisplayFrame(mesh.entries[idx].data, millis());
  queueLog("[SOURCE QUEUE] S=%08lX ID=%lu EVT=%u\n",
           (unsigned long)sourceSession, (unsigned long)sourceId, event);
  return true;
}
void serviceRescueKpi() {
  if (!activeSosId)
    return;
  sf8::Key key = {sf8::BUOY, sourceSession, activeSosId};
  int index = mesh.find(key);
  if (index < 0)
    return;
  sf8::Entry &entry = mesh.entries[index];
  const uint32_t elapsed = millis() - entry.createdAt;
  if (!entry.motherConfirmed && !activeSosSlaMiss &&
      elapsed >= SAFE_FISHER_E2E_SLA_MS) {
    activeSosSlaMiss = true;
    motherFail++;
    queueLog("[E2E SLA MISS] S=%08lX ID=%lu elapsed=%lums retries=%u\n",
             (unsigned long)sourceSession, (unsigned long)activeSosId,
             (unsigned long)elapsed, entry.retryCount);
  }
  if (entry.motherConfirmed && !activeSosCounted) {
    activeSosCounted = true;
    e2eLastMs = elapsed;
    if (elapsed > e2eMaxMs)
      e2eMaxMs = elapsed;
    if (entry.retryCount <= 1)
      motherFirstTry++;
    else
      motherAfterRetry++;
    queueLog("[E2E CONFIRMED] S=%08lX ID=%lu latency=%lums attempts=%u\n",
             (unsigned long)sourceSession, (unsigned long)activeSosId,
             (unsigned long)elapsed, entry.retryCount);
  }
}
bool activeSosMotherConfirmed() {
  if (!activeSosId)
    return false;
  sf8::Key key = {sf8::BUOY, sourceSession, activeSosId};
  int index = mesh.find(key);
  return index >= 0 && mesh.entries[index].motherConfirmed;
}
void serviceSosButton() {
#if SAFE_FISHER_SOS_BUTTON_PIN >= 0
  bool level = digitalRead(SAFE_FISHER_SOS_BUTTON_PIN) != 0;
  bool pressed = SAFE_FISHER_SOS_BUTTON_ACTIVE_LOW ? !level : level;
  sfsos::Event event =
      sosButton.update(pressed, activeSosMotherConfirmed(), millis());
  if (event == sfsos::TRIGGERED) {
    if (publishEvent(sf8::ALERT))
      queueLog("[SOS BUTTON] LATCHED S=%08lX ID=%lu\n",
               (unsigned long)sourceSession, (unsigned long)activeSosId);
  } else if (event == sfsos::CLEARED) {
    control.setSosActive(false, millis());
    activeSosId = 0;
    queueLog("[SOS BUTTON] CLEARED_AFTER_MOTHER_CONFIRM\n");
  }
#endif
}
void serviceApplication() {
  serviceRescueKpi();
  serviceSosButton();
  while (Serial1.available())
    gps.encode(Serial1.read());
  if (gps.location.isUpdated() && gps.location.isValid() &&
      gps.location.age() < 5000UL) {
    double latD = gps.location.lat(), lonD = gps.location.lng();
    if (isfinite(latD) && isfinite(lonD) && latD >= -90 && latD <= 90 &&
        lonD >= -180 && lonD <= 180) {
      int32_t lat = int32_t(lround(latD * 1e7)),
              lon = int32_t(lround(lonD * 1e7));
      if (!gotFix) {
        firstLat = lat;
        firstLon = lon;
        gotFix = true;
      }
      lastLat = lat;
      lastLon = lon;
      fixAt = millis() - gps.location.age();
      gpsUtc = gpsEpoch();
      satellites =
          uint8_t(gps.satellites.value() > 255 ? 255 : gps.satellites.value());
      uint32_t h = gps.hdop.isValid() ? gps.hdop.value() / 10 : 255;
      hdop10 = uint8_t(h > 255 ? 255 : h);
    }
  }
  // TinyGPSPlus retains the last valid location. CURRENT_FIX here means a
  // valid position received less than 5 s ago, not instantaneous RF lock.
  currentFix = gotFix && gps.location.isValid() &&
               gps.location.age() < 5000UL && millis() - fixAt < 5000UL;
  if (gotFix && !firstFixPublished)
    firstFixPublished = publishEvent(sf8::FIRST_FIX);
  uint32_t interval = gotFix ? POSITION_INTERVAL_MS : HEARTBEAT_INTERVAL_MS;
  if (millis() - lastPublishAt >= interval)
    publishEvent(gotFix ? sf8::POSITION : sf8::HEARTBEAT);
  if (millis() - lastGpsLog >= 5000) {
    lastGpsLog = millis();
    queueLog("[GPS] t=%lu SAT=%lu EVER_FIX=%u CURRENT_FIX=%u "
             "GPS_AGE_MS=%lu FIRST_QUEUED=%u\n",
             (unsigned long)millis(), (unsigned long)gps.satellites.value(),
             gotFix, currentFix,
             (unsigned long)(gotFix ? millis() - fixAt : UINT32_MAX),
             firstFixPublished);
  }
}
#else
void serviceApplication() {}
#endif

void showStatus() {
  char a[40], b[40], c[40], d[40], e[40], f[40];
  snprintf(a, sizeof(a), "SF %s %02X", SAFE_FISHER_FIRMWARE_VERSION,
           SF8_ROLE);
  if (haveDisplay) {
    snprintf(b, sizeof(b), "S:%04lX ID:%lu",
             (unsigned long)(displayed.key.session & 65535),
             (unsigned long)displayed.key.id);
    if (displayed.flags & sf8::HAS_LATEST) {
      snprintf(c, sizeof(c), "LAT %.6f", double(displayed.lat) / 1e7);
      snprintf(d, sizeof(d), "LON %.6f", double(displayed.lon) / 1e7);
    } else {
      snprintf(c, sizeof(c), "SOS / WAIT GPS");
      snprintf(d, sizeof(d), "No coordinates yet");
    }
    int idx = mesh.find(displayed.key);
    bool next = false, mother = false;
    if (idx >= 0) {
      next = mesh.entries[idx].nextHopConfirmed;
      mother = mesh.entries[idx].motherConfirmed;
    }
    snprintf(e, sizeof(e), "NEXT:%s M:%s", next ? "YES" : "--",
             mother ? "YES" : "--");
    uint32_t age = displayed.age + (millis() - displayAt) / 1000;
    snprintf(f, sizeof(f), "AGE:%lus SAT:%u", (unsigned long)age,
             displayed.satellites);
    if ((millis() / 5000) % 2 && (displayed.flags & sf8::HAS_FIRST)) {
      // Page B is the first-fix page. The ID must come from the observer's
      // FIRST_FIX evidence for THIS source+session, never from the current
      // packet's ID and never from the latest observer slot.
      uint32_t firstFixId = 0;
      bool haveFirstFixId = false;
#if SAFE_FISHER_RELAY_SOS_OBSERVER
      for (uint8_t i = 0; i < sfrelay::SESSION_CAPACITY; ++i) {
        const sfrelay::Evidence &s = relaySos.get(i);
        if (s.used && s.sawFirst && s.source == displayed.key.source &&
            s.session == displayed.key.session) {
          firstFixId = s.firstId;
          haveFirstFixId = true;
          break;
        }
      }
#endif
      snprintf(a, sizeof(a), "FIRST GPS");
      if (haveFirstFixId)
        snprintf(b, sizeof(b), "FF ID:%lu", (unsigned long)firstFixId);
      else
        snprintf(b, sizeof(b), "FF ID:--");
      snprintf(c, sizeof(c), "LAT %.6f", double(displayed.firstLat) / 1e7);
      snprintf(d, sizeof(d), "LON %.6f", double(displayed.firstLon) / 1e7);
      // The ACK indicator (M:YES) belongs to the current packet page only.
      snprintf(e, sizeof(e), "SRC:%02X S:%04lX", unsigned(displayed.key.source),
               (unsigned long)(displayed.key.session & 0xFFFF));
    }
  } else {
    snprintf(b, sizeof(b), "SF%u BW%s FIXED", SAFE_FISHER_PHY_SF,
             SAFE_FISHER_PHY_BW_LABEL);
    snprintf(c, sizeof(c), "LISTENING SOS");
    snprintf(d, sizeof(d), "RX:%lu TX:%lu", (unsigned long)mesh.stats.rx,
             (unsigned long)mesh.stats.tx);
    snprintf(e, sizeof(e), "No SOS received");
    f[0] = 0;
  }
  if (haveRSSI) {
#if SF8_ROLE != 1
    if (lastRSSI == RSSI_INVALID)
      snprintf(f, sizeof(f), "R:NA S:%d SF%u", lastSNR,
               SAFE_FISHER_PHY_SF);
    else
      snprintf(f, sizeof(f), "R:%d S:%d SF%u", lastRSSI, lastSNR,
               SAFE_FISHER_PHY_SF);
#else
    snprintf(f, sizeof(f), "R:%d S:%d SF%u", lastRSSI, lastSNR,
             SAFE_FISHER_PHY_SF);
#endif
  } else
    snprintf(f, sizeof(f), "R:-- S:-- SF%u", SAFE_FISHER_PHY_SF);
  // Sample age belongs to coordinates, independently of the RF measurement.
  if (haveDisplay && (displayed.flags & sf8::HAS_LATEST) &&
      !((millis() / 5000) % 2))
    snprintf(b, sizeof(b), "ID:%lu GPS:%lus", (unsigned long)displayed.key.id,
             (unsigned long)(displayed.age + (millis() - displayAt) / 1000));
#if SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL
  if ((millis() / 3000UL) % 2UL) {
    sfcontrol::Snapshot cs = control.snapshot(millis());
    const char *local = adapt.qualityText();
    char localShort = local[0] == 'G' ? 'G' : local[0] == 'F' ? 'F'
                                      : local[0] == 'B'   ? 'B'
                                                          : 'L';
    char networkShort = cs.networkQuality == sfcontrol::GOOD ? 'G'
                        : cs.networkQuality == sfcontrol::FAIR ? 'F'
                        : cs.networkQuality == sfcontrol::BAD  ? 'B'
                                                               : 'L';
    if (cs.readyForSf9)
      snprintf(f, sizeof(f), "Q:%c N:%c READY:SF9", localShort,
               networkShort);
    else
      snprintf(f, sizeof(f), "Q:%c N:%c BLK:%02X %s", localShort,
               networkShort,
               uint8_t(sfcontrol::REQUIRED_MASK & ~cs.goodMask),
               cs.switchingEnabled ? "ON" : "OFF");
  }
#endif
#if SF8_ROLE != 1
  screen.clear();
  screen.drawString(0, 0, a);
  screen.drawString(0, 10, b);
  screen.drawString(0, 20, c);
  screen.drawString(0, 30, d);
  screen.drawString(0, 40, e);
  screen.drawString(0, 52, f);
  screen.display();
#endif
}

void setup() {
#if DOCKED_REPORTED_V1
  // Banner uses the existing nonblocking log queue.
  queueLog("[DOCKED_REPORTED_V1] LAB_ONLY=1 DEPLOYMENT_BLOCKED=1 HISTORY_ONLY=1 BUILD=PHASE2_V1\n");
#endif
  Serial.begin(115200);
  delay(200);
  platformWatchdogBegin();
  uint32_t seed = 1;
#if SF8_ROLE == 1
  pinMode(WB_IO2, OUTPUT);
  digitalWrite(WB_IO2, HIGH);
#if SAFE_FISHER_SOS_BUTTON_PIN >= 0
  pinMode(SAFE_FISHER_SOS_BUTTON_PIN,
          SAFE_FISHER_SOS_BUTTON_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
#endif
  Serial1.begin(9600);
  seed = hardwareRandom32();
  sourceSession = seed;
  lora_rak4630_init();
#elif SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
  rtc_gpio_hold_dis(GPIO_NUM_2);
  rtc_gpio_hold_dis(GPIO_NUM_7);
  heltecUi.begin(screen, SF8_ROLE);
  // Keep UI diagnostics visible before the licensed Heltec radio runtime is
  // started. If activation is missing, OLED PROBE still identifies hardware.
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  seed = esp_random();
#else
  pinMode(36, OUTPUT);
  digitalWrite(36, LOW);
  delay(50);
  screen.setBusClock(400000);
  screen.begin();
  seed = esp_random();
  loraSPI.begin(9, 11, 10, 8);
  int16_t err = radio.begin(922.0, double(SAFE_FISHER_PHY_BW_KHZ),
                            SAFE_FISHER_PHY_SF,
                            SAFE_FISHER_PHY_CR_DENOMINATOR, 0x12,
                            SAFE_FISHER_TX_POWER_DBM, 8);
  if (err != RADIOLIB_ERR_NONE) {
    queueLog("[FATAL RADIO INIT] %d\n", err);
    while (true) {
      flushLog();
      delay(10);
    }
  }
  radio.setDio1Action(setDioFlag);
#endif
  // In-place seed: avoid a multi-kilobyte temporary Mesh on the MCU stack.
  mesh.reseed(seed);
  mesh.start(millis());
  adapt.setCurrentSf(SAFE_FISHER_PHY_SF);
#if SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL
  control.setBootId(seed);
  control.setCurrentSf(SAFE_FISHER_PHY_SF);
  control.setSwitchingEnabled(false);
#endif
#if SF8_ROLE == 1 || SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
  radioEvents.TxDone = onTxDone;
  radioEvents.TxTimeout = onTxTimeout;
  radioEvents.RxDone = onRxDone;
  radioEvents.RxTimeout = onRxTimeout;
  radioEvents.RxError = onRxError;
  configureRadio();
#endif
#if SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
  // Reassert Vext after radio initialization because it also powers the RF
  // switch on Heltec V3/V3.2.
  heltecUi.keepPowerOn();
#endif
  armReceive();
  queueLog("SAFE FISHER %s node=%02X HW=%s | DATA_PROTO=%u CTRL_PROTO=%u "
           "| 922MHz SF%u BW%s CR4/%u TXP=%ddBm SYNC=12 | PHY=FIXED "
           "CONTROL=%s SWITCH=OFF "
           "CORE=V8.1\n",
           SAFE_FISHER_FIRMWARE_VERSION, SF8_ROLE,
           SAFE_FISHER_HARDWARE_REVISION,
           SAFE_FISHER_DATA_PROTOCOL_VERSION,
           SAFE_FISHER_CONTROL_PROTOCOL_VERSION,
           SAFE_FISHER_PHY_SF, SAFE_FISHER_PHY_BW_LABEL,
           SAFE_FISHER_PHY_CR_DENOMINATOR, SAFE_FISHER_TX_POWER_DBM,
           SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL ? "ON" : "OFF");
#if SF8_ROLE == 1
  queueLog("[BOOT CAUSE] RESETREAS=0x%08lX WDT=%u PHASE=0x%02X\n",
           (unsigned long)rakResetReason,
           platformWasWatchdogReset() ? 1 : 0,
           rakResetPhase);
#endif
#if SF8_ROLE == 1
#if SAFE_FISHER_SOS_BUTTON_PIN < 0
  // Compatibility mode for existing observer hardware. Production builds
  // should configure the physical button and will no longer auto-alert.
  publishEvent(sf8::ALERT);
#endif
#endif

#if SAFE_FISHER_RELAY_SOS_OBSERVER
  queueLog("[RELAY OBS BUILD] STAGE=C WIFI=OFF PHYSICAL_ALARM=OFF "
           "SRAM=%u OBSERVE_ONLY=1\n", unsigned(sizeof(relaySos)));
#endif
  showStatus();
}

void loop() {
  platformWatchdogFeed();
#if SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
  heltecUi.service();
#endif
  radioPoll();
  while (rxTail != rxHead) {
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    RxItem r = rxRing[rxTail];
    __atomic_thread_fence(__ATOMIC_RELEASE);
    rxTail = uint8_t((rxTail + 1) % RX_RING_SIZE);
#if DOCKED_REPORTED_V1
    if(dockreport::tagged(r.bytes,r.len)){
      uint8_t reference=0; // unknown; classification is advisory-only.
      dockReport.receive(r.bytes,r.len,r.at,reference);
      logDockReport();continue;
    }
#endif
#if SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL
    sfcontrol::ControlFrame controlFrame;
    if (sfcontrol::decode(r.bytes, r.len, controlFrame)) {
      control.receive(controlFrame, r.at);
      lastRSSI = r.rssi;
      lastSNR = r.snr;
      haveRSSI = true;
      lastRFAt = r.at;
      queueLog("[CTRL RX] t=%lu node=%02X type=%u origin=%02X via=%02X "
               "epoch=%lu BOOT=%08lX SF%u->SF%u q=%s reason=%u MID=%u CONF=%u\n",
               (unsigned long)r.at, SF8_ROLE, controlFrame.type,
               controlFrame.origin, controlFrame.sender,
               (unsigned long)controlFrame.epoch,
               (unsigned long)controlFrame.bootId, controlFrame.currentSf,
               controlFrame.targetSf,
               sfcontrol::qualityName(controlFrame.quality),
               controlFrame.reason, controlFrame.messageId, controlFrame.voteYes);
      continue;
    }
#endif
    sf8::Frame frame;
    bool valid = sf8::decode(r.bytes, r.len, frame);
    if (valid) {
      if (frame.type == sf8::DATA)
        queueLog("[ACKDBG] DATA_RX node=%02X from=%02X S=%08lX ID=%lu "
                 "token=%u\n",
                 SF8_ROLE, frame.sender, (unsigned long)frame.key.session,
                 (unsigned long)frame.key.id, frame.token);
      else if (frame.type == sf8::ACK_NEXT)
        queueLog("[ACKDBG] ACK_RF_RX node=%02X from=%02X to=%02X "
                 "S=%08lX ID=%lu token=%u\n",
                 SF8_ROLE, frame.sender, frame.destination,
                 (unsigned long)frame.key.session,
                 (unsigned long)frame.key.id, frame.token);
      adapt.onRxFrame(frame.type, frame.key.session, frame.key.id, r.rssi,
                      r.snr, r.at);
      lastQualityEvidenceAt = r.at;
      haveQualityEvidence = true;
      if (frame.type == sf8::ACK_NEXT)
        adapt.onAckNext(frame.key.session, frame.key.id, frame.token,
                        frame.destination, r.at);
      else if (frame.type == sf8::DATA && SF8_ROLE == sf8::BUOY &&
               frame.key.source == sf8::BUOY &&
               sf8::rescue(frame.sender)) {
        if (adapt.onImplicitAck(frame.key.session, frame.key.id, r.at))
          queueLog("[IACK] MATCH node=%02X via=%02X S=%08lX ID=%lu "
                 "proof=DATA_REBROADCAST\n",
                 SF8_ROLE, frame.sender,
                 (unsigned long)frame.key.session,
                 (unsigned long)frame.key.id);
      }
      else if (frame.type == sf8::ACK_MOTHER)
        adapt.onMotherReceipt(frame.key.session, frame.key.id);
    }
    uint32_t ackScheduledBefore = mesh.stats.ackScheduled;
    int idx = mesh.receive(r.bytes, r.len, r.at);
#if SAFE_FISHER_RELAY_SOS_OBSERVER
    if (valid) {
      const uint32_t began = micros();
      relaySos.enqueue(frame, r.at);
      const uint32_t elapsed = micros() - began;
      if (elapsed > observerHookMaxUs) observerHookMaxUs = elapsed;
    }
#endif

    if (valid && frame.type == sf8::DATA &&
        mesh.stats.ackScheduled != ackScheduledBefore) {
      uint32_t slot = SF8_ROLE == sf8::MOTHER ? 200UL
                      : SF8_ROLE == sf8::R1  ? 2100UL
                                             : 4000UL;
      queueLog("[ACKDBG] ACK_SCHEDULE node=%02X to=%02X S=%08lX ID=%lu "
               "token=%u due=%lu delay=%lums\n",
               SF8_ROLE, frame.sender, (unsigned long)frame.key.session,
               (unsigned long)frame.key.id, frame.token,
               (unsigned long)(r.at + slot), (unsigned long)slot);
    }
    if (valid && frame.type == sf8::ACK_NEXT) {
      if (mesh.lastAckMatchResult == sf8::ACK_MATCH_YES)
        queueLog("[ACKDBG] ACK_MATCH YES node=%02X from=%02X S=%08lX "
                 "ID=%lu token=%u\n",
                 SF8_ROLE, frame.sender, (unsigned long)frame.key.session,
                 (unsigned long)frame.key.id, frame.token);
      else
        queueLog("[ACKDBG] ACK_MATCH NO node=%02X from=%02X S=%08lX "
                 "ID=%lu token=%u expected=%u reason=%s\n",
                 SF8_ROLE, frame.sender, (unsigned long)frame.key.session,
                 (unsigned long)frame.key.id, frame.token,
                 mesh.lastAckExpectedToken,
                 sf8::ackMatchReason(mesh.lastAckMatchResult));
    }
    if (valid) {
      lastRSSI = r.rssi;
      lastSNR = r.snr;
      haveRSSI = true;
      lastRFAt = r.at;
#if SF8_ROLE != 1
      if (r.rssi == RSSI_INVALID)
        queueLog("[RX] t=%lu node=%02X type=%u from=%02X to=%02X S=%08lX "
                 "ID=%lu token=%u RSSI=NA SNR=%d RSSI_RAW=%d RSSI_STATUS=NONNEGATIVE\n",
                 (unsigned long)r.at, SF8_ROLE, frame.type, frame.sender,
                 frame.destination, (unsigned long)frame.key.session,
                 (unsigned long)frame.key.id, frame.token, r.snr, r.rawRssi);
      else
#endif
        queueLog("[RX] t=%lu node=%02X type=%u from=%02X to=%02X S=%08lX "
                 "ID=%lu token=%u RSSI=%d SNR=%d\n",
                 (unsigned long)r.at, SF8_ROLE, frame.type, frame.sender,
                 frame.destination, (unsigned long)frame.key.session,
                 (unsigned long)frame.key.id, frame.token, r.rssi, r.snr);
      if (idx >= 0)
        updateDisplayFrame(frame, r.at);
      printState(frame);
    }
  }
  // Process buffered receipts before expiring their observer deadlines.
  adapt.tick(millis());
#if SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL
  control.updateLocal(localQualitySample(), millis());
  control.tick(millis());
  control.publishQuality(millis());
#endif
#if SAFE_FISHER_ENABLE_ADAPTIVE_SWITCH
  if (control.hasPendingPhyChange() && !hwTransmitting &&
      !mesh.transmitting && rxHead == rxTail) {
    uint8_t target = control.pendingSf();
    if (applyRadioSf(target))
      queueLog("[ADAPT PHY] APPLIED=SF%u\n", target);
  }
#if SF8_ROLE == 240
  if (millis() - lastProposalCheck >= 30000UL) {
    lastProposalCheck = millis();
    sfcontrol::Snapshot cs = control.snapshot(millis());
    if (cs.state == sfcontrol::STATE_STABLE &&
        cs.networkQuality == sfcontrol::GOOD) {
      uint8_t target = cs.currentSf == 12 ? 9 : cs.currentSf == 9 ? 7 : 7;
      if (target < cs.currentSf && control.beginProposal(target, millis()))
        queueLog("[CONTROL PROPOSE] EPOCH=%lu TARGET=SF%u\n",
                 (unsigned long)control.snapshot(millis()).epoch, target);
    }
  }
#endif
#endif
  serviceApplication();
  sf8::Frame next;
  if (mesh.poll(millis(), radioBusy(), next)) {
    if (mesh.activeIsProbe)
      queueLog("[CRITICAL PROBE] node=%02X SRC=%02X S=%08lX ID=%lu token=%u\n",
               SF8_ROLE, next.key.source, (unsigned long)next.key.session,
               (unsigned long)next.key.id, next.token);
    if (next.type == sf8::DATA)
      queueLog("[ACKDBG] DATA_TX node=%02X to=%02X S=%08lX ID=%lu "
               "token=%u\n",
               SF8_ROLE, next.destination, (unsigned long)next.key.session,
               (unsigned long)next.key.id, next.token);
    else if (next.type == sf8::ACK_NEXT)
      queueLog("[ACKDBG] ACK_TX_START node=%02X to=%02X S=%08lX ID=%lu "
               "token=%u\n",
               SF8_ROLE, next.destination, (unsigned long)next.key.session,
               (unsigned long)next.key.id, next.token);
    bool ok = launchFrame(next);
    if (ok && next.type == sf8::DATA) {
      adapt.onDataTx(next.key.session, next.key.id, next.token, millis());
      lastQualityEvidenceAt = millis();
      haveQualityEvidence = true;
    }
    if (!ok)
      mesh.txFinished(millis(), false);
    queueLog("[TX] t=%lu node=%02X type=%u to=%02X S=%08lX ID=%lu "
             "token=%u hop=%u ttl=%u\n",
             (unsigned long)millis(), SF8_ROLE, next.type, next.destination,
             (unsigned long)next.key.session, (unsigned long)next.key.id,
             next.token, next.hop, next.ttl);
  }
#if SAFE_FISHER_ENABLE_ADAPTIVE_CONTROL
  else if (!hwTransmitting && !mesh.transmitting &&
             !adapt.awaitingAck() &&
             mesh.controlAllowed(millis(), 2600) && !radioBusy()) {
    sfcontrol::ControlFrame nextControl;
    if (control.poll(millis(), nextControl)) {
      bool ok = launchControl(nextControl);
      if (!ok)
        controlTxErrors++;
      queueLog("[CTRL TX] t=%lu node=%02X type=%u origin=%02X epoch=%lu "
               "BOOT=%08lX SF%u->SF%u ok=%u MID=%u CONF=%u AMODE=%u\n",
               (unsigned long)millis(), SF8_ROLE, nextControl.type,
               nextControl.origin, (unsigned long)nextControl.epoch,
               (unsigned long)nextControl.bootId,
               nextControl.currentSf, nextControl.targetSf, ok,
               nextControl.messageId, nextControl.voteYes,
               adapt.getAckMode());
    }
  }
#endif
#if DOCKED_REPORTED_V1
  dockReport.tick(millis());
  if(!hwTransmitting && !mesh.transmitting && !adapt.awaitingAck() &&
     mesh.controlAllowed(millis(),2600) && !radioBusy() ){
    dockreport::Frame reportFrame={};
    if(dockReport.poll(millis(),reportFrame)){
      if(!launchDockReport(reportFrame))dockReport.finished(millis(),false,false);
    }
  }
  logDockReport();
#endif
  // OLED needs 120ms before the next local ACK and no preamble in progress.
  // I2C is 400/500kHz; measure actual display latency on each board.
  if (millis() - lastUiAt >= 1000 && !mesh.transmitting &&
      mesh.uiAllowed(millis(), 120) && !radioBusy()) {
    lastUiAt = millis();
    uint32_t uiAt = millis();
    showStatus();
    uint32_t uiElapsed = millis() - uiAt;
    if (uiElapsed > uiMaxMs)
      uiMaxMs = uiElapsed;
  }
  if (millis() - lastLogAt >= 10000) {
    lastLogAt = millis();
    queueLog(
        "[HEALTH] RX=%lu TX=%lu DUP=%lu BAD=%lu QFULL=%lu ACKFULL=%lu "
        "ACKLATE=%lu RXDROP=%lu TXERR=%lu RXERR=%lu RXTIMEOUT=%lu RXLEN=%lu "
        "RXREAD=%lu RXCRC_KNOWN=%lu RXARMERR=%lu RXGUARD=%lu TXTIMEOUT=%lu "
        "TXWATCHDOG=%lu PROBES=%lu REARMS=%lu RREARMS=%lu EXPIRED=%lu UI_MAX_MS=%lu "
        "RF_AGE_MS=%lu LOGDROP=%lu CTRLTX=%lu CTRLERR=%lu TELEDROP=%lu LOGFILTER=%lu\n",
        (unsigned long)mesh.stats.rx, (unsigned long)mesh.stats.tx,
        (unsigned long)mesh.stats.duplicates, (unsigned long)mesh.stats.invalid,
        (unsigned long)mesh.stats.tableFull,
        (unsigned long)mesh.stats.ackQueueFull,
        (unsigned long)mesh.stats.ackMissed, (unsigned long)rxOverflow,
        (unsigned long)mesh.stats.txErrors, (unsigned long)rxErrors,
        (unsigned long)rxTimeouts, (unsigned long)rxBadLength,
        (unsigned long)rxReadErrors, (unsigned long)rxCrcErrors,
        (unsigned long)rxArmErrors, (unsigned long)rxGuardResets,
        (unsigned long)txCallbackTimeouts, (unsigned long)txWatchdogs,
        (unsigned long)mesh.stats.criticalProbes,
        (unsigned long)mesh.stats.criticalRearms,
        (unsigned long)mesh.stats.receiptRearms,
        (unsigned long)mesh.stats.workExpired, (unsigned long)uiMaxMs,
        (unsigned long)(haveRSSI ? millis() - lastRFAt : UINT32_MAX),
        (unsigned long)logDropped, (unsigned long)controlTx,
        (unsigned long)controlTxErrors, (unsigned long)logTelemetryDropped,
        (unsigned long)logFiltered);
    queueLog("[ACK COUNTER] ACK_SCHED=%lu ACK_TX=%lu ACK_TX_START=%lu "
             "ACK_RF_RX=%lu ACK_MATCH=%lu ACK_REJECT=%lu\n",
             (unsigned long)mesh.stats.ackScheduled,
             (unsigned long)mesh.stats.ackTxDone,
             (unsigned long)mesh.stats.ackTxStarted,
             (unsigned long)mesh.stats.ackRfReceived,
             (unsigned long)mesh.stats.ackMatched,
             (unsigned long)mesh.stats.ackRejected);
    printAdaptStatus();
#if SF8_ROLE == 0x01
    uint32_t pending = activeSosId && !activeSosCounted ? 1UL : 0UL;
    queueLog("[E2E] SOS_TX=%lu MOTHER_FIRST_TRY=%lu MOTHER_AFTER_RETRY=%lu "
             "MOTHER_FAIL=%lu E2E_LAST_MS=%lu E2E_MAX_MS=%lu PENDING=%lu\n",
             (unsigned long)sosTx, (unsigned long)motherFirstTry,
             (unsigned long)motherAfterRetry, (unsigned long)motherFail,
             (unsigned long)e2eLastMs, (unsigned long)e2eMaxMs,
             (unsigned long)pending);
#endif
  }

#if SAFE_FISHER_RELAY_SOS_OBSERVER
  // Radio dispatch/poll above is unchanged. UI may be skipped indefinitely;
  // queue loss is latched explicitly and can never hold up mesh work.
  if (!hwTransmitting && rxHead == rxTail && mesh.controlAllowed(millis(), 5)) {
    const uint32_t began = micros();
    const sfrelay::Result result = relaySos.service();
    if (result.change == sfrelay::NEW_SOS || result.change == sfrelay::UPDATED)
      observerSlot = result.slot;
    const uint32_t elapsed = micros() - began;
    if (elapsed > observerServiceMaxUs) observerServiceMaxUs = elapsed;
    if (result.change == sfrelay::NEW_SOS) {
      const sfrelay::Evidence &s = relaySos.get(result.slot);
      queueLog("[SOS ALARM] NEW_SOS SOURCE=%02X SESSION=%08lX "
               "ALERT_ID=%lu FIRST_ID=%lu BUZZER=ON(SIMULATED) "
               "GPS=%s LINK=SESSION_EVIDENCE AMBIGUOUS=%u\n",
               s.source, (unsigned long)s.session, (unsigned long)s.alertId,
               (unsigned long)s.firstId, s.haveLatest ? "RECEIVED" : "WAITING",
               unsigned(s.ambiguous));
    }
    if (millis() - observerReportAt >= 10000UL) {
      observerReportAt = millis();
      queueLog("[SOS OBS] SLOTS=%u NEW=%lu UI_CRIT_DROP=%lu UI_POS_DROP=%lu "
               "SESSION_FULL=%lu PROOF_FULL=%lu INCOMPLETE=%u ALARM=%u "
               "HOOK_MAX_US=%lu SERVICE_MAX_US=%lu WIFI=OFF\n",
               relaySos.sessions(), (unsigned long)relaySos.stats.newSos,
               (unsigned long)relaySos.stats.criticalDrop,
               (unsigned long)relaySos.stats.positionDrop,
               (unsigned long)relaySos.stats.sessionFull,
               (unsigned long)relaySos.stats.proofFull,
               unsigned(relaySos.incomplete()), unsigned(relaySos.alarmActive()),
               (unsigned long)observerHookMaxUs,
               (unsigned long)observerServiceMaxUs);
      if (relaySos.sessions()) {
        const sfrelay::Evidence &s = relaySos.get(observerSlot);
        queueLog("[SOS EVIDENCE] SOURCE=%02X SESSION=%08lX ALERT_ID=%lu "
                 "FIRST_ID=%lu ACK_ALERT=%u ACK_FIRST=%u AMBIGUOUS=%u "
                 "GPS=%s LAT_E7=%ld LON_E7=%ld GPS_AGE_S=%lu "
                 "SCOPE=SESSION_ONLY\n", s.source, (unsigned long)s.session,
                 (unsigned long)s.alertId, (unsigned long)s.firstId,
                 unsigned(s.alertAck), unsigned(s.firstAck), unsigned(s.ambiguous),
                 !s.haveLatest ? "WAITING" : relaySos.gpsStale(observerSlot, millis()) ? "STALE" : "LOCATED",
                 (long)s.lat, (long)s.lon,
                 (unsigned long)relaySos.gpsAgeSeconds(observerSlot, millis()));
      }
    }
  }
#endif
  flushLog();
  delay(1);
}
