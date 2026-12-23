#define SAFE_FISHER_HOST_TEST 1
#include "host.hpp"
#include "mesh_core.h"
#include "../SAFE_FISHER_RAK_V82_OBSERVER/AdaptiveSfManager.h"
#include "../SAFE_FISHER_RAK_V82_OBSERVER/AdaptiveControlPlane.h"
#include "../SAFE_FISHER_RAK_V82_OBSERVER/SosButton.h"
#include "../SAFE_FISHER_RAK_V82_OBSERVER/HeltecBoardUi.h"
#include "../SAFE_FISHER_RAK_V82_OBSERVER/SafeFisherConfig.h"
#include "../SAFE_FISHER_RAK_V82_OBSERVER/SafeFisherVersion.h"
#include "../SAFE_FISHER_RELAY1_V82_OBSERVER/RelaySosObserver.h"
#include "../SAFE_FISHER_HELTEC_V4_BUOY/HallLedNoSleepConfig.h"
#include "../SAFE_FISHER_RAK_V82_OBSERVER/DockReportV1.h"
#include "../SAFE_FISHER_HELTEC_V4_BUOY/SafeFisherDockManager.h"
#include "../SAFE_FISHER_HELTEC_V4_BUOY/DockStatusTransport.h"

namespace B {
FakeRadio Radio;
uint16_t SX126xGetIrqStatus(){return uint16_t(Radio.irq);}
// SAFE FISHER fixed-SF8 experiment - SAFE_FISHER_RAK_V82_OBSERVER
#define SF8_ROLE 1
// Shared adapter revision includes the Heltec V3.2 OLED/LED fix.
// Hardware/application adapter. Protocol state lives in SafeFisherMeshV8.h.
// Upload the entire sketch folder; do not mix V8 with older firmware.
// RAK-only build options: 0=ACK_MODE (default), 1=DATA_ONLY_MODE.
// Mother/relays still send receipts; DATA_ONLY observes them without using
// them to stop or reschedule transmissions. No protocol flag is added.
#ifndef SAFE_FISHER_RAK_DATA_ONLY
#define SAFE_FISHER_RAK_DATA_ONLY 0
#endif
#ifndef SAFE_FISHER_RAK_DATA_COPIES
#define SAFE_FISHER_RAK_DATA_COPIES 3
#endif
#ifndef SAFE_FISHER_RAK_DATA_GAP_MS
#define SAFE_FISHER_RAK_DATA_GAP_MS 10000UL
#endif
#ifndef SAFE_FISHER_RAK_DATA_JITTER_MS
#define SAFE_FISHER_RAK_DATA_JITTER_MS 4000UL
#endif
static_assert(SAFE_FISHER_RAK_DATA_ONLY == 0 || SAFE_FISHER_RAK_DATA_ONLY == 1,
              "RAK mode must be 0 or 1");
static_assert(SAFE_FISHER_RAK_DATA_COPIES >= 1 && SAFE_FISHER_RAK_DATA_COPIES <= 10,
              "DATA copies must be 1..10, including failed TX attempts");
static_assert(SAFE_FISHER_RAK_DATA_GAP_MS >= 1000UL &&
              SAFE_FISHER_RAK_DATA_GAP_MS <= 60000UL &&
              SAFE_FISHER_RAK_DATA_JITTER_MS <= 60000UL,
              "DATA gap must be 1..60s, jitter at most 60s");
#if SF8_ROLE == 1
#else
#if SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
#if !defined(WIFI_LoRa_32_V3) && !defined(WIFI_LORA_32_V4) &&               \
    !defined(SAFE_FISHER_HOST_TEST)
#error "Select Tools > Board > Heltec WiFi LoRa 32(V3) or (V4) before compiling"
#endif
// Official V3/V3.2 pins: SDA=17, SCL=18, RST=21, Vext=36, LED=35.
SSD1306Wire screen(0x3c, 100000, SDA_OLED, SCL_OLED, GEOMETRY_128_64,
                   RST_OLED);
sfheltec::BoardUi heltecUi;
#else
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
void queueLog(const char *fmt, ...);
// Keep ACK_MODE routed through the original core. This adapter owns only
// DATA_ONLY scheduling; its random sequence is independent of received ACKs.
#if SAFE_FISHER_RAK_DATA_ONLY
struct RakDataJob {
  sf8::Frame data;
  uint32_t storedAt;
  uint32_t nextAt;
  uint8_t remaining;
};
RakDataJob rakDataJobs[sf8::TABLE_SIZE] = {};
int rakDataActive = -1;
uint16_t rakDataToken = 0;
uint32_t rakDataRng = 1;
uint32_t rakDataRandom(uint32_t n) {
  rakDataRng ^= rakDataRng << 13;
  rakDataRng ^= rakDataRng >> 17;
  rakDataRng ^= rakDataRng << 5;
  return n ? rakDataRng % n : 0;
}
void rakDataQueued(int index, uint32_t now) {
  sf8::Entry &entry = mesh.entries[index];
  // Preserve ALERT -> FIRST_FIX replacement, without ACK-driven cancellation.
  if (entry.data.event == sf8::FIRST_FIX) {
    for (size_t i = 0; i < sf8::TABLE_SIZE; ++i)
      if (rakDataJobs[i].remaining && rakDataJobs[i].data.event == sf8::ALERT &&
          rakDataJobs[i].data.key.session == entry.data.key.session)
        rakDataJobs[i].remaining = 0;
  }
  size_t slot = 0;
  while (slot < sf8::TABLE_SIZE && rakDataJobs[slot].remaining)
    ++slot;
  // publishEvent checks capacity before committing the source ID.
  if (slot == sf8::TABLE_SIZE)
    return;
  RakDataJob &job = rakDataJobs[slot];
  job.data = entry.data;
  job.storedAt = entry.storedAt;
  job.remaining = SAFE_FISHER_RAK_DATA_COPIES;
  job.nextAt = now + rakDataRandom(400);
  entry.forwardPending = false;
}
#endif
bool rakPoll(uint32_t now, bool busy, sf8::Frame &out) {
#if SAFE_FISHER_RAK_DATA_ONLY
  if (busy || mesh.transmitting)
    return false;
  int selected = -1;
  for (size_t i = 0; i < sf8::TABLE_SIZE; ++i) {
    const RakDataJob &job = rakDataJobs[i];
    if (!job.remaining || int32_t(now - job.nextAt) < 0)
      continue;
    if (selected < 0 || int32_t(job.nextAt - rakDataJobs[selected].nextAt) < 0)
      selected = int(i);
  }
  if (selected < 0)
    return false;
  const RakDataJob &job = rakDataJobs[selected];
  out = job.data;
  out.type = sf8::DATA;
  out.sender = sf8::BUOY;
  out.destination = sf8::BROADCAST;
  out.hop = 0;
  out.ttl = sf8::MAX_HOPS;
  if (!++rakDataToken)
    ++rakDataToken;
  out.token = rakDataToken;
  const uint32_t age = uint32_t(job.data.age) + (now - job.storedAt) / 1000;
  out.age = uint16_t(age > 65535 ? 65535 : age);
  const int index = mesh.find(out.key);
  if (index >= 0) {
    mesh.entries[index].sent = true;
    mesh.entries[index].lastToken = out.token;
    mesh.entries[index].lastForwardAt = now;
  }
  mesh.active = out;
  mesh.activeIsProbe = false;
  mesh.transmitting = true;
  rakDataActive = selected;
  return true;
#else
  return mesh.poll(now, busy, out);
#endif
}
void rakTxFinished(uint32_t now, bool ok) {
#if SAFE_FISHER_RAK_DATA_ONLY
  if (!mesh.transmitting || rakDataActive < 0)
    return;
  RakDataJob &job = rakDataJobs[rakDataActive];
  ++mesh.stats.tx;
  if (!ok)
    ++mesh.stats.txErrors;
  const int index = mesh.find(job.data.key);
  if (index >= 0) {
    sf8::Entry &entry = mesh.entries[index];
    if (entry.retryCount < 255)
      ++entry.retryCount;
    entry.forwardPending = false;
  }
  if (job.remaining)
    --job.remaining;
  job.nextAt = now + SAFE_FISHER_RAK_DATA_GAP_MS +
      rakDataRandom(SAFE_FISHER_RAK_DATA_JITTER_MS + 1UL);
  queueLog("[DATA ROUND] S=%08lX ID=%lu TX_OK=%u REMAINING=%u "
           "ROUND_DONE=%u E2E_REQUIRED_FOR_SCHEDULE=0\n",
           (unsigned long)job.data.key.session, (unsigned long)job.data.key.id,
           unsigned(ok), unsigned(job.remaining), unsigned(!job.remaining));
  mesh.transmitting = false;
  rakDataActive = -1;
#else
  mesh.txFinished(now, ok);
#endif
}
sfadapt::AdaptiveSfManager adapt(SF8_ROLE);
sfcontrol::AdaptiveControlPlane control(SF8_ROLE);
sfsos::SosButton sosButton;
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
uint32_t hwTxAt = 0, rxBusyAt = 0;
bool rxBusySeen = false;
uint8_t txBytes[RF_PACKET_MAX_LEN];
uint32_t controlTx = 0, controlTxErrors = 0, lastProposalCheck = 0;
uint32_t lastUiAt = 0, lastLogAt = 0;
uint32_t sosTx = 0, motherFirstTry = 0, motherAfterRetry = 0,
         motherFail = 0, e2eLastMs = 0, e2eMaxMs = 0;
uint32_t activeSosId = 0;
bool activeSosCounted = false, activeSosSlaMiss = false;
uint32_t supersedesSosId = 0, buttonSosId = 0;
uint8_t activeSosType = 0;
bool incidentConfirmedCounted = false, incidentSlaCounted = false;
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
      !strncmp(fmt, "[SOS ", 5) ||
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
  if (len != sf8::DATA_LEN && len != sf8::ACK_LEN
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
    if (hwTxIsControl) {
      controlTx++;
      if (!ok)
        controlTxErrors++;
      hwTxIsControl = false;
    } else {
      rakTxFinished(millis(), ok);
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
        rakTxFinished(millis(), ok);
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
const char *sosTypeName(uint8_t event) {
  return event == sf8::ALERT ? "ALERT" :
         event == sf8::FIRST_FIX ? "FIRST_FIX" : "NONE";
}
// Read-only projection: never schedule, clear or confirm mesh work here.
void logActiveSosState(const char *reason) {
  sf8::Key key = {sf8::BUOY, sourceSession, activeSosId};
  const int index = activeSosId ? mesh.find(key) : -1;
  const sf8::Entry *entry = index >= 0 ? &mesh.entries[index] : nullptr;
  const bool confirmed = activeSosCounted || (entry && entry->motherConfirmed);
  queueLog("[SOS STATE] t=%lu S=%08lX ACTIVE_ID=%lu ACTIVE_TYPE=%s "
           "SUPERSEDES_ID=%lu E2E_CONFIRMED=%u PENDING=%u ENTRY_FOUND=%u "
           "CORE_PENDING=%u HOP_CONFIRMED=%u PROBE=%u RETRY=%u "
           "ACTIVE_SLA_MISS=%u SLA_MISS_TOTAL=%lu REASON=%s\n",
           (unsigned long)millis(), (unsigned long)sourceSession,
           (unsigned long)activeSosId, sosTypeName(activeSosType),
           (unsigned long)supersedesSosId, unsigned(confirmed),
           unsigned(activeSosId && !confirmed), unsigned(entry != nullptr),
           unsigned(entry && entry->criticalPending),
           unsigned(entry && entry->nextHopConfirmed),
           unsigned(entry && entry->probeMode),
           entry ? unsigned(entry->retryCount) : 0U,
           unsigned(activeSosSlaMiss), (unsigned long)motherFail, reason);
}
bool publishEvent(uint8_t event) {
#if SAFE_FISHER_RAK_DATA_ONLY
  if (mesh.transmitting)
    return false;
  bool room = false;
  for (size_t i = 0; i < sf8::TABLE_SIZE; ++i)
    if (!rakDataJobs[i].remaining ||
        (event == sf8::FIRST_FIX && rakDataJobs[i].data.event == sf8::ALERT &&
         rakDataJobs[i].data.key.session == sourceSession))
      room = true;
  if (!room)
    return false;
#endif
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
  const sf8::Key previousKey = {sf8::BUOY, sourceSession, activeSosId};
  const int previousIndex = activeSosId ? mesh.find(previousKey) : -1;
  const bool previousConfirmed = activeSosCounted ||
      (previousIndex >= 0 && mesh.entries[previousIndex].motherConfirmed);
  const bool previousPending = previousIndex >= 0 &&
      mesh.entries[previousIndex].criticalPending;
  int idx = mesh.originate(f, millis());
  if (idx < 0)
    return false;
#if SAFE_FISHER_RAK_DATA_ONLY
  rakDataQueued(idx, millis());
#endif
  sourceId++;
  if (event == sf8::ALERT) {
    buttonSosId = sourceId;
    incidentConfirmedCounted = false;
    incidentSlaCounted = false;
    sosTx++;
    control.setSosActive(true, millis());
  }
  if (event == sf8::ALERT || event == sf8::FIRST_FIX) {
    supersedesSosId = event == sf8::FIRST_FIX ? activeSosId : 0;
    if (supersedesSosId) {
      queueLog("[SOS REPLACED] t=%lu S=%08lX OLD_ID=%lu OLD_TYPE=%s "
               "STATUS=SUPERSEDED E2E_CONFIRMED=%u WAS_PENDING=%u "
               "PENDING=0 SLA_MISS=%u NEW_ID=%lu REASON=FIRST_FIX\n",
               (unsigned long)millis(), (unsigned long)sourceSession,
               (unsigned long)activeSosId, sosTypeName(activeSosType),
               unsigned(previousConfirmed), unsigned(previousPending),
               unsigned(activeSosSlaMiss), (unsigned long)sourceId);
    }
    activeSosId = sourceId;
    activeSosType = event;
    activeSosCounted = false;
    activeSosSlaMiss = false;
    logActiveSosState("PUBLISHED");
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
    if (!incidentSlaCounted) {
      incidentSlaCounted = true;
      motherFail++;
    }
    queueLog("[E2E SLA MISS] S=%08lX ID=%lu elapsed=%lums retries=%u\n",
             (unsigned long)sourceSession, (unsigned long)activeSosId,
             (unsigned long)elapsed, entry.retryCount);
    logActiveSosState("SLA_MISS");
  }
  if (entry.motherConfirmed && !activeSosCounted) {
    activeSosCounted = true;
    e2eLastMs = elapsed;
    if (elapsed > e2eMaxMs)
      e2eMaxMs = elapsed;
    if (!incidentConfirmedCounted) {
      incidentConfirmedCounted = true;
      if (entry.retryCount <= 1)
        motherFirstTry++;
      else
        motherAfterRetry++;
    }
    queueLog("[E2E CONFIRMED] S=%08lX ID=%lu latency=%lums attempts=%u\n",
             (unsigned long)sourceSession, (unsigned long)activeSosId,
             (unsigned long)elapsed, entry.retryCount);
    logActiveSosState("ACK_MOTHER");
  }
}
bool activeSosMotherConfirmed() {
  if (!buttonSosId)
    return false;
  sf8::Key key = {sf8::BUOY, sourceSession, buttonSosId};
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
    buttonSosId = 0;
    supersedesSosId = 0;
    activeSosType = 0;
    activeSosCounted = activeSosSlaMiss = false;
    logActiveSosState("BUTTON_CLEARED");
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
      snprintf(b, sizeof(b), "FIRST FIX ID:%lu",
               (unsigned long)displayed.key.id);
      snprintf(c, sizeof(c), "LAT %.6f", double(displayed.firstLat) / 1e7);
      snprintf(d, sizeof(d), "LON %.6f", double(displayed.firstLon) / 1e7);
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
  // No network Q/consensus state is displayed in this fixed-PHY build.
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
  queueLog("[RAK MODE] MODE=%s COPIES=%u GAP_MS=%lu JITTER_MS=%lu "
           "MOTHER_ACK_TX=UNCHANGED\n",
           SAFE_FISHER_RAK_DATA_ONLY ? "DATA_ONLY_MODE" : "ACK_MODE",
           unsigned(SAFE_FISHER_RAK_DATA_COPIES),
           (unsigned long)SAFE_FISHER_RAK_DATA_GAP_MS,
           (unsigned long)SAFE_FISHER_RAK_DATA_JITTER_MS);
  // In-place seed: avoid a multi-kilobyte temporary Mesh on the MCU stack.
#if SAFE_FISHER_RAK_DATA_ONLY
  rakDataRng = seed ? seed : 1;
#endif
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
  if (rakPoll(millis(), radioBusy(), next)) {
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
      rakTxFinished(millis(), false);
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
  flushLog();
  delay(1);
}
}
#undef SF8_ROLE

namespace R {
FakeRadio Radio;
uint16_t SX126xGetIrqStatus(){return uint16_t(Radio.irq);}
// SAFE FISHER V8.2 ADAPTIVE OBSERVER - SAFE_FISHER_RELAY1_V82_OBSERVER
#define SF8_ROLE 33
// HELTEC V3.2 OLED/LED FIX: Vext=GPIO36, LED=GPIO35, OLED=17/18/21.
// Hardware/application adapter. Protocol state lives in SafeFisherMeshV8.h.
// Upload the entire sketch folder; do not mix V8 with older firmware.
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
#endif
#if SF8_ROLE == 1
#else
#if SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
#if !defined(WIFI_LoRa_32_V3) && !defined(WIFI_LORA_32_V4) &&               \
    !defined(SAFE_FISHER_HOST_TEST)
#error "Select Tools > Board > Heltec WiFi LoRa 32(V3) or (V4) before compiling"
#endif
// Official V3/V3.2 pins: SDA=17, SCL=18, RST=21, Vext=36, LED=35.
SSD1306Wire screen(0x3c, 100000, SDA_OLED, SCL_OLED, GEOMETRY_128_64,
                   RST_OLED);
sfheltec::BoardUi heltecUi;
#else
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
}
#undef SF8_ROLE

namespace R2 {
FakeRadio Radio;
uint16_t SX126xGetIrqStatus(){return uint16_t(Radio.irq);}
// SAFE FISHER V8.2 ADAPTIVE OBSERVER - SAFE_FISHER_RELAY2_V31_V82_OBSERVER
#define SF8_ROLE 34
// HELTEC V3.2 OLED/LED FIX: Vext=GPIO36, LED=GPIO35, OLED=17/18/21.
// Hardware/application adapter. Protocol state lives in SafeFisherMeshV8.h.
// Upload the entire sketch folder; do not mix V8 with older firmware.
#if SF8_ROLE == 1
#else
#if SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
#if !defined(WIFI_LoRa_32_V3) && !defined(WIFI_LORA_32_V4) &&               \
    !defined(SAFE_FISHER_HOST_TEST)
#error "Select Tools > Board > Heltec WiFi LoRa 32(V3) or (V4) before compiling"
#endif
// Official V3/V3.2 pins: SDA=17, SCL=18, RST=21, Vext=36, LED=35.
SSD1306Wire screen(0x3c, 100000, SDA_OLED, SCL_OLED, GEOMETRY_128_64,
                   RST_OLED);
sfheltec::BoardUi heltecUi;
#else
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
// Presentation-only: remember the real FIRST_FIX packet ID per source/session.
// The packet currently on screen may be a later POSITION and must not lend its
// ID to the first-fix label.
static const uint8_t FIRST_FIX_SLOTS = 8;
struct FirstFixId {
  uint8_t source;
  uint32_t session;
  uint32_t id;
};
FirstFixId firstFixIds[FIRST_FIX_SLOTS] = {};
uint8_t firstFixCursor = 0;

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

uint32_t firstFixIdFor(uint8_t source, uint32_t session) {
  if (!session)
    return 0;
  for (uint8_t i = 0; i < FIRST_FIX_SLOTS; ++i) {
    if (firstFixIds[i].source == source &&
        firstFixIds[i].session == session)
      return firstFixIds[i].id;
  }
  return 0;
}

void trackFirstFix(const sf8::Frame &f) {
  if (f.event != sf8::FIRST_FIX || !f.key.session || !f.key.id)
    return;
  for (uint8_t i = 0; i < FIRST_FIX_SLOTS; ++i) {
    if (firstFixIds[i].source == f.key.source &&
        firstFixIds[i].session == f.key.session) {
      if (f.key.id > firstFixIds[i].id)
        firstFixIds[i].id = f.key.id;
      return;
    }
  }
  for (uint8_t i = 0; i < FIRST_FIX_SLOTS; ++i) {
    if (!firstFixIds[i].session) {
      firstFixIds[i].source = f.key.source;
      firstFixIds[i].session = f.key.session;
      firstFixIds[i].id = f.key.id;
      return;
    }
  }
  firstFixIds[firstFixCursor].source = f.key.source;
  firstFixIds[firstFixCursor].session = f.key.session;
  firstFixIds[firstFixCursor].id = f.key.id;
  firstFixCursor = uint8_t((firstFixCursor + 1) % FIRST_FIX_SLOTS);
}

void updateDisplayFrame(const sf8::Frame &f, uint32_t at) {
  if (f.type == sf8::ACK_NEXT)
    return;
  trackFirstFix(f);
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
      const uint32_t firstId =
          firstFixIdFor(displayed.key.source, displayed.key.session);
      snprintf(a, sizeof(a), "FIRST GPS");
      if (firstId)
        snprintf(b, sizeof(b), "FF ID:%lu", (unsigned long)firstId);
      else
        snprintf(b, sizeof(b), "FF ID:--");
      snprintf(c, sizeof(c), "LAT %.6f", double(displayed.firstLat) / 1e7);
      snprintf(d, sizeof(d), "LON %.6f", double(displayed.firstLon) / 1e7);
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
  flushLog();
  delay(1);
}
}
#undef SF8_ROLE

namespace M {
FakeRadio Radio;
uint16_t SX126xGetIrqStatus(){return uint16_t(Radio.irq);}
// SAFE FISHER V8.2 ADAPTIVE OBSERVER - SAFE_FISHER_MOTHER_V4_V82_OBSERVER
#define SF8_ROLE 240
// HELTEC V3.2 OLED/LED FIX: Vext=GPIO36, LED=GPIO35, OLED=17/18/21.
// Hardware/application adapter. Protocol state lives in SafeFisherMeshV8.h.
// Upload the entire sketch folder; do not mix V8 with older firmware.
#if SF8_ROLE == 1
#else
#if SF8_ROLE == 33 || SF8_ROLE == 34 || SF8_ROLE == 240
#if !defined(WIFI_LoRa_32_V3) && !defined(WIFI_LORA_32_V4) &&               \
    !defined(SAFE_FISHER_HOST_TEST)
#error "Select Tools > Board > Heltec WiFi LoRa 32(V3) or (V4) before compiling"
#endif
// Official V3/V3.2 pins: SDA=17, SCL=18, RST=21, Vext=36, LED=35.
SSD1306Wire screen(0x3c, 100000, SDA_OLED, SCL_OLED, GEOMETRY_128_64,
                   RST_OLED);
sfheltec::BoardUi heltecUi;
#else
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
// Presentation-only: remember the real FIRST_FIX packet ID per source/session.
// The packet currently on screen may be a later POSITION and must not lend its
// ID to the first-fix label.
static const uint8_t FIRST_FIX_SLOTS = 8;
struct FirstFixId {
  uint8_t source;
  uint32_t session;
  uint32_t id;
};
FirstFixId firstFixIds[FIRST_FIX_SLOTS] = {};
uint8_t firstFixCursor = 0;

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

uint32_t firstFixIdFor(uint8_t source, uint32_t session) {
  if (!session)
    return 0;
  for (uint8_t i = 0; i < FIRST_FIX_SLOTS; ++i) {
    if (firstFixIds[i].source == source &&
        firstFixIds[i].session == session)
      return firstFixIds[i].id;
  }
  return 0;
}

void trackFirstFix(const sf8::Frame &f) {
  if (f.event != sf8::FIRST_FIX || !f.key.session || !f.key.id)
    return;
  for (uint8_t i = 0; i < FIRST_FIX_SLOTS; ++i) {
    if (firstFixIds[i].source == f.key.source &&
        firstFixIds[i].session == f.key.session) {
      if (f.key.id > firstFixIds[i].id)
        firstFixIds[i].id = f.key.id;
      return;
    }
  }
  for (uint8_t i = 0; i < FIRST_FIX_SLOTS; ++i) {
    if (!firstFixIds[i].session) {
      firstFixIds[i].source = f.key.source;
      firstFixIds[i].session = f.key.session;
      firstFixIds[i].id = f.key.id;
      return;
    }
  }
  firstFixIds[firstFixCursor].source = f.key.source;
  firstFixIds[firstFixCursor].session = f.key.session;
  firstFixIds[firstFixCursor].id = f.key.id;
  firstFixCursor = uint8_t((firstFixCursor + 1) % FIRST_FIX_SLOTS);
}

void updateDisplayFrame(const sf8::Frame &f, uint32_t at) {
  if (f.type == sf8::ACK_NEXT)
    return;
  trackFirstFix(f);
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
      const uint32_t firstId =
          firstFixIdFor(displayed.key.source, displayed.key.session);
      snprintf(a, sizeof(a), "FIRST GPS");
      if (firstId)
        snprintf(b, sizeof(b), "FF ID:%lu", (unsigned long)firstId);
      else
        snprintf(b, sizeof(b), "FF ID:--");
      snprintf(c, sizeof(c), "LAT %.6f", double(displayed.firstLat) / 1e7);
      snprintf(d, sizeof(d), "LON %.6f", double(displayed.firstLon) / 1e7);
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
      dockreport::Frame reportFrame={};
      if(dockreport::decode(r.bytes,r.len,reportFrame)){
        for(unsigned i=0;i<sf8::TABLE_SIZE;++i)if(mesh.entries[i].used && mesh.entries[i].data.key.source==reportFrame.origin && mesh.entries[i].data.key.session==reportFrame.session){reference=1;break;}
        if(haveDisplay && displayed.key.session!=reportFrame.session)reference=2; // other session, not chronological proof
      }
      const bool accepted=dockReport.receive(r.bytes,r.len,r.at,reference);
      if(accepted && dockReport.reason && !strcmp(dockReport.reason,"RX"))
        queueLog("[DOCK_REPORT_RX] DOCKED_REPORTED - UNVERIFIED origin=%02X S=%08lX TXN=%lu RECEIVED_AT=%lu REFERENCE=%s CURRENT_DOCK=UNKNOWN\n",
          reportFrame.origin,(unsigned long)reportFrame.session,(unsigned long)reportFrame.transaction,
          (unsigned long)r.at,reference==1?"KNOWN":reference==2?"OTHER_SESSION":"UNKNOWN");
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
  flushLog();
  delay(1);
}
}
#undef SF8_ROLE

namespace HB {
FakeRadio Radio;
unsigned statusReadCalls=0,irqReadCalls=0;
uint16_t SX126xGetIrqStatus(){++irqReadCalls;return uint16_t(Radio.irq);}
void SX126xClearIrqStatus(uint16_t bits){Radio.irq &= ~bits;}
static const int STDBY_XOSC=1;
void SX126xSetStandby(int){++Radio.xoscExercises;Radio.startupXoscActive=true;Radio.evidenceErrors|=Radio.xoscExerciseErrors;}
void SX126xClearDeviceErrors(){++Radio.clearDeviceErrorCalls;if(!Radio.clearDeviceErrorFails)Radio.evidenceErrors=Radio.clearReadbackErrors;if(Radio.afterClearDeviceErrors)Radio.afterClearDeviceErrors();}
RadioStatus_t SX126xGetStatus(){++statusReadCalls;RadioStatus_t s={};s.Fields.ChipMode=uint8_t(Radio.forcedStatus?Radio.forcedStatus:(Radio.mode==Endpoint::RX?5:2));s.Fields.CmdStatus=Radio.statusTrailingCommand;return s;}
struct FakeDockStatusIO { uint32_t elapsed=0,afterAt=0;unsigned position=0;uint8_t opcode=0;bool selected=false;
 bool modeReadable()const{return Radio.statusReadable && !Radio.actualSleeping;}
 bool busy()const{return position<2?elapsed<Radio.statusBusyBeforeUs:uint32_t(elapsed-afterAt)<Radio.statusBusyAfterUs;}
 bool dio1()const{return Radio.statusDioOverride>=0?Radio.statusDioOverride!=0:Radio.irq!=0;}
 uint32_t clockUs()const{return micros()+elapsed;} void pause(){++elapsed;}
 void select(bool low){selected=low;if(low){position=0;++statusReadCalls;++Radio.statusSelects;}}
 uint8_t transfer(uint8_t value){assert(selected);++Radio.statusTransfers;
  const unsigned p=position++;if(p==0){opcode=value;return 0;}afterAt=elapsed;
  if(opcode==0x1D){if(p<4)return 0;return uint8_t(p==4?Radio.evidenceSync>>8:Radio.evidenceSync);}
  if(opcode==0x17){if(p==1)return 0;return uint8_t(p==2?Radio.evidenceErrors>>8:Radio.evidenceErrors);}
  assert(opcode==0xC0 && p==1 && value==0);++Radio.statusFrames;
  const int chip=Radio.statusSecondMode>=0 && Radio.statusFrames%2==0?Radio.statusSecondMode:(Radio.forcedStatus?Radio.forcedStatus:(Radio.startupXoscActive?3:(Radio.mode==Endpoint::RX?5:2)));
  const uint8_t raw=Radio.forcedRawStatus>=0?uint8_t(Radio.forcedRawStatus):uint8_t((chip<<4)|(Radio.statusCommand<<1));
  if(Radio.statusTransferHook)Radio.statusTransferHook();return raw;}
};
void SX126xGetRxBufferStatus(uint8_t* n,uint8_t* offset){*n=Radio.fifoBytes;*offset=0;}
void SX126xCalibrateImage(uint32_t){++Radio.imageCalibrations;}
void SX126xReadRegisters(uint16_t addr,uint8_t* p,uint16_t n){for(uint16_t i=0;i<n;i++)p[i]=Radio.badReadback?0:uint8_t(addr+i==REG_LR_SYNCWORD?LORA_MAC_PRIVATE_SYNCWORD>>8:LORA_MAC_PRIVATE_SYNCWORD);}
#include "../SAFE_FISHER_HELTEC_V4_BUOY/BuoyHardware.h"
int esp_reset_reason(){return fakeResetReason;}
static const int ESP_RST_TASK_WDT=1;
static const int ESP_RST_DEEPSLEEP=2;
// SAFE FISHER fixed-SF8 experiment - Heltec V4 replacement buoy (node 01)
#define SF8_ROLE 1
// Shared adapter revision includes the Heltec V3.2 OLED/LED fix.
// Hardware/application adapter. Protocol state lives in SafeFisherMeshV8.h.
// Upload the entire sketch folder; do not mix V8 with older firmware.
#if !defined(WIFI_LORA_32_V4) && !defined(SAFE_FISHER_HOST_TEST)
#error "Select Heltec WiFi LoRa 32(V4), USB CDC enabled"
#endif
// This sketch targets V4.3 KCT8103L; reject an IDE FEM menu mismatch.
// Host simulation has no physical FEM. Native builds must pass this guard.
#if !defined(SAFE_FISHER_HOST_TEST)
#if !defined(USE_KCT8103L_PA) || defined(USE_NONE_PA) || defined(USE_GC1109_PA)
#error "SAFE FISHER V4.3 requires KCT8103L: select LORA_FEM_TYPE=1"
#endif
#endif
SSD1306Wire screen(0x3c, 100000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);
sfheltec::BoardUi heltecUi;

// All nodes: PRIVATE sync 0x12 (Radio.SetPublicNetwork(false)).
// CRC, explicit header, normal IQ. One radio, one fixed receive configuration.
static const uint32_t RF_HZ = 922000000UL;
static const uint32_t POSITION_INTERVAL_MS = 60000UL,
                      HEARTBEAT_INTERVAL_MS = 60000UL;
static const uint32_t TX_WATCHDOG_MS = 9000UL;
// ESP32 task watchdog is configured independently of the protocol role.
void platformWatchdogBegin() { buoyWatchdogBegin(); }
void platformWatchdogFeed() { buoyWatchdogFeed(); }
void platformWatchdogMark(uint8_t) {}
bool platformWasWatchdogReset() { return esp_reset_reason() == ESP_RST_TASK_WDT; }
static const uint8_t RX_RING_SIZE = 8;
static const size_t RF_PACKET_MAX_LEN =
    sfcontrol::CONTROL_LEN > sf8::DATA_LEN ? sfcontrol::CONTROL_LEN
                                           : sf8::DATA_LEN;
sf8::Mesh mesh(SF8_ROLE);
sfadapt::AdaptiveSfManager adapt(SF8_ROLE);
sfcontrol::AdaptiveControlPlane control(SF8_ROLE);
sfsos::SosButton sosButton;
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
bool dockRxQuiescing = false; // False throughout ordinary Stage C RUN.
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
uint32_t supersedesSosId = 0, buttonSosId = 0;
uint8_t activeSosType = 0;
// KPI follows the current anchor; the button keeps its original ALERT key.
// Historical counters count incidents once, not both ALERT and FIRST_FIX.
bool incidentConfirmedCounted = false, incidentSlaCounted = false;
int16_t lastRSSI = 0;
int8_t lastSNR = 0;
bool haveRSSI = false;
bool haveQualityEvidence = false;
// Mother V4 may occasionally report callback RSSI=0. 0 is not accepted as a
// usable field RSSI measurement here. Keep SNR untouched and display/log R:NA.
static const int16_t RSSI_INVALID = INT16_MAX;
uint32_t rssiInvalidCount = 0;
sf8::Frame displayed = {};
// The source session is also the buoy OLED's authority. Relayed packets from
// previous boots must not retire this session or replace the local display.
uint32_t sourceSession = 0;
bool haveDisplay = false;
uint32_t displayAt = 0;
uint32_t retiredSessions[8] = {};
uint8_t retiredCursor = 0;
// Presentation-only: remember the real FIRST_FIX packet ID per source/session.
// The packet currently on screen may be a later POSITION and must not lend its
// ID to the first-fix label.
static const uint8_t FIRST_FIX_SLOTS = 8;
struct FirstFixId {
  uint8_t source;
  uint32_t session;
  uint32_t id;
};
FirstFixId firstFixIds[FIRST_FIX_SLOTS] = {};
uint8_t firstFixCursor = 0;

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
      !strncmp(fmt, "[SOS ", 5) ||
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
bool dockApplicationActive();
namespace sfno {
static inline void tcxoAfterRadioInit(int result);
static inline int tcxoFinishConfiguration(int result);
static inline void tcxoAfterRxStart();
static inline void tcxoAfterTx(bool ok);
}
void stageCSetup();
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
#if 1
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
  if (dockRxQuiescing)
    return;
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
int configureRadio(bool recovery = false) {
  const int initialized = Radio.Init(&radioEvents);
  sfno::tcxoAfterRadioInit(initialized);
  if (recovery && initialized != 0)
    return initialized;
  // The driver caches ImageCalibrated across Radio.Init/hardware reset.
  // Restore image calibration explicitly only in the recovery path.
  if (recovery)
    SX126xCalibrateImage(RF_HZ);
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
  return sfno::tcxoFinishConfiguration(initialized);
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
#if 1
  if (dockRxQuiescing) {
    const uint16_t known = IRQ_RX_DONE | IRQ_RX_TX_TIMEOUT | IRQ_HEADER_ERROR |
                           IRQ_CRC_ERROR | IRQ_PREAMBLE_DETECTED | IRQ_HEADER_VALID;
    if (SX126xGetIrqStatus() & uint16_t(~known))
      return; // Preserve unclassified IRQ; no synthetic private ISR replay.
  }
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
      dockReport.finished(millis(),ok,digitalRead(4)==HIGH && digitalRead(6)==HIGH);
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
    sfno::tcxoAfterTx(ok);
  }
  if (!hwTransmitting && rxRestartFlag) {
    rxRestartFlag = false;
    armReceive();
  }
}
bool radioBusy() {
  if (dockRxQuiescing)
    return true;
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
}

uint32_t firstFixIdFor(uint8_t source, uint32_t session) {
  if (!session)
    return 0;
  for (uint8_t i = 0; i < FIRST_FIX_SLOTS; ++i) {
    if (firstFixIds[i].source == source &&
        firstFixIds[i].session == session)
      return firstFixIds[i].id;
  }
  return 0;
}

void trackFirstFix(const sf8::Frame &f) {
  if (f.event != sf8::FIRST_FIX || !f.key.session || !f.key.id)
    return;
  for (uint8_t i = 0; i < FIRST_FIX_SLOTS; ++i) {
    if (firstFixIds[i].source == f.key.source &&
        firstFixIds[i].session == f.key.session) {
      if (f.key.id > firstFixIds[i].id)
        firstFixIds[i].id = f.key.id;
      return;
    }
  }
  for (uint8_t i = 0; i < FIRST_FIX_SLOTS; ++i) {
    if (!firstFixIds[i].session) {
      firstFixIds[i].source = f.key.source;
      firstFixIds[i].session = f.key.session;
      firstFixIds[i].id = f.key.id;
      return;
    }
  }
  firstFixIds[firstFixCursor].source = f.key.source;
  firstFixIds[firstFixCursor].session = f.key.session;
  firstFixIds[firstFixCursor].id = f.key.id;
  firstFixCursor = uint8_t((firstFixCursor + 1) % FIRST_FIX_SLOTS);
}

void updateDisplayFrame(const sf8::Frame &f, uint32_t at) {
  if (f.type == sf8::ACK_NEXT)
    return;
  if (f.key.source != sf8::BUOY || f.key.session != sourceSession)
    return;
  trackFirstFix(f);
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
uint32_t sourceId = 0, lastPublishAt = 0, lastGpsLog = 0;
uint32_t gpsLastByteAt = 0;
bool gpsHaveBytes = false;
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
const char *sosTypeName(uint8_t event) {
  return event == sf8::ALERT ? "ALERT" :
         event == sf8::FIRST_FIX ? "FIRST_FIX" : "NONE";
}
// Read-only projection: never schedule, clear or confirm mesh work here.
void logActiveSosState(const char *reason) {
  sf8::Key key = {sf8::BUOY, sourceSession, activeSosId};
  const int index = activeSosId ? mesh.find(key) : -1;
  const sf8::Entry *entry = index >= 0 ? &mesh.entries[index] : nullptr;
  const bool confirmed = activeSosCounted || (entry && entry->motherConfirmed);
  queueLog("[SOS STATE] t=%lu S=%08lX ACTIVE_ID=%lu ACTIVE_TYPE=%s "
           "SUPERSEDES_ID=%lu E2E_CONFIRMED=%u PENDING=%u ENTRY_FOUND=%u "
           "CORE_PENDING=%u HOP_CONFIRMED=%u PROBE=%u RETRY=%u "
           "ACTIVE_SLA_MISS=%u SLA_MISS_TOTAL=%lu REASON=%s\n",
           (unsigned long)millis(), (unsigned long)sourceSession,
           (unsigned long)activeSosId, sosTypeName(activeSosType),
           (unsigned long)supersedesSosId, unsigned(confirmed),
           unsigned(activeSosId && !confirmed), unsigned(entry != nullptr),
           unsigned(entry && entry->criticalPending),
           unsigned(entry && entry->nextHopConfirmed),
           unsigned(entry && entry->probeMode),
           entry ? unsigned(entry->retryCount) : 0U,
           unsigned(activeSosSlaMiss), (unsigned long)motherFail, reason);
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
  const sf8::Key previousKey = {sf8::BUOY, sourceSession, activeSosId};
  const int previousIndex = activeSosId ? mesh.find(previousKey) : -1;
  const bool previousConfirmed = activeSosCounted ||
      (previousIndex >= 0 && mesh.entries[previousIndex].motherConfirmed);
  const bool previousPending = previousIndex >= 0 &&
      mesh.entries[previousIndex].criticalPending;
  int idx = mesh.originate(f, millis());
  if (idx < 0)
    return false;
  sourceId++;
  if (event == sf8::ALERT) {
    buttonSosId = sourceId;
    incidentConfirmedCounted = false;
    incidentSlaCounted = false;
    sosTx++;
    control.setSosActive(true, millis());
  }
  if (event == sf8::ALERT || event == sf8::FIRST_FIX) {
    supersedesSosId = event == sf8::FIRST_FIX ? activeSosId : 0;
    if (supersedesSosId) {
      queueLog("[SOS REPLACED] t=%lu S=%08lX OLD_ID=%lu OLD_TYPE=%s "
               "STATUS=SUPERSEDED E2E_CONFIRMED=%u WAS_PENDING=%u "
               "PENDING=0 SLA_MISS=%u NEW_ID=%lu REASON=FIRST_FIX\n",
               (unsigned long)millis(), (unsigned long)sourceSession,
               (unsigned long)activeSosId, sosTypeName(activeSosType),
               unsigned(previousConfirmed), unsigned(previousPending),
               unsigned(activeSosSlaMiss), (unsigned long)sourceId);
    }
    activeSosId = sourceId;
    activeSosType = event;
    activeSosCounted = false;
    activeSosSlaMiss = false;
    logActiveSosState("PUBLISHED");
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
    if (!incidentSlaCounted) {
      incidentSlaCounted = true;
      motherFail++;
    }
    queueLog("[E2E SLA MISS] S=%08lX ID=%lu elapsed=%lums retries=%u\n",
             (unsigned long)sourceSession, (unsigned long)activeSosId,
             (unsigned long)elapsed, entry.retryCount);
    logActiveSosState("SLA_MISS");
  }
  if (entry.motherConfirmed && !activeSosCounted) {
    activeSosCounted = true;
    e2eLastMs = elapsed;
    if (elapsed > e2eMaxMs)
      e2eMaxMs = elapsed;
    if (!incidentConfirmedCounted) {
      incidentConfirmedCounted = true;
      if (entry.retryCount <= 1)
        motherFirstTry++;
      else
        motherAfterRetry++;
    }
    queueLog("[E2E CONFIRMED] S=%08lX ID=%lu latency=%lums attempts=%u\n",
             (unsigned long)sourceSession, (unsigned long)activeSosId,
             (unsigned long)elapsed, entry.retryCount);
    logActiveSosState("ACK_MOTHER");
  }
}
bool activeSosMotherConfirmed() {
  if (!buttonSosId)
    return false;
  sf8::Key key = {sf8::BUOY, sourceSession, buttonSosId};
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
    buttonSosId = 0;
    supersedesSosId = 0;
    activeSosType = 0;
    activeSosCounted = activeSosSlaMiss = false;
    logActiveSosState("BUTTON_CLEARED");
    queueLog("[SOS BUTTON] CLEARED_AFTER_MOTHER_CONFIRM\n");
  }
#endif
}
void serviceApplication() {
  serviceRescueKpi();
  serviceSosButton();
  while (Serial1.available()) {
    gps.encode(Serial1.read());
    gpsLastByteAt = millis();
    gpsHaveBytes = true;
  }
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
  if (gotFix && !firstFixPublished && dockApplicationActive())
    firstFixPublished = publishEvent(sf8::FIRST_FIX);
  uint32_t interval = gotFix ? POSITION_INTERVAL_MS : HEARTBEAT_INTERVAL_MS;
  if (millis() - lastPublishAt >= interval && dockApplicationActive())
    publishEvent(gotFix ? sf8::POSITION : sf8::HEARTBEAT);
  if (millis() - lastGpsLog >= 5000) {
    lastGpsLog = millis();
    queueLog("[GPS] t=%lu SAT=%lu EVER_FIX=%u CURRENT_FIX=%u "
             "GPS_AGE_MS=%lu FIRST_QUEUED=%u UART_BYTES=%lu NMEA_OK=%lu "
             "NMEA_BAD=%lu UART_AGE_MS=%lu\n",
             (unsigned long)millis(), (unsigned long)gps.satellites.value(),
             gotFix, currentFix,
             (unsigned long)(gotFix ? millis() - fixAt : UINT32_MAX),
             firstFixPublished, (unsigned long)gps.charsProcessed(),
             (unsigned long)gps.passedChecksum(),
             (unsigned long)gps.failedChecksum(),
             (unsigned long)(gpsHaveBytes ? millis() - gpsLastByteAt : UINT32_MAX));
  }
}
#else
void serviceApplication() {}
#endif

void showStatus() {
  if (!heltecUi.oledReady())
    return; // No buffer access after failed OLED initialization.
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
      const uint32_t firstId =
          firstFixIdFor(displayed.key.source, displayed.key.session);
      snprintf(a, sizeof(a), "FIRST GPS");
      if (firstId)
        snprintf(b, sizeof(b), "FF ID:%lu", (unsigned long)firstId);
      else
        snprintf(b, sizeof(b), "FF ID:--");
      snprintf(c, sizeof(c), "LAT %.6f", double(displayed.firstLat) / 1e7);
      snprintf(d, sizeof(d), "LON %.6f", double(displayed.firstLon) / 1e7);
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
#if 1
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
  // No network Q/consensus state is displayed in this fixed-PHY build.
#if 1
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


#include "../SAFE_FISHER_HELTEC_V4_BUOY/HallLedNoSleep.h"
bool dockApplicationActive() {
  return sfno::manager.active && sfno::manager.phase == sfdock::Manager::RUN;
}

void stageCSetup() {
  uint32_t seed = 1;
#if 1
  rtc_gpio_hold_dis(GPIO_NUM_2);
  rtc_gpio_hold_dis(GPIO_NUM_7);
  heltecUi.begin(screen, SF8_ROLE);
  // Keep UI diagnostics visible before the licensed Heltec radio runtime is
  // started. If activation is missing, OLED PROBE still identifies hardware.
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  seed = esp_random();
  sourceSession = seed ? seed : 1;
#if SAFE_FISHER_SOS_BUTTON_PIN >= 0
  pinMode(SAFE_FISHER_SOS_BUTTON_PIN,
          SAFE_FISHER_SOS_BUTTON_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
#endif
  buoyGnssBegin();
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
  // Cold-dock initialization and verified Deep Sleep wake reset the external
  // chip too; restore calibration despite the driver's retained RTC cache.
  const bool waking = SF_TEST_HALL_VERIFIED &&
      (SF_TEST_WAKE_VERIFIED || SF_TWO_HALL_BENCH_SLEEP) &&
      esp_reset_reason() == ESP_RST_DEEPSLEEP;
  const int configured = configureRadio(sfno::quietBoot || waking);
  if ((sfno::quietBoot || waking) && (configured != 0 || !sfno::closeIO.stopped())) {
    sfno::coldConfigOK = false;
    sfno::manager.active = true;
    sfno::manager.phase = sfdock::Manager::RECOVERY_BLOCKED;
    dockRxQuiescing = true;
    queueLog("[RADIO_RECOVERY_FAILED] COLD_BOOT_INIT=1 SLEEP_LOCKED=1\n");
    return;
  }
#endif
#if 1
  // Reassert Vext after radio initialization because it also powers the RF
  // switch on Heltec V3/V3.2.
  heltecUi.keepPowerOn();
#endif
  armReceive();
  sfno::tcxoAfterRxStart();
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
  queueLog("[BUOY HARDWARE] HELTEC_V4 NODE=01 GNSS_RX=%d GNSS_TX=%d BAUD=%lu RESET=%u\n",
           BUOY_GNSS_RX_PIN, BUOY_GNSS_TX_PIN, (unsigned long)BUOY_GNSS_BAUD,
           unsigned(esp_reset_reason()));
  queueLog("[BUOY BOOT] S=%08lX NEXT_ID=%lu GPS=L76K POWER34=LOW WAKE40=HIGH RESET42=HIGH\n",
           (unsigned long)sourceSession, (unsigned long)(sourceId + 1));
  queueLog("[GPS GPIO] INIT=4 POWER34=%d WAKE40=%d RESET42=%d\n",
           digitalRead(BUOY_GNSS_POWER_PIN), digitalRead(BUOY_GNSS_WAKE_PIN),
           digitalRead(BUOY_GNSS_RESET_PIN));
  queueLog("[GPS CONFIG] PCAS03=GGA_RMC PCAS06=VERSION SENT BAUD=9600\n");
  queueLog("[KPI BUILD] REV=SOS_STATE_1 REPORT_ONLY=1 "
           "MOTHER_FAIL_MEANS=HISTORICAL_SLA_MISS\n");
#if SF8_ROLE == 1
#if SAFE_FISHER_SOS_BUTTON_PIN < 0
  // Compatibility mode for existing observer hardware. Production builds
  // should configure the physical button and will no longer auto-alert.
  if (dockApplicationActive())
    publishEvent(sf8::ALERT);
#endif
#endif
  showStatus();
}

void setup() {
#if DOCKED_REPORTED_V1
  // Banner uses the existing nonblocking log queue.
  queueLog("[DOCKED_REPORTED_V1] LAB_ONLY=1 DEPLOYMENT_BLOCKED=1 HISTORY_ONLY=1 BUILD=PHASE2_V1\n");
#endif
  Serial.begin(115200);
  delay(200);
  platformWatchdogBegin();
  sfno::logWakeCause();
  if (sfno::provisionMode()) {sfno::provisionBegin();return;}
  sfno::begin();
  if (sfno::manager.active) {
    sfno::intentBeforeRadio();
    sfno::stageStarted = true;
    stageCSetup();
  }
}

void loop() {
  platformWatchdogFeed();
  if (sfno::provisionMode()) {sfno::provisionService();delay(1);return;}
  sfno::service();
  if (!sfno::stageStarted) {
    if (sfno::manager.active) {
      sfno::intentBeforeRadio();
      sfno::stageStarted = true;
      stageCSetup(); // Exactly once per boot, never used to recover live RF.
    } else if (sfno::coldDockStartAllowed()) {
      sfno::quietBoot = true;
      sfno::stageStarted = true;
      sfno::startColdSampling();
      stageCSetup(); // Same licensed hardware/GNSS init; manager is inactive.
      if (!sfno::finishColdSampling()) {
        sfno::manager.active = true;
        queueLog("[DOCK] COLD_BOOT_INPUT_UNCERTAIN SOS_LATCHED=1\n");
      }
      // Initialization contains existing blocking setup calls. Re-sample and
      // revalidate continuity rather than assuming Hall stayed docked in them.
      sfno::service();
    } else {
      sfno::afterRx();
      delay(1);
      return;
    }
  }

#if 1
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
#if 1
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
  // A quiet cold boot may be undocked/aborted before Sleep. Publish the same
  // initial ALERT once, before FIRST_FIX/POSITION, without reinitializing RF,
  // reseeding mesh, or changing this boot's Session. Enqueue failure keeps it
  // pending; the existing mesh scheduler/expiry remains responsible for space.
  if (sfno::quietBoot && dockApplicationActive()) {
#if SF8_ROLE == 1 && SAFE_FISHER_SOS_BUTTON_PIN < 0
    if (publishEvent(sf8::ALERT))
      sfno::quietBoot = false;
#else
    sfno::quietBoot = false; // Preserve the existing physical-button profile.
#endif
  }
  if (!sfno::quietBoot || !sfno::manager.active)
    serviceApplication();
#if DOCKED_REPORTED_V1
  dockReport.observe(sfno::coldConfigOK && sfno::manager.active && activeSosId && sfno::manager.docked() &&
      sfno::manager.phase==sfdock::Manager::RUN,
      sfno::manager.authorized,sfno::manager.hallState==sfdock::SOS_ACTIVE,
      sourceSession,activeSosId,millis());
  const bool reportWindow=sfno::manager.phase==sfdock::Manager::RUN && dockReport.pendingSource();
  if (!reportWindow && !sfno::afterRx()) {
#else
  if (!sfno::afterRx()) {
#endif
    flushLog();
    delay(1);
    return;
  }
  if (sfno::quietBoot && !sfno::manager.active) {
    // Decode accepted RX normally, but do not send queued relay/control jobs
    // while the locally verified cold dock is awaiting close revalidation.
    flushLog();
    delay(1);
    return;
  }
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
     mesh.controlAllowed(millis(),2600) && !radioBusy() &&
     sfno::coldConfigOK && sfno::manager.phase==sfdock::Manager::RUN && sfno::manager.authorized ){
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
             "MOTHER_FAIL=%lu E2E_LAST_MS=%lu E2E_MAX_MS=%lu PENDING=%lu "
             "ACTIVE_ID=%lu ACTIVE_TYPE=%s ACTIVE_SLA_MISS=%u "
             "SLA_MISS_TOTAL=%lu\n",
             (unsigned long)sosTx, (unsigned long)motherFirstTry,
             (unsigned long)motherAfterRetry, (unsigned long)motherFail,
             (unsigned long)e2eLastMs, (unsigned long)e2eMaxMs,
             (unsigned long)pending, (unsigned long)activeSosId,
             sosTypeName(activeSosType), unsigned(activeSosSlaMiss),
             (unsigned long)motherFail);
    logActiveSosState("PERIODIC");
#endif
  }
  flushLog();
  delay(1);
}
}
#undef SF8_ROLE
