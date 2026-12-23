#pragma once
#define SF_CLOSE_DIAGNOSTICS_V1 1
#include "HallLedNoSleepConfig.h"
#include "SafeFisherDockManager.h"
#include "DockStatusTransport.h"
#ifndef SAFE_FISHER_HOST_TEST
#include <nvs.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <esp_attr.h>
#include <esp_err.h>
#include "driver/sx126x-board.h"
#include "ESP32_Mcu.h"
#include <../../esp_driver_gpio/include/driver/gpio.h>
#endif
namespace sfno {
static inline bool provisionMode(){return SF_TEST_NVS_PROVISION_BENCH!=0;}
#if SF_TEST_NVS_PROVISION_BENCH
static char provisionLine[64]={};
static uint8_t provisionLength=0;
static bool provisionOverflow=false,provisionArmed=false;
static uint32_t provisionArmedAt=0;
static esp_err_t readProvisionRecord(uint8_t& value) {
  nvs_handle_t handle=0;
  esp_err_t result=nvs_open("sf-dock-v1",NVS_READONLY,&handle);
  if(result==ESP_OK){result=nvs_get_u8(handle,"active",&value);nvs_close(handle);}
  return result;
}
static void provisionCommand(const char* command) {
  if(!strcmp(command,"CANCEL")){provisionArmed=false;Serial.println("PROVISION CANCELLED");return;}
  uint8_t value=0xFF;
  if(!strcmp(command,"STATUS")) {
    const esp_err_t result=readProvisionRecord(value);
    Serial.printf("NVS STATUS err=%d value=%u\n",int(result),unsigned(value));return;
  }
  if(!strcmp(command,"PROVISION ACTIVE")) {
    provisionArmed=readProvisionRecord(value)==ESP_ERR_NVS_NOT_FOUND;
    provisionArmedAt=millis();
    Serial.println(provisionArmed?"CONFIRM ACTIVE within 30s":"EXISTING_OR_ERROR PRESERVED");return;
  }
  if(strcmp(command,"CONFIRM ACTIVE")){provisionArmed=false;Serial.println("COMMAND REJECTED");return;}
  const bool allowed=provisionArmed && uint32_t(millis()-provisionArmedAt)<=30000UL;
  provisionArmed=false;
  if(!allowed || readProvisionRecord(value)!=ESP_ERR_NVS_NOT_FOUND){Serial.println("PROVISION REFUSED");return;}
  nvs_handle_t handle=0;
  esp_err_t result=nvs_open("sf-dock-v1",NVS_READWRITE,&handle);
  if(result==ESP_OK) {
    // Recheck on the write handle too. Never overwrite an existing value/type.
    result=nvs_get_u8(handle,"active",&value);
    if(result==ESP_ERR_NVS_NOT_FOUND) {
      result=nvs_set_u8(handle,"active",1);
      if(result==ESP_OK)result=nvs_commit(handle);
    } else {nvs_close(handle);Serial.println("EXISTING_OR_ERROR PRESERVED");return;}
    nvs_close(handle);
  }
  if(result==ESP_OK && readProvisionRecord(value)==ESP_OK && value==1)
    Serial.println("PROVISION VERIFIED ACTIVE=1; rebuild BENCH=0 before SOS use");
  else Serial.println("PROVISION FAILED; record must be re-read; SLEEP LOCKED");
}
#endif
static inline void provisionBegin() {
#if SF_TEST_NVS_PROVISION_BENCH
  Serial.println("NVS MAINTENANCE RF_OFF; STATUS / PROVISION ACTIVE / CONFIRM ACTIVE / CANCEL");
#endif
}
static inline void provisionService() {
#if SF_TEST_NVS_PROVISION_BENCH
  for(uint8_t count=0;count<32 && Serial.available();++count) {
    const int ch=Serial.read();
    if(ch=='\r')continue;
    if(ch=='\n') {
      if(provisionOverflow){provisionArmed=false;Serial.println("LINE TOO LONG REJECTED");}
      else {provisionLine[provisionLength]=0;provisionCommand(provisionLine);}
      provisionLength=0;provisionOverflow=false;
    } else if(provisionLength<sizeof(provisionLine)-1)provisionLine[provisionLength++]=char(ch);
    else provisionOverflow=true;
  }
#endif
}
static sfdock::Manager manager(200,5000);
static bool stageStarted=false,logged=false,inputSetupOK=true;
// Transport was initialized in verified dock; initial ALERT is still deferred.
// This is startup bookkeeping, not a second SOS latch or a persisted Session.
static bool quietBoot=false;
static bool coldConfigOK=true;
static uint32_t logAt=0,cutoffDrops=0;
static int sampledD4=-1,sampledD6=-1;
static bool sampledValid=false,sampledProof=false;
static esp_err_t nvsOpenError=ESP_OK,nvsGetError=ESP_OK;
static bool nvsGetCalled=false;
static uint8_t nvsReadValue=0xFF;
static uint32_t nvsReadAt=0,nvsLogAt=0;
static bool nvsLogged=false;
// Observe values returned by existing radio checks. Logging must not issue
// additional SPI/status/IRQ/FIFO reads or clear an IRQ to obtain diagnostics.
struct RadioObservation {
  sfstatus::Result transport;
  sfstatus::Evidence evidence;
  int driver;
  bool standbyVerified,rxVerified;
  bool statusValid,irqValid;
  uint8_t mode,command;
  uint16_t irq;
  uint32_t statusAt,irqAt;
  RadioObservation():driver(-1),standbyVerified(false),rxVerified(false),statusValid(false),irqValid(false),mode(0),command(0),
    irq(0),statusAt(0),irqAt(0){}
};
static RadioObservation observedRadio,firstFaultRadio;
static char firstCloseFault[64]="NONE",lastCloseNote[64]="NONE";
static uint32_t firstCloseAt=0,lastCloseAt=0,firstRxOverflow=0;
static uint8_t firstRxQueue=0;
static bool firstFaultCaptured=false,firstTxPending=false;
static const char* lastResumeResult="NOT_ATTEMPTED";
static RadioObservation liveRadio;
static uint32_t liveAt=0;
static uint16_t liveIrq=0;
static uint8_t liveQueue=0;
static bool haveLive=false;
static uint32_t runLogAt=0;
static bool runLogged=false;
// Diagnostic-only snapshots. Never used to authorize Sleep or recovery.
enum StandbyVetoBit {
  V_UNOWNED=1UL<<0, V_INCOMPLETE=1UL<<1, V_IO_A=1UL<<2, V_IO_SYNC=1UL<<3,
  V_IO_ERRORS=1UL<<4, V_IO_B=1UL<<5, V_RAW_A=1UL<<6, V_RAW_B=1UL<<7,
  V_MODE_A=1UL<<8, V_MODE_B=1UL<<9, V_SYNC=1UL<<10,
  V_CMD_A=1UL<<11, V_CMD_B=1UL<<12, V_ERRORS=1UL<<13,
  V_DRIVER=1UL<<14, V_HW_TX=1UL<<15, V_MESH_TX=1UL<<16
};
static uint32_t standbyVetoMask(const RadioObservation& r,bool owned,bool hw,bool mt) {
  if(!owned)return V_UNOWNED;
  const sfstatus::Evidence& e=r.evidence;uint32_t m=0;
  if(!e.complete)m|=V_INCOMPLETE;
  if(e.first.error!=sfstatus::OK)m|=V_IO_A;
  if(e.frames>=2 && e.registerIO.error!=sfstatus::OK)m|=V_IO_SYNC;
  if(e.frames>=3 && e.errorIO.error!=sfstatus::OK)m|=V_IO_ERRORS;
  if(e.frames>=4 && e.last.error!=sfstatus::OK)m|=V_IO_B;
  if(e.frames>=1 && e.first.error==sfstatus::OK) {
    if(!sfstatus::sane(e.first.raw))m|=V_RAW_A;
    else if(sfstatus::mode(e.first.raw)!=2)m|=V_MODE_A;
    if(sfstatus::commandError(e.first.raw))m|=V_CMD_A;
  }
  if(e.frames>=4 && e.last.error==sfstatus::OK) {
    if(!sfstatus::sane(e.last.raw))m|=V_RAW_B;
    else if(sfstatus::mode(e.last.raw)!=2)m|=V_MODE_B;
    if(sfstatus::commandError(e.last.raw))m|=V_CMD_B;
  }
  if(e.frames>=2 && e.registerIO.error==sfstatus::OK && e.sync!=e.expected)m|=V_SYNC;
  if(e.frames>=3 && e.errorIO.error==sfstatus::OK && e.errors)m|=V_ERRORS;
  if(r.driver!=RF_IDLE)m|=V_DRIVER;
  if(hw)m|=V_HW_TX;
  if(mt)m|=V_MESH_TX;
  return m;
}
static const char* standbyVetoCode(uint32_t m) {
  if(m&V_UNOWNED)return "STAGE_UNOWNED";
  if(m&V_IO_A)return "IO_STATUS_A";
  if(m&V_IO_SYNC)return "IO_SYNC";
  if(m&V_IO_ERRORS)return "IO_ERRORS";
  if(m&V_IO_B)return "IO_STATUS_B";
  if(m&V_RAW_A)return "RAW_A_INVALID";
  if(m&V_RAW_B)return "RAW_B_INVALID";
  if(m&V_MODE_A)return "MODE_A_NOT_RC";
  if(m&V_MODE_B)return "MODE_B_NOT_RC";
  if(m&V_SYNC)return "SYNC_MISMATCH";
  if(m&V_CMD_A)return "CMD_A_ERROR";
  if(m&V_CMD_B)return "CMD_B_ERROR";
  if(m&V_ERRORS)return "DEVICE_ERRORS";
  if(m&V_DRIVER)return "DRIVER_NOT_IDLE";
  if(m&V_HW_TX)return "HW_TX_PENDING";
  if(m&V_MESH_TX)return "MESH_TX_PENDING";
  return m&V_INCOMPLETE?"PROBE_INCOMPLETE":"NO_VETO";
}
struct StandbyVetoSnapshot {
  RadioObservation radio;
  uint32_t at,sequence,mask,drops;
  uint8_t attempt,phase,queued;
  bool valid,owned,configured,hw,mt;
  StandbyVetoSnapshot():at(0),sequence(0),mask(0),drops(0),attempt(0),phase(0),queued(0),
    valid(false),owned(false),configured(false),hw(false),mt(false){}
};
static StandbyVetoSnapshot firstStandbyVeto,lastStandbyVeto,printingStandbyVeto;
static uint32_t standbyVetoCount=0;
static uint8_t standbyVetoPage=0;
static bool standbyPrintLatest=false;
static const char* standbyPrintKind="FIRST";
static void captureStandbyVeto(bool owned) {
  StandbyVetoSnapshot& v=lastStandbyVeto;
  v.radio=owned?observedRadio:RadioObservation();v.at=millis();v.sequence=++standbyVetoCount;
  v.owned=owned;v.configured=coldConfigOK;v.hw=hwTransmitting;v.mt=mesh.transmitting;
  v.mask=standbyVetoMask(v.radio,owned,v.hw,v.mt);v.attempt=manager.closeAttemptCount();
  v.phase=uint8_t(manager.phase);v.queued=uint8_t((rxHead+RX_RING_SIZE-rxTail)%RX_RING_SIZE);
  v.drops=rxOverflow;v.valid=true;
  if(!firstStandbyVeto.valid)firstStandbyVeto=v;
}
static void logStandbyVetoIO(const char* kind,uint32_t seq,const char* step,bool done,const sfstatus::Result& r) {
  queueLog("[STANDBY IO] KIND=%s SEQ=%lu STEP=%s READ=%u IO=%s BUSY=%u/%u DIO=%u/%u WAIT_US=%lu\n",
    kind,(unsigned long)seq,step,unsigned(done),done?sfstatus::name(r.error):"NOT_READ",
    unsigned(r.busyBefore),unsigned(r.busyAfter),unsigned(r.dioBefore),unsigned(r.dioAfter),(unsigned long)r.elapsedUs);
}
static inline void logStandbyVetoPage() {
  if(!firstStandbyVeto.valid)return;
  if(!standbyVetoPage) {
    const bool latest=standbyPrintLatest && lastStandbyVeto.sequence!=firstStandbyVeto.sequence;
    printingStandbyVeto=latest?lastStandbyVeto:firstStandbyVeto;
    standbyPrintKind=latest?"LAST":"FIRST";standbyPrintLatest=!standbyPrintLatest;
  }
  const StandbyVetoSnapshot& v=printingStandbyVeto;
  const sfstatus::Evidence& e=v.radio.evidence;
  if(standbyVetoPage==0)queueLog("[STANDBY VETO] KIND=%s SEQ=%lu AT=%lu ATTEMPT=%u PHASE=%u MASK=0x%08lX CODE=%s STAGE=%u CFG=%u HW_TX=%u MESH_TX=%u Q=%u RXDROP=%lu IRQ_VALID=%u IRQ=0x%04X IRQ_AT=%lu\n",
    standbyPrintKind,(unsigned long)v.sequence,(unsigned long)v.at,unsigned(v.attempt),unsigned(v.phase),(unsigned long)v.mask,
    standbyVetoCode(v.mask),unsigned(v.owned),unsigned(v.configured),unsigned(v.hw),unsigned(v.mt),unsigned(v.queued),
    (unsigned long)v.drops,unsigned(v.radio.irqValid),unsigned(v.radio.irq),(unsigned long)v.radio.irqAt);
  else if(standbyVetoPage==1)queueLog("[STANDBY VALUES] KIND=%s SEQ=%lu COMPLETE=%u FRAMES=%u A_READ=%u RAW_A=0x%02X MODE_A=%u CMD_A=%u B_READ=%u RAW_B=0x%02X MODE_B=%u CMD_B=%u MODE_EXPECT=2 SYNC_READ=%u SYNC=0x%04X SYNC_EXPECT=0x%04X ERR_READ=%u DEVERR=0x%04X ERR_EXPECT=0 DRIVER=%d IDLE_EXPECT=%d STATUS_AT=%lu\n",
    standbyPrintKind,(unsigned long)v.sequence,unsigned(e.complete),unsigned(e.frames),unsigned(e.frames>=1),unsigned(e.first.raw),
    unsigned(sfstatus::mode(e.first.raw)),unsigned(sfstatus::command(e.first.raw)),unsigned(e.frames>=4),unsigned(e.last.raw),
    unsigned(sfstatus::mode(e.last.raw)),unsigned(sfstatus::command(e.last.raw)),unsigned(e.frames>=2 && e.registerIO.error==sfstatus::OK),
    unsigned(e.sync),unsigned(e.expected),unsigned(e.frames>=3 && e.errorIO.error==sfstatus::OK),unsigned(e.errors),v.radio.driver,int(RF_IDLE),(unsigned long)v.radio.statusAt);
  else if(standbyVetoPage==2)logStandbyVetoIO(standbyPrintKind,v.sequence,"STATUS_A",e.frames>=1,e.first);
  else if(standbyVetoPage==3)logStandbyVetoIO(standbyPrintKind,v.sequence,"SYNC",e.frames>=2,e.registerIO);
  else if(standbyVetoPage==4)logStandbyVetoIO(standbyPrintKind,v.sequence,"ERRORS",e.frames>=3,e.errorIO);
  else if(standbyVetoPage==5)logStandbyVetoIO(standbyPrintKind,v.sequence,"STATUS_B",e.frames>=4,e.last);
  else queueLog("[STANDBY CHECKS] KIND=%s SEQ=%lu UNOWNED=%u INCOMPLETE=%u IO_A=%u IO_SYNC=%u IO_ERRORS=%u IO_B=%u RAW_A=%u RAW_B=%u MODE_A=%u MODE_B=%u SYNC=%u CMD_A=%u CMD_B=%u DEVERR=%u DRIVER=%u HW_TX=%u MESH_TX=%u\n",
    standbyPrintKind,(unsigned long)v.sequence,unsigned(bool(v.mask&V_UNOWNED)),unsigned(bool(v.mask&V_INCOMPLETE)),
    unsigned(bool(v.mask&V_IO_A)),unsigned(bool(v.mask&V_IO_SYNC)),unsigned(bool(v.mask&V_IO_ERRORS)),unsigned(bool(v.mask&V_IO_B)),
    unsigned(bool(v.mask&V_RAW_A)),unsigned(bool(v.mask&V_RAW_B)),unsigned(bool(v.mask&V_MODE_A)),unsigned(bool(v.mask&V_MODE_B)),
    unsigned(bool(v.mask&V_SYNC)),unsigned(bool(v.mask&V_CMD_A)),unsigned(bool(v.mask&V_CMD_B)),unsigned(bool(v.mask&V_ERRORS)),
    unsigned(bool(v.mask&V_DRIVER)),unsigned(bool(v.mask&V_HW_TX)),unsigned(bool(v.mask&V_MESH_TX)));
  standbyVetoPage=uint8_t((standbyVetoPage+1)%7);
}
static inline void observeRadioStatus(const RadioStatus_t& s) {
  observedRadio.statusValid=true;observedRadio.mode=uint8_t(s.Fields.ChipMode);
  observedRadio.command=uint8_t(s.Fields.CmdStatus);observedRadio.statusAt=millis();
}
#ifndef SAFE_FISHER_HOST_TEST
struct DockStatusIO {
  bool modeReadable()const {
    const RadioOperatingModes_t mode=SX126xGetOperatingMode();
    return mode!=MODE_SLEEP && mode!=MODE_RX_DC;
  }
  bool busy()const{return GpioRead(&SX126x.BUSY)!=0;}
  bool dio1()const{return GpioRead(&SX126x.DIO1)!=0;}
  uint32_t clockUs()const{return uint32_t(micros());}
  void pause(){delayMicroseconds(1);}
  void select(bool low){GpioWrite(&SX126x.Spi.Nss,low?0:1);}
  uint8_t transfer(uint8_t value){return SpiInOut(&SX126x.Spi,value);}
};
#endif
static inline bool readDockEvidence() {
  static_assert(sizeof(RadioStatus_t)==1,"SDK status must be one byte");
#ifdef SAFE_FISHER_HOST_TEST
  FakeDockStatusIO io;
#else
  DockStatusIO io;
#endif
  observedRadio.evidence=sfstatus::probe(io,LORA_MAC_PRIVATE_SYNCWORD);
  const sfstatus::Evidence& e=observedRadio.evidence;
  observedRadio.transport=e.frames==1?e.first:e.frames==2?e.registerIO:e.frames==3?e.errorIO:e.last;
  observedRadio.statusValid=e.complete;
  RadioStatus_t status={};status.Value=e.complete?e.last.raw:e.first.raw;observeRadioStatus(status);
  observedRadio.statusValid=e.complete;
  observedRadio.driver=Radio.GetStatus();
  const bool tx=hwTransmitting || mesh.transmitting;
  observedRadio.standbyVerified=sfstatus::sleepState(e) && observedRadio.driver==RF_IDLE && !tx;
  observedRadio.rxVerified=sfstatus::receiveState(e) && observedRadio.driver==RF_RX_RUNNING && !tx;
  return e.complete;
}
// Semtech Rev2.2 13.3.6: a startup-only TCXO XOSC flag may be acknowledged
// AFTER SDK TCXO/calibration/config, never as a Sleep-time error exception.
struct TcxoStartupRecord {
  uint16_t initial,beforeClear,afterClear,afterClock,preRx,runtime;
  uint8_t clearCount,initCalls;
  bool firstInit,initialOK,failed,rxChecked,txChecked,complete;
  const char* reason;
  TcxoStartupRecord():initial(0xFFFF),beforeClear(0xFFFF),afterClear(0xFFFF),afterClock(0xFFFF),preRx(0xFFFF),runtime(0),
    clearCount(0),initCalls(0),firstInit(false),initialOK(false),failed(false),rxChecked(false),txChecked(false),complete(false),reason("NOT_STARTED"){}
};
static TcxoStartupRecord tcxoStartup;
static bool tcxoSummaryLogged=false;
static uint32_t tcxoSummaryAt=0;
static inline bool tcxoEvidenceOK(uint8_t wanted,bool configured) {
  const sfstatus::Evidence& e=observedRadio.evidence;
  return e.complete && sfstatus::sane(e.first.raw) && sfstatus::sane(e.last.raw) &&
    sfstatus::mode(e.first.raw)==wanted && sfstatus::mode(e.last.raw)==wanted &&
    !sfstatus::commandError(e.first.raw) && !sfstatus::commandError(e.last.raw) &&
    (!configured || e.sync==e.expected) && observedRadio.driver==RF_IDLE && !hwTransmitting && !mesh.transmitting;
}
static inline void tcxoLogSample(const char* step) {
  const sfstatus::Evidence& e=observedRadio.evidence;
  queueLog("[TCXO CHECK] STEP=%s IO=%s COMPLETE=%u FRAMES=%u RAW_A=0x%02X RAW_B=0x%02X MODE_A=%u MODE_B=%u ERR_VALID=%u ERR_MSB=0x%02X ERR_LSB=0x%02X DEVERR=0x%04X DRIVER=%d CLEAR_N=%u\n",
    step,sfstatus::name(observedRadio.transport.error),unsigned(e.complete),unsigned(e.frames),unsigned(e.first.raw),unsigned(e.last.raw),
    unsigned(sfstatus::mode(e.first.raw)),unsigned(sfstatus::mode(e.last.raw)),unsigned(e.frames>=3 && e.errorIO.error==sfstatus::OK),
    unsigned(e.errors>>8),unsigned(e.errors&0xFF),unsigned(e.errors),observedRadio.driver,unsigned(tcxoStartup.clearCount));
}
static inline void tcxoAfterRadioInit(int result) {
#if FULL_AUTO_PROTOTYPE
  if(tcxoStartup.initCalls<255)++tcxoStartup.initCalls;
  tcxoStartup.firstInit=tcxoStartup.initCalls==1;
  if(result!=0){tcxoStartup.failed=true;coldConfigOK=false;tcxoStartup.reason="RADIO_INIT_FAILED";return;}
  readDockEvidence();tcxoLogSample("AFTER_RADIO_INIT_TC_CAL");
  const uint16_t initialErrors=observedRadio.evidence.errors;
  if(tcxoStartup.firstInit)tcxoStartup.initial=initialErrors;
  tcxoStartup.initialOK=tcxoEvidenceOK(2,false);
  if(!tcxoStartup.initialOK){tcxoStartup.failed=true;tcxoStartup.reason="INIT_EVIDENCE_UNPROVEN";}
  else if(initialErrors && initialErrors!=0x0020){tcxoStartup.failed=true;tcxoStartup.reason="INIT_OTHER_OR_MIXED_ERRORS";}
#else
  (void)result;
#endif
}
static inline int tcxoFinishConfiguration(int result) {
#if FULL_AUTO_PROTOTYPE
  if(result!=0)return result;
  readDockEvidence();tcxoLogSample("AFTER_RF_CONFIG");
  tcxoStartup.beforeClear=observedRadio.evidence.errors;
  if(!tcxoEvidenceOK(2,true)){tcxoStartup.failed=true;tcxoStartup.reason="CONFIG_EVIDENCE_UNPROVEN";}
  else if(tcxoStartup.beforeClear) {
    if(!tcxoStartup.failed && tcxoStartup.firstInit && tcxoStartup.initialOK &&
       tcxoStartup.initial==0x0020 && tcxoStartup.beforeClear==0x0020 && !tcxoStartup.clearCount && SX126xGetIrqStatus()==0) {
      // A fresh SDK Radio.Init reset has completed; RX/TX have not been armed.
      // Preserve BOTH masks above. Clear-all is allowed only for sole0x0020.
      ++tcxoStartup.clearCount;
      SX126xClearDeviceErrors();
      readDockEvidence();tcxoLogSample("AFTER_STARTUP_CLEAR");
      tcxoStartup.afterClear=observedRadio.evidence.errors;
      if(!tcxoEvidenceOK(2,true) || tcxoStartup.afterClear){tcxoStartup.failed=true;tcxoStartup.reason="CLEAR_NOT_VERIFIED";}
    } else {tcxoStartup.failed=true;tcxoStartup.reason="NOT_STARTUP_ONLY_XOSC_NO_CLEAR";}
  } // No error: no clear; AFTER_CLEAR remains0xFFFF (not sampled).
  if(!tcxoStartup.failed) {
    // Exercise the already configured TCXO using public SDK mode APIs. No
    // TCXO voltage/delay, calibration recipe, power or FEM setting is changed.
    SX126xSetStandby(STDBY_XOSC);
    readDockEvidence();tcxoLogSample("AFTER_XOSC_EXERCISE");
    tcxoStartup.afterClock=observedRadio.evidence.errors;
    const bool clockOK=tcxoEvidenceOK(3,true) && !tcxoStartup.afterClock;
    Radio.Standby(); // Restore RC before the existing RX/close path.
    readDockEvidence();tcxoLogSample("PRE_RX_STDBY_RC");
    tcxoStartup.preRx=observedRadio.evidence.errors;
    if(!clockOK || !tcxoEvidenceOK(2,true) || tcxoStartup.preRx){tcxoStartup.failed=true;tcxoStartup.reason="TCXO_RECHECK_FAILED_NO_RECLEAR";}
  }
  tcxoStartup.complete=true;
  if(tcxoStartup.failed){coldConfigOK=false;queueLog("[TCXO INIT FAILED] REASON=%s SLEEP_LOCKED=1 NO_RECLEAR=1\n",tcxoStartup.reason);return -210;}
  tcxoStartup.reason="STARTUP_VALIDATED";
#endif
  return result;
}
static inline void tcxoRuntimeCheck(const char* step) {
#if FULL_AUTO_PROTOTYPE
  readDockEvidence();tcxoLogSample(step);
  const sfstatus::Evidence& e=observedRadio.evidence;
  if(e.frames>=3 && e.errorIO.error==sfstatus::OK && e.errors) {
    tcxoStartup.runtime|=e.errors;
    queueLog("[TCXO RUNTIME ERROR] STEP=%s DEVERR=0x%04X NO_CLEAR=1 EXISTING_SLEEP_VETO_RETAINED=1\n",step,unsigned(e.errors));
  }
#else
  (void)step;
#endif
}
static inline void tcxoAfterRxStart() {
#if FULL_AUTO_PROTOTYPE
  if(tcxoStartup.rxChecked)return;
  tcxoStartup.rxChecked=true;tcxoRuntimeCheck("AFTER_FIRST_RX_START");
#endif
}
static inline void tcxoAfterTx(bool ok) {
#if FULL_AUTO_PROTOTYPE
  if(tcxoStartup.txChecked)return;
  tcxoStartup.txChecked=true;
  tcxoRuntimeCheck(ok?"AFTER_FIRST_TX_DONE_RX":"AFTER_FIRST_TX_FAILURE_RX");
#else
  (void)ok;
#endif
}
static inline bool dockDioHigh() {
#ifdef SAFE_FISHER_HOST_TEST
  FakeDockStatusIO io;
#else
  DockStatusIO io;
#endif
  return io.dio1();
}
static inline void recordCloseNote(const char* why) {
  snprintf(lastCloseNote,sizeof(lastCloseNote),"%s",why);lastCloseAt=millis();
  if(!firstFaultCaptured && (strstr(why,"BLOCKED") || strstr(why,"FAILED"))) {
    firstFaultCaptured=true;snprintf(firstCloseFault,sizeof(firstCloseFault),"%s",why);
    firstCloseAt=lastCloseAt;firstFaultRadio=observedRadio;
    firstRxQueue=uint8_t((rxHead+RX_RING_SIZE-rxTail)%RX_RING_SIZE);
    firstRxOverflow=rxOverflow;firstTxPending=hwTransmitting || mesh.transmitting;
  }
}
static inline void logRadioCloseFault() {
  queueLog("[DOCK RADIO] FIRST=%s FIRST_AT=%lu LAST=%s LAST_AT=%lu RESUME=%s SNAPSHOT=CACHED FIFO=NOT_READ\n",
    firstCloseFault,(unsigned long)firstCloseAt,lastCloseNote,(unsigned long)lastCloseAt,lastResumeResult);
  queueLog("[DOCK RADIO SNAP] STATUS_VALID=%u MODE=%u CMD=%u STATUS_AT=%lu IRQ_VALID=%u IRQ=0x%04X IRQ_AT=%lu Q=%u TX=%u RXDROP=%lu RAW=0x%02X IO=%s BUSY_PRE=%u BUSY_POST=%u DIO_PRE=%u DIO_POST=%u WAIT_US=%lu\n",
    unsigned(firstFaultRadio.statusValid),unsigned(firstFaultRadio.mode),unsigned(firstFaultRadio.command),
    (unsigned long)firstFaultRadio.statusAt,unsigned(firstFaultRadio.irqValid),unsigned(firstFaultRadio.irq),
    (unsigned long)firstFaultRadio.irqAt,unsigned(firstRxQueue),unsigned(firstTxPending),(unsigned long)firstRxOverflow,
    unsigned(firstFaultRadio.transport.raw),sfstatus::name(firstFaultRadio.transport.error),
    unsigned(firstFaultRadio.transport.busyBefore),unsigned(firstFaultRadio.transport.busyAfter),
    unsigned(firstFaultRadio.transport.dioBefore),unsigned(firstFaultRadio.transport.dioAfter),(unsigned long)firstFaultRadio.transport.elapsedUs);
  if(haveLive)queueLog("[DOCK RADIO LIVE] AT=%lu AGE_MS=%lu RAW_A=0x%02X RAW_B=0x%02X SYNC=0x%04X DEVERR=0x%04X DRIVER=%d STOP_PROOF=%u RX_PROOF=%u IRQ=0x%04X Q=%u IO=%s WHY=%s\n",
    (unsigned long)liveAt,(unsigned long)(millis()-liveAt),unsigned(liveRadio.evidence.first.raw),unsigned(liveRadio.evidence.last.raw),
    unsigned(liveRadio.evidence.sync),unsigned(liveRadio.evidence.errors),liveRadio.driver,
    unsigned(liveRadio.standbyVerified),unsigned(liveRadio.rxVerified),unsigned(liveIrq),unsigned(liveQueue),
    sfstatus::name(liveRadio.transport.error),sfstatus::issue(liveRadio.evidence,2));
}
// RTC mux is owned only during the close transaction; no new proof GPIOs.
static uint8_t rtcHallMask=0;
static int wakeCause=0;
static uint64_t wakePins=0;
// Retained only across Deep Sleep, not a replacement for NVS persistent intent.
// Three EXT1 returns without a debounced LOW indicate a possible wake storm.
RTC_DATA_ATTR static uint8_t unclassifiedExt1Wakes=0;
static bool wakeLoopBlocked=false;
static inline bool twoHallBenchEnabled(){return SF_TWO_HALL_POLICY && SF_TWO_HALL_BENCH_SLEEP && SF_TWO_HALL_ACK_UNDETECTABLE_FAULTS;}
static inline bool sleepAuthorized(){return SF_TWO_HALL_POLICY ? (twoHallBenchEnabled() && !wakeLoopBlocked) : bool(SF_TEST_SLEEP_VERIFIED && SF_TEST_RADIO_CLOSE_VERIFIED && SF_TEST_WAKE_VERIFIED);}
static inline int hallRead(int pin) {
  const uint8_t bit=pin==4?1:2;
  return (rtcHallMask & bit)?int(rtc_gpio_get_level(gpio_num_t(pin))):digitalRead(pin);
}
static inline void logWakeCause() {
#if FULL_AUTO_PROTOTYPE
  Serial.println("[DOCK STATUS BUILD] MODE_EVIDENCE_V2=1 GETSTATUS_2BYTE=1 SYNC_READBACK=1 DEVICE_ERRORS=1");
  Serial.println("[DOCK DIAG BUILD] STANDBY_VETO_DIAG_V1=1 CACHED_LOG_SPI=0 STANDBY_POLICY_UNCHANGED=1");
  Serial.println("[TCXO BUILD] STARTUP_XOSC_LIFECYCLE_V1=1 STARTUP_ONLY_CLEAR=1 SLEEP_VETO_UNCHANGED=1");
  Serial.println("[PROFILE] FULL_AUTO_PROTOTYPE; LAB_ONLY; HARDWARE_NOT_VERIFIED");
  Serial.println("[WARNING] TWO_HALL_HIGH_FAULT_UNDETECTABLE; HALL_POWER_HEALTH=UNAVAILABLE");
#endif
  wakeCause=int(esp_sleep_get_wakeup_cause());wakePins=esp_sleep_get_ext1_wakeup_status();
#if SF_TWO_HALL_POLICY
  if(wakeCause==int(ESP_SLEEP_WAKEUP_EXT1)) {
    if(unclassifiedExt1Wakes<3)++unclassifiedExt1Wakes;
  } else unclassifiedExt1Wakes=0;
  wakeLoopBlocked=unclassifiedExt1Wakes>=3;
#endif
  Serial.printf("[TWO_HALL_BOOT] WAKE_CAUSE=%d EXT1_MASK=%016llX BENCH_SLEEP=%u DEPLOYMENT=BLOCKED\n",wakeCause,(unsigned long long)wakePins,unsigned(twoHallBenchEnabled()));
  if(wakeLoopBlocked)Serial.println("[TWO_HALL_BOOT] WAKE_STORM_SLEEP_LOCKED; sustained undock required");
}

#if SF_TEST_LED_VERIFIED
static esp_timer_handle_t timer=nullptr;
static portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
static bool demand=false,steady=false;
static uint32_t blinkAt=0;
static int lastLevel=-1;
#if SF_DOCK_SLEEP_PATH
static bool coldSampling=false,coldUncertain=false;
static uint8_t coldSignature=0;
static uint32_t coldSampleAt=0;
static uint8_t coldSignatureNow() {
  const uint8_t hall=uint8_t((hallRead(4)==SF_TEST_HALL1_MAGNET_LEVEL?1:0) |
    (hallRead(6)==SF_TEST_HALL2_MAGNET_LEVEL?2:0));
#if SF_TWO_HALL_POLICY
  return hall;
#else
  return uint8_t(hall | (digitalRead(SF_TEST_DOCK_AUTH_PIN)==SF_TEST_DOCK_AUTH_LEVEL?4:0) |
    (digitalRead(SF_TEST_HALL_POWER_PIN)==SF_TEST_HALL_POWER_LEVEL?8:0));
#endif
}
#endif
static inline void ledWrite(bool on) {
  const int level=on?SF_TEST_LED_ON_LEVEL:!SF_TEST_LED_ON_LEVEL;
  if(level!=lastLevel){gpio_set_level(gpio_num_t(SF_TEST_LED_PIN),level);lastLevel=level;}
}
static inline void tick(void*) {
  portENTER_CRITICAL(&mux);
#if SF_DOCK_SLEEP_PATH
  // Observe only during blocking cold initialization. Do not mutate Manager,
  // NVS, radio or KPI from this task. Reuse the existing 50ms LED timer.
  if(coldSampling) {
    const uint32_t now=millis();
    if(coldSignatureNow()!=coldSignature || uint32_t(now-coldSampleAt)>100UL)coldUncertain=true;
    coldSampleAt=now;
  }
#endif
  ledWrite(demand && (steady || uint32_t(millis()-blinkAt)%1000UL<500UL));
  portEXIT_CRITICAL(&mux);
}
#endif
static inline bool coldMonitorReady() {
#if SF_DOCK_SLEEP_PATH
  return timer!=nullptr && !steady;
#else
  return false;
#endif
}
static inline void startColdSampling() {
#if SF_DOCK_SLEEP_PATH
  portENTER_CRITICAL(&mux);
  coldSignature=coldSignatureNow();coldSampleAt=millis();coldUncertain=false;coldSampling=true;
  portEXIT_CRITICAL(&mux);
#endif
}
static inline bool finishColdSampling() {
#if SF_DOCK_SLEEP_PATH
  portENTER_CRITICAL(&mux);
  const bool ok=!coldUncertain && coldSignatureNow()==coldSignature &&
    uint32_t(millis()-coldSampleAt)<=100UL;
  coldSampling=false;
  portEXIT_CRITICAL(&mux);
  return ok;
#else
  return false;
#endif
}
static inline void projectLed() {
#if SF_TEST_LED_VERIFIED
  portENTER_CRITICAL(&mux);
  if(manager.active && !demand) blinkAt=millis();
  demand=manager.active;
  portEXIT_CRITICAL(&mux);
  tick(nullptr);
#endif
}
static inline bool proofLevel(int pin,int level){return pin>=0 && digitalRead(pin)==level;}
static inline bool digitalInput(int pin,bool pullup=false) {
  bool ok=true;
  if(pin<=21){rtc_gpio_hold_dis(gpio_num_t(pin));ok=rtc_gpio_deinit(gpio_num_t(pin))==ESP_OK;}
  pinMode(pin,pullup?INPUT_PULLUP:INPUT);return ok;
}
static inline bool dockInputsNow() {
#if SF_TWO_HALL_POLICY
  // BENCH ONLY: two readings are not independent electrical proof.
  // SAFE profile never authorizes local end or suppresses SOS on this evidence.
  return sleepAuthorized() && hallRead(4)==SF_TEST_HALL1_MAGNET_LEVEL && hallRead(6)==SF_TEST_HALL2_MAGNET_LEVEL;
#elif SF_TEST_HALL_VERIFIED && SF_TEST_DOCK_AUTH_VERIFIED && SF_TEST_HALL_POWER_VERIFIED
  return hallRead(4)==SF_TEST_HALL1_MAGNET_LEVEL && hallRead(6)==SF_TEST_HALL2_MAGNET_LEVEL &&
    proofLevel(SF_TEST_DOCK_AUTH_PIN,SF_TEST_DOCK_AUTH_LEVEL) &&
    proofLevel(SF_TEST_HALL_POWER_PIN,SF_TEST_HALL_POWER_LEVEL);
#else
  return false;
#endif
}
static inline void sample() {
#if SF_TEST_HALL_VERIFIED
#if SF_TWO_HALL_POLICY
  const bool supplyOK=true; // UNKNOWN electrically; no Hall power-health measurement exists.
#else
  const bool supplyOK=!SF_TEST_HALL_POWER_VERIFIED || proofLevel(SF_TEST_HALL_POWER_PIN,SF_TEST_HALL_POWER_LEVEL);
#endif
  // Capture the actual pair used by Manager; close proof is still re-read by
  // the existing guard. A brief disagreement is visible rather than hidden.
  sampledD4=hallRead(4);sampledD6=hallRead(6);
  sampledValid=supplyOK && inputSetupOK;sampledProof=dockInputsNow();
  manager.update(sampledD4==SF_TEST_HALL1_MAGNET_LEVEL,
                 sampledD6==SF_TEST_HALL2_MAGNET_LEVEL,sampledValid,sampledProof,millis());
#if SF_TWO_HALL_POLICY
  if(inputSetupOK && (manager.hallState==sfdock::SOS_ACTIVE || manager.hallState==sfdock::SENSOR_MISMATCH)) {
    unclassifiedExt1Wakes=0;wakeLoopBlocked=false;
  }
#endif
#endif
}
static inline const char* nvsReadKind() {
  if(nvsOpenError==ESP_ERR_NVS_NOT_FOUND)return "NAMESPACE_MISSING";
  if(nvsOpenError!=ESP_OK)return "OPEN_ERROR";
  if(!nvsGetCalled)return "NOT_READ";
  if(nvsGetError==ESP_ERR_NVS_NOT_FOUND)return "KEY_MISSING";
  if(nvsGetError==ESP_ERR_NVS_TYPE_MISMATCH)return "TYPE_MISMATCH";
  if(nvsGetError!=ESP_OK)return "GET_ERROR";
  if(nvsReadValue>1)return "INVALID_VALUE";
  return nvsReadValue?"ACTIVE":"INACTIVE_LEGACY";
}
static inline void logNvsRead() {
  queueLog("[DOCK NVS] NS=sf-dock-v1 KEY=active READ_AT=%lu OPEN_ERR=0x%X OPEN_NAME=%s GET_CALLED=%u GET_ERR=0x%X GET_NAME=%s VALUE=%u CLASS=%s\n",
    (unsigned long)nvsReadAt,unsigned(nvsOpenError),esp_err_to_name(nvsOpenError),
    unsigned(nvsGetCalled),unsigned(nvsGetError),nvsGetCalled?esp_err_to_name(nvsGetError):"NOT_CALLED",
    unsigned(nvsReadValue),nvsReadKind());
  nvsLogAt=millis();nvsLogged=true;
}
static inline void loadIntent() {
  nvs_handle_t handle=0;uint8_t value=0xFF;
  nvsReadAt=millis();nvsGetCalled=false;nvsGetError=ESP_OK;
  nvsOpenError=nvs_open("sf-dock-v1",NVS_READONLY,&handle);
  esp_err_t e=nvsOpenError;
  if(e==ESP_OK){nvsGetCalled=true;e=nvs_get_u8(handle,"active",&value);nvsGetError=e;nvs_close(handle);}
  nvsReadValue=value;
  // Missing/read-error/corrupt is UNKNOWN. Never auto-provision or erase.
  manager.begin(e==ESP_OK && value<=1,e==ESP_OK && value==1);
  logNvsRead();
}
static inline void intentBeforeRadio() {
#if SF_TEST_HALL_VERIFIED
  if(!manager.storageOK || manager.durable) return;
  nvs_handle_t handle=0;esp_err_t e=nvs_open("sf-dock-v1",NVS_READWRITE,&handle);
  uint8_t check=0xFF;
  if(e==ESP_OK){
    e=nvs_set_u8(handle,"active",1);
    if(e==ESP_OK)e=nvs_commit(handle);
    if(e==ESP_OK)e=nvs_get_u8(handle,"active",&check);
    nvs_close(handle);
  }
  if(e!=ESP_OK || check!=1){manager.storageFailed();queueLog("[DOCK] NVS_WRITE_FAILED_NO_SLEEP\n");}
  else manager.durable=true;
#endif
}
static inline void begin() {
  manager.begin(false,false); // Electrical gate OFF retains baseline auto-ALERT.
#if SF_TEST_HALL_VERIFIED
  inputSetupOK=digitalInput(4,SF_TEST_HALL_USE_PULLUP!=0);
  inputSetupOK=digitalInput(6,SF_TEST_HALL_USE_PULLUP!=0) && inputSetupOK;
#if !SF_TWO_HALL_POLICY && SF_TEST_DOCK_AUTH_VERIFIED
  inputSetupOK=digitalInput(SF_TEST_DOCK_AUTH_PIN) && inputSetupOK;
#endif
#if !SF_TWO_HALL_POLICY && SF_TEST_HALL_POWER_VERIFIED
  inputSetupOK=digitalInput(SF_TEST_HALL_POWER_PIN) && inputSetupOK;
#endif
  loadIntent();sample();
  if(wakeLoopBlocked)manager.active=true;
#endif
#if SF_TEST_LED_VERIFIED
  gpio_hold_dis(gpio_num_t(SF_TEST_LED_PIN));
  gpio_set_level(gpio_num_t(SF_TEST_LED_PIN),!SF_TEST_LED_ON_LEVEL);
  lastLevel=!SF_TEST_LED_ON_LEVEL;
  gpio_set_direction(gpio_num_t(SF_TEST_LED_PIN),GPIO_MODE_OUTPUT);
  esp_timer_create_args_t args={};args.callback=tick;args.dispatch_method=ESP_TIMER_TASK;args.name="sf-sos";
  const esp_err_t made=esp_timer_create(&args,&timer);
  const esp_err_t started=made==ESP_OK?esp_timer_start_periodic(timer,50000):made;
  if(started!=ESP_OK){if(made==ESP_OK)esp_timer_delete(timer);timer=nullptr;steady=true;}
#endif
  projectLed();
}
static inline void service() {
  sample();projectLed();
#if SF_TEST_HALL_VERIFIED
  if(!logged || uint32_t(millis()-logAt)>=1000UL) {
    logged=true;logAt=millis();
    const sfdock::Manager::Sampling& s=manager.sampling;
    queueLog("[HALL SAMPLE] T=%lu D4=%d D6=%d VALID=%u PROOF=%u CAP=%u WAKE_LOCK=%u DT=%lu MAX_DT=%lu HIGH_MS=%lu VERIFY_MS=%lu LAST_RESET=0x%X RESET_AT=%lu RESET_DT=%lu GAP_N=%lu SIG_N=%lu PROOF_N=%lu INVALID_N=%lu\n",
      (unsigned long)s.lastAt,sampledD4,sampledD6,unsigned(sampledValid),unsigned(sampledProof),
      unsigned(sleepAuthorized()),unsigned(wakeLoopBlocked),(unsigned long)s.gapMs,
      (unsigned long)s.maxGapMs,(unsigned long)s.highMs,(unsigned long)s.verifyMs,
      unsigned(s.lastReset),(unsigned long)s.lastResetAt,(unsigned long)s.lastResetGapMs,
      (unsigned long)s.gapResets,(unsigned long)s.signalResets,(unsigned long)s.proofResets,(unsigned long)s.invalidSamples);
    if(!nvsLogged || uint32_t(millis()-nvsLogAt)>=5000UL)logNvsRead();
#if FULL_AUTO_PROTOTYPE
    if(!tcxoSummaryLogged || uint32_t(millis()-tcxoSummaryAt)>=5000UL) {
      tcxoSummaryLogged=true;tcxoSummaryAt=millis();
      queueLog("[TCXO SUMMARY] INIT_N=%u INITIAL=0x%04X BEFORE_CLEAR=0x%04X AFTER_CLEAR=0x%04X XOSC_CHECK=0x%04X PRE_RX=0x%04X RUNTIME=0x%04X CLEAR_N=%u COMPLETE=%u FAILED=%u REASON=%s\n",
        unsigned(tcxoStartup.initCalls),unsigned(tcxoStartup.initial),unsigned(tcxoStartup.beforeClear),unsigned(tcxoStartup.afterClear),
        unsigned(tcxoStartup.afterClock),unsigned(tcxoStartup.preRx),unsigned(tcxoStartup.runtime),unsigned(tcxoStartup.clearCount),
        unsigned(tcxoStartup.complete),unsigned(tcxoStartup.failed),tcxoStartup.reason);
    }
#endif
    queueLog("[DOCK] STATE=%s SOS_ACTIVE=%u AUTH=%u NVS_OK=%u INTENT=%u PHASE=%u SLEEP_GATE=%u RADIO_RESET_N=%u COLD_QUIET=%u RF_CONFIG_OK=%u\n",
      sfdock::name(manager.state()),unsigned(manager.active),unsigned(manager.authorized),
      unsigned(manager.storageOK),unsigned(manager.durable),unsigned(manager.phase),unsigned(sleepAuthorized()),unsigned(manager.resetAttempts),unsigned(quietBoot),unsigned(coldConfigOK));
    // Memory-only observation, at most one line per5s. No radio/API queries.
    if(manager.phase==sfdock::Manager::RUN && manager.docked() &&
       (!runLogged || uint32_t(millis()-runLogAt)>=5000UL)) {
      runLogged=true;runLogAt=millis();
      queueLog("[DOCK RUN] MASK=0x%02X DOCK=%u NVS=%u INTENT=%u TRIED=%u ATTEMPT=%u/3 WAIT_MS=%lu TX=%u HW_TX=%u MESH_TX=%u STAGE=%u CAP=%u CALLS=%lu AGE_MS=%lu LAST=%s\n",
        unsigned(manager.runBlockers),unsigned(manager.docked()),unsigned(manager.storageOK),unsigned(manager.durable),
        unsigned(manager.triedClose()),unsigned(manager.closeAttemptCount()),(unsigned long)manager.retryWaitMs(millis()),
        unsigned(manager.lastTxPending),unsigned(hwTransmitting),unsigned(mesh.transmitting),unsigned(stageStarted),unsigned(manager.lastCapabilities),
        (unsigned long)manager.afterRxCalls,(unsigned long)(manager.afterRxCalls?uint32_t(millis()-manager.afterRxAt):UINT32_MAX),lastCloseNote);
    }
    queueLog("[TWO_HALL_STATUS] WAKE_CAUSE=%d EXT1_MASK=%016llX BENCH=%u DEPLOYMENT=BLOCKED INPUT_FAULT_DETECTION=UNAVAILABLE\n",wakeCause,(unsigned long long)wakePins,unsigned(twoHallBenchEnabled()));
    if(manager.phase==sfdock::Manager::RECOVERY_BLOCKED) {
      queueLog("[RADIO_RECOVERY_FAILED] SLEEP_LOCKED=1 INTENT_RETAINED=1 RF_DELIVERY=UNCONFIRMED RESET_N=%u RESET_MODEL=%u\n",
        unsigned(manager.resetAttempts),unsigned(SF_TEST_RADIO_RESET_MODEL));
      logRadioCloseFault();
    }
    if(!stageStarted && manager.docked() && sleepAuthorized() && !coldMonitorReady())
      queueLog("[DOCK] COLD_BOOT_BLOCKED_TIMER SLEEP_LOCKED=1\n");
    // One cached page per existing1Hz service slot, even after recovery to RUN.
    logStandbyVetoPage();
  }
#endif
}
struct CloseIO {
  bool txPending()const{return stageStarted && (hwTransmitting || mesh.transmitting);}
  bool docked()const{return dockInputsNow();}
  void guard(bool hold){dockRxQuiescing=hold;}
  void standby(){cutoffDrops=rxOverflow;if(stageStarted)Radio.Standby();}
  bool stopped()const {
    if(!stageStarted){captureStandbyVeto(false);return false;}
    if(!readDockEvidence()){captureStandbyVeto(true);return false;}
    // IRQ/queue classification remains in Manager; requiring IRQ=0 here would
    // prevent its approved partial-only cancellation and accepted RX drain.
    if(!observedRadio.standbyVerified)captureStandbyVeto(true);
    return observedRadio.standbyVerified;
  }
  bool running()const {
    if(!stageStarted || !coldConfigOK)return false;
    return readDockEvidence() && observedRadio.rxVerified;
  }
  bool recoveryReady()const {
    if(!stageStarted || txPending() || !queueEmpty() || irq())return false;
    if(!readDockEvidence() || observedRadio.driver==RF_TX_RUNNING)return false;
    const sfstatus::Evidence& e=observedRadio.evidence;
    // Safe RX attempt is not permission to sleep. Latched device/CMD errors
    // block Sleep, but must not by themselves prohibit a non-destructive RX
    // request when communication and idle physical mode are independently seen.
    return sfstatus::communicationState(e,2) || sfstatus::communicationState(e,5);
  }
  uint16_t irq()const{
    if(!stageStarted)return 0;
    const uint16_t bits=SX126xGetIrqStatus();
    observedRadio.irqValid=true;observedRadio.irq=bits;observedRadio.irqAt=millis();
    return bits;
  }
  uint16_t partialMask()const{return IRQ_PREAMBLE_DETECTED|IRQ_HEADER_VALID;}
  void clearPartial(uint16_t bits){if(stageStarted)SX126xClearIrqStatus(uint16_t(bits & partialMask()));}
  bool queueEmpty()const{return rxHead==rxTail;}
  bool rxLost()const{return rxOverflow!=cutoffDrops;}
  void note(const char* why){recordCloseNote(why);queueLog("[DOCK CLOSE] %s\n",why);}
  bool prepareWake() {
    if(!stageStarted || !stopped() || txPending() || !queueEmpty() || irq() || dockDioHigh())return false;
#if SF_DOCK_SLEEP_PATH
#if SF_TWO_HALL_POLICY
    if(!twoHallBenchEnabled())return false;
    if(esp_sleep_disable_ext1_wakeup_io(0)!=ESP_OK ||
       esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH,ESP_PD_OPTION_ON)!=ESP_OK)return false;
    const int pins[2]={4,6};
    for(uint8_t i=0;i<2;i++) {
      const gpio_num_t pin=gpio_num_t(pins[i]);
      if(rtc_gpio_init(pin)!=ESP_OK)return false;
      rtcHallMask|=uint8_t(1U<<i);
      if(rtc_gpio_set_direction(pin,RTC_GPIO_MODE_INPUT_ONLY)!=ESP_OK ||
         rtc_gpio_pullup_en(pin)!=ESP_OK || rtc_gpio_pulldown_dis(pin)!=ESP_OK)return false;
    }
    return esp_sleep_enable_ext1_wakeup_io((1ULL<<4)|(1ULL<<6),ESP_EXT1_WAKEUP_ANY_LOW)==ESP_OK;
#else
    const uint64_t mask=(1ULL<<4)|(1ULL<<6)|(1ULL<<SF_TEST_DOCK_AUTH_PIN)|(1ULL<<SF_TEST_HALL_POWER_PIN);
    return esp_sleep_disable_ext1_wakeup_io(0)==ESP_OK &&
      esp_sleep_enable_ext1_wakeup_io(mask,ESP_EXT1_WAKEUP_ANY_HIGH)==ESP_OK;
#endif
#else
    return false;
#endif
  }
  bool resumeRx() {
#if SF_TWO_HALL_POLICY
    if(rtcHallMask) {
      if(esp_sleep_disable_ext1_wakeup_io(0)!=ESP_OK){lastResumeResult="WAKE_DISABLE_FAILED";return false;}
      const int pins[2]={4,6};
      for(uint8_t i=0;i<2;i++)if(rtcHallMask & uint8_t(1U<<i)) {
        if(!digitalInput(pins[i],SF_TEST_HALL_USE_PULLUP!=0)){lastResumeResult="RTC_GPIO_RESTORE_FAILED";inputSetupOK=false;return false;}
        rtcHallMask &= uint8_t(~(1U<<i));
      }
    }
#endif
    // Same short-circuit order and API calls as the previous combined guard.
    if(!stageStarted){lastResumeResult="STAGE_NOT_OWNED";return false;}
    if(!coldConfigOK){lastResumeResult="RF_CONFIG_NOT_OK";return false;}
    if(!queueEmpty()){lastResumeResult="RX_QUEUE_NOT_EMPTY";return false;}
    if(irq()){lastResumeResult="IRQ_PENDING";return false;}
    if(txPending()){lastResumeResult="TX_PENDING";return false;}
    if(!recoveryReady()){lastResumeResult="RX_PREFLIGHT_UNVERIFIED";return false;}
    if(observedRadio.rxVerified){lastResumeResult="RX_ALREADY_OBSERVED";return true;}
    if(!sfstatus::communicationState(observedRadio.evidence,2)){lastResumeResult="IDLE_MODE_NOT_OBSERVED";return false;}
    if(irq() || !queueEmpty() || txPending()){lastResumeResult="RX_PREFLIGHT_CHANGED";return false;}
    // Public APIs only. No CLEAR_ALL, private ISR replay or manual FEM GPIO.
    Radio.Rx(0);
    const uint16_t events=IRQ_RX_DONE|IRQ_RX_TX_TIMEOUT|IRQ_HEADER_ERROR|IRQ_CRC_ERROR;
    SX126xSetDioIrqParams(events|partialMask(),events,IRQ_RADIO_NONE,IRQ_RADIO_NONE);
    const bool statusRead=readDockEvidence();
    if(!statusRead || !observedRadio.rxVerified) {
      // End this failed RX attempt without erasing any newly accepted payload.
      // Next loop's genuine worker still owns IRQ/callback/queue delivery.
      if(irq() || !queueEmpty()){lastResumeResult="RX_PENDING_WORK_NOT_DISCARDED";return false;}
      lastResumeResult="RX_STATUS_REJECTED";Radio.Standby();return false;
    }
    lastResumeResult="RX_VERIFIED";
    rxArmed=true;rxArmedAt=millis();rxBusySeen=false;rxRestartFlag=false;return true;
  }
  bool resetEnabled()const{return SF_TEST_RADIO_RESET_MODEL!=0;}
  bool resetReady()const {
    if(!resetEnabled() || !stageStarted || !dockRxQuiescing || txPending() ||
       txDoneFlag || txFailedFlag || !queueEmpty() || irq() || rxLost() ||
       !stopped() || Radio.GetStatus()!=RF_IDLE || TimerListHead!=nullptr ||
       digitalRead(RADIO_BUSY)!=LOW || digitalRead(RADIO_DIO_1)!=LOW)return false;
    uint8_t length=0,offset=0;SX126xGetRxBufferStatus(&length,&offset);
    // Even stale FIFO bytes are refused: no proof here that they were consumed.
    // Never reset away a completed ACK or an unclassified payload.
    return !length && !irq() && queueEmpty() && !txPending() && stopped() &&
      digitalRead(RADIO_BUSY)==LOW && digitalRead(RADIO_DIO_1)==LOW;
  }
  int resetRadio() {
    if(!resetReady())return -1;
    note("RADIO_RECOVERY_RESET_BEGIN_HOST_ONLY");
    platformWatchdogFeed();
    coldConfigOK=false;
    // Public Radio.Init performs SX126xInit/reset, TCXO, regulator and RF-switch
    // configuration. Do not call Mcu.begin, reseed mesh, alter KPI or FEM GPIO.
    if(configureRadio(true)!=0){note("RADIO_RECOVERY_FAILED_INIT");return 0;}
    uint8_t sync[2]={};SX126xReadRegisters(REG_LR_SYNCWORD,sync,2);
    if(!stopped() || irq() || !queueEmpty() || txPending() ||
       sync[0]!=uint8_t(LORA_MAC_PRIVATE_SYNCWORD>>8) ||
       sync[1]!=uint8_t(LORA_MAC_PRIVATE_SYNCWORD & 0xFF)) {
      note("RADIO_RECOVERY_FAILED_READBACK");return 0;
    }
    // resumeRx uses the driver FEM path and verifies RX status. No CLEAR_ALL.
    coldConfigOK=true;
    const bool restored=resumeRx();platformWatchdogFeed();
    return restored?1:0;
  }
  void localEnd() {
    serviceRescueKpi();
    const sf8::Key key={sf8::BUOY,sourceSession,activeSosId};const int i=mesh.find(key);
    const bool confirmed=activeSosCounted || (i>=0 && mesh.entries[i].motherConfirmed);
    note(!activeSosId?"DOCKED_IDLE_NO_NEW_SOS":confirmed?"LOCAL_END_E2E_CONFIRMED":"LOCAL_END_UNCONFIRMED");projectLed();
  }
  void sleep() {
    if(!stageStarted){manager.active=true;manager.phase=sfdock::Manager::RECOVERY_BLOCKED;note("RADIO_UNOWNED_SLEEP_BLOCKED");projectLed();return;}
#if SF_DOCK_SLEEP_PATH
    // Commit has already armed level-sensitive wake. No return-to-RUN after
    // Radio.Sleep; undock now causes an immediate new boot. Keep ACTIVE in NVS.
    if(stageStarted)Radio.Sleep();
    esp_deep_sleep_start();
#else
    manager.active=true;manager.phase=sfdock::Manager::RECOVERY_BLOCKED;
    note("TERMINAL_LOCKED");projectLed();
#endif
  }
};
static CloseIO closeIO;
static inline bool afterRx() {
  const bool capabilities=stageStarted && coldConfigOK && sleepAuthorized();
  const bool allowed=manager.afterRx(closeIO,capabilities,millis());
  // Controlled read-only live sampling AFTER genuine IRQ/queue processing.
  // First-fault snapshot is never overwritten by this diagnostic observation.
  if(manager.phase==sfdock::Manager::RECOVERY_BLOCKED && stageStarted && !closeIO.txPending() &&
     (!haveLive || uint32_t(millis()-liveAt)>=1000UL)) {
    readDockEvidence();liveIrq=closeIO.irq();liveRadio=observedRadio;liveAt=millis();
    liveQueue=uint8_t((rxHead+RX_RING_SIZE-rxTail)%RX_RING_SIZE);haveLive=true;
  }
  return allowed;
}
static inline bool coldDockStartAllowed() {
  // A valid legacy inactive record is not silently promoted to ACTIVE here.
  // Missing/unknown NVS and absent electrical proof can never start this path.
  return !stageStarted && !manager.active && manager.storageOK && manager.durable &&
    manager.phase==sfdock::Manager::RUN && manager.docked() && dockInputsNow() &&
    sleepAuthorized() && coldMonitorReady();
}
}
