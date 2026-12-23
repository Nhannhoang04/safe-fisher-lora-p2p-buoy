#include <stdarg.h>
#include <math.h>
#pragma once
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <vector>
#if defined(_MSC_VER)
#include <atomic>

// The firmware uses GCC/Clang atomic fence builtins. Map the two orders used
// by the host simulation so the same full-sketch tests can run under MSVC.
#define __ATOMIC_ACQUIRE 2
#define __ATOMIC_RELEASE 3
inline void __atomic_thread_fence(int order) {
  std::atomic_thread_fence(order == __ATOMIC_ACQUIRE
                               ? std::memory_order_acquire
                               : std::memory_order_release);
}
#endif
#define PI 3.14159265358979323846
#define OUTPUT 1
#define HIGH 1
#define LOW 0
#define WB_IO2 2
#define MODEM_LORA 1
#define HSPI 1
#define SERIAL_8N1 0
#define GPIO_NUM_2 2
#define GPIO_NUM_7 7
#define SAFE_FISHER_HOST_TEST 1
#define Vext 36
#define LED 35
#define SDA_OLED 17
#define SCL_OLED 18
#define RST_OLED 21
#define GEOMETRY_128_64 1
#define ArialMT_Plain_10 1
#define U8G2_R0 0
#define u8g2_font_6x12_tf 0
#define HELTEC_BOARD 1
#define SLOW_CLK_TPYE 1
#define RADIOLIB_ERR_NONE 0
#define RADIOLIB_IRQ_RX_DEFAULT_FLAGS 0x252
#define RADIOLIB_IRQ_PREAMBLE_DETECTED 2
#define RADIOLIB_IRQ_RX_DEFAULT_MASK 2
uint32_t simNow = 0;
int fakeResetReason=0;
uint32_t millis() { return simNow; }
std::function<void()> tickHook;
void pumpDockTimer();
void delay(unsigned long n) { for(unsigned long i=0;i<n;i++){simNow++; if(tickHook) tickHook();pumpDockTimer();} }
uint32_t micros(){return simNow*1000;}
using std::min; using std::max;
#define RADIOLIB_SX126X_IRQ_RX_DONE 2
#define IRQ_PREAMBLE_DETECTED 4
#define IRQ_HEADER_VALID 16
#define IRQ_RX_DONE 2
#define IRQ_RX_TX_TIMEOUT 512
#define IRQ_CRC_ERROR 64
#define IRQ_HEADER_ERROR 32
#define RADIO_BUSY 13
#define RADIO_DIO_1 14
#define RF_IDLE 0
#define RF_RX_RUNNING 1
#define RF_TX_RUNNING 2
#define REG_LR_SYNCWORD 0x0740
#define LORA_MAC_PRIVATE_SYNCWORD 0x1424
struct TimerEvent_t {};
TimerEvent_t *TimerListHead=nullptr;
#define INPUT 0
#define INPUT_PULLUP 2
#define LED_GREEN 1

void delayMicroseconds(unsigned n){simNow+=n/1000;}
void noInterrupts() {}
void interrupts() {}
int pinModes[64] = {};
int pinLevels[64] = {};
bool strictGpioWrites = false;
unsigned rejectedGpioWrites = 0;
void pinMode(int pin, int mode) {
  if (pin >= 0 && pin < 64)
    pinModes[pin] = mode;
}
void digitalWrite(int pin, int level) {
  if (strictGpioWrites && pin >= 0 && pin < 64 && pinModes[pin] != OUTPUT) {
    rejectedGpioWrites++;
    return;
  }
  if (pin >= 0 && pin < 64)
    pinLevels[pin] = level;
}
int digitalRead(int pin) { return pinLevels[pin]; }
using gpio_num_t = int;
void gpio_hold_dis(gpio_num_t) {}
void rtc_gpio_hold_dis(int) {}
void lora_rak4630_init() {}
uint32_t rng = 0x319781af;
uint32_t esp_random() {
  rng ^= rng << 13;
  rng ^= rng >> 17;
  rng ^= rng << 5;
  return rng;
}
void randomSeed(uint32_t s) { rng = s ? s : 1; }
long random(long n) { return n ? esp_random() % n : 0; }
std::function<void()> logHook;
struct Stream {
  template <class... A> void printf(A...) { if(logHook) logHook(); }
  template <class... A> void print(A...) { if(logHook) logHook(); }
  template <class... A> void println(A...) { if(logHook) logHook(); }
};
struct FakeSerial : Stream {
  std::string input;size_t inputAt=0;
  bool connected=true;int capacity=64;std::string output;
  unsigned txOnlyFlushes=0;
  unsigned long uartBaud=0;
  int uartRx=-1, uartTx=-1;
  void begin(unsigned long baud, int, int rx, int tx) {
    uartBaud=baud; uartRx=rx; uartTx=tx;
  }
  using Stream::print;
  size_t print(const char *text) { output += text; return strlen(text); }
  void flush(bool txOnly) { assert(txOnly); ++txOnlyFlushes; }
  explicit operator bool() const {return connected;}
  int availableForWrite(){return capacity;}
  size_t write(const uint8_t*p,size_t n){output.append(reinterpret_cast<const char*>(p),n);return n;}
  template <class... A> void begin(A...) {}
  int available() { return int(input.size()-inputAt); }
  int read() { return available()?uint8_t(input[inputAt++]):-1; }
} Serial, Serial1;
struct HardwareSerial : FakeSerial {
  HardwareSerial(int) {}
};
struct TinyGPSPlus {
  struct Location {
    bool valid = false;
    uint32_t at = 0;
    bool updated=false; bool isUpdated(){return updated;}
    double latitude = 16, longitude = 108;
    bool isValid() { return valid; }
    uint32_t age() { return simNow - at; }
    double lat() { updated=false; return latitude; }
    double lng() { return longitude; }
  } location;
  struct Hdop { bool isValid(){return true;} unsigned value(){return 95;} } hdop;
  struct Sat {
    unsigned n = 8;
    unsigned value() { return n; }
  } satellites;
  struct Date { bool isValid(){return true;} int year(){return 2026;} int month(){return 9;} int day(){return 20;} } date;
  struct Time { bool isValid(){return true;} int hour(){return 10;} int minute(){return 0;} int second(){return 0;} } time;
  void encode(int) {}
  unsigned long charsProcessed() const { return 0; }
  unsigned long passedChecksum() const { return 0; }
  unsigned long failedChecksum() const { return 0; }
};
struct SPIClass {
  SPIClass(int) {}
  void begin(int, int, int, int) {}
};
uint8_t wireEndTransmissionResult = 0;
struct FakeWireBus {
  void begin(int, int, uint32_t) {}
  void beginTransmission(uint8_t) {}
  uint8_t endTransmission() { return wireEndTransmissionResult; }
  void write(uint8_t) {}
} Wire;
struct Module {
  Module(int, int, int, int, SPIClass &) {}
};
std::function<void()> displayHook;
std::vector<std::string> oledText;
unsigned displayInitCount = 0;
bool displayInitResult = true;
unsigned displayBufferAccessCount = 0;
struct DummyDisplay {
  unsigned bufferAccessCount = 0;
  template <class... A> DummyDisplay(A...) {}
  void setBusClock(unsigned) {}
  void begin() {}
  bool init() { displayInitCount++; return displayInitResult; }
  void setContrast(unsigned) {}
  void clear() { displayBufferAccessCount++; bufferAccessCount++; }
  void clearBuffer() {}
  void sendBuffer() { if(displayHook) displayHook(); }
  void display() { displayBufferAccessCount++; bufferAccessCount++; if(displayHook) displayHook(); }
  template <class... A> void setFont(A...) {}
  void drawStr(int,int,const char*s){oledText.emplace_back(s);}
  void drawString(int,int,const char*s){displayBufferAccessCount++;bufferAccessCount++;oledText.emplace_back(s);}
};
using U8G2_SSD1306_128X64_NONAME_F_HW_I2C = DummyDisplay;
using SSD1306Wire = DummyDisplay;
struct MCU {
  void begin(int, int) {}
} Mcu;
struct RadioEvents_t {
  void (*TxDone)() = nullptr;
  void (*TxTimeout)() = nullptr;
  void (*RxDone)(uint8_t *, uint16_t, int16_t, int8_t) = nullptr;
  void (*RxError)() = nullptr;
  void (*RxTimeout)() = nullptr;
};
struct Endpoint;
struct Transmission {
  Endpoint *sender;
  uint32_t start, end;
  uint8_t sf, sync;
  std::vector<uint8_t> data;
  std::vector<Endpoint *> targets;
  bool done;
};
std::vector<Endpoint *> endpoints;
std::vector<Transmission> flights;
std::function<bool(int, int, uint8_t, const std::vector<uint8_t> &)> canReach;
// Host-only RF-model input. Default1 retains legacy regression timing.
unsigned hostAirMultiplier=1;
uint32_t calcAir(int bytes, int sf) {
  int den = 4 * (sf - (sf >= 11 ? 2 : 0));
  int n = 8 * bytes - 4 * sf + 44;
  int payload = 8 + std::max(0, (n + den - 1) / den) * 5;
  return ((4 * (8 + payload) + 17) * (1 << sf) * hostAirMultiplier + 499) / 500;
}
struct Endpoint {
  int id = -1;
  uint8_t sf = 7, sync = 0x12;
  enum Mode { SLEEP, RX, TX };
  Mode mode = SLEEP;
  uint32_t irq = 0, rxDeadline = 0;
  int result = 0;
  std::vector<uint8_t> received;
  std::vector<std::vector<uint8_t>> sent;
  void (*dio)() = nullptr;
  RadioEvents_t *callbacks = nullptr;
  int txCompleted = 0, rxCompleted = 0;
  bool pendingTx = false, pendingRx = false, pendingErr = false;
  uint32_t txStarted = 0, rxStarted = 0;
  Endpoint() { endpoints.push_back(this); }
  void stop() {
    mode = SLEEP;
    irq = 0;
    rxDeadline = 0;
  }
  void rx(uint32_t t = 0) {
    mode = RX;
    irq = 0;
    rxDeadline = t ? simNow + t : 0;
    rxStarted = simNow;
  }
  void send(uint8_t *b, size_t n) {
    mode = TX;
    irq = 0;
    txStarted = simNow;
    sent.emplace_back(b, b + n);
    Transmission f{this, simNow, simNow + calcAir(int(n), sf),
                   sf,   sync,   std::vector<uint8_t>(b, b + n),
                   {},   false};
    for (auto *e : endpoints)
      if (e != this && e->mode == RX && e->sf == sf && e->sync == sync &&
          (!canReach || canReach(id, e->id, sf, f.data))) {
        f.targets.push_back(e);
        e->irq |= 0x14;
      }
    flights.push_back(f);
  }
  void pump() {
    if (pendingTx) {
      pendingTx = false;
      if (callbacks && callbacks->TxDone)
        callbacks->TxDone();
    }
    if (pendingRx) {
      pendingRx = false;
      if (callbacks && callbacks->RxDone)
        callbacks->RxDone(received.data(), uint16_t(received.size()), -100, 5);
    }
    if (pendingErr) {
      pendingErr = false;
      if (callbacks && callbacks->RxError)
        callbacks->RxError();
    }
    if (mode == RX && rxDeadline && int32_t(simNow - rxDeadline) >= 0) {
      rxDeadline = 0;
      stop();
      if (callbacks && callbacks->RxTimeout)
        callbacks->RxTimeout();
    }
  }
};
void advanceMedium() {
  for (auto &f : flights)
    if (!f.done && simNow >= f.end) {
      f.done = true;
      auto *s = f.sender;
      if (s->mode != Endpoint::TX || s->txStarted != f.start)
        continue;
      s->mode = Endpoint::SLEEP;
      s->irq = 1;
      s->txCompleted++;
      if (s->dio)
        s->dio();
      if (s->callbacks)
        s->pendingTx = true;
      for (auto *e : f.targets) {
        if (e->mode != Endpoint::RX || e->sf != f.sf || e->sync != f.sync ||
            e->rxStarted > f.start)
          continue;
        bool collision = false;
        for (auto &other : flights)
          if (&other != &f && other.sf == f.sf && other.sync == f.sync &&
              other.start < f.end && other.end > f.start &&
              (!canReach ||
               canReach(other.sender->id, e->id, f.sf, other.data)))
            collision = true;
        e->received = f.data;
        e->mode = Endpoint::SLEEP;
        e->irq = collision ? 0x40 : 2;
        e->result = collision ? -7 : 0;
        e->rxCompleted++;
        if (e->dio)
          e->dio();
        if (e->callbacks) {
          if (collision)
            e->pendingErr = true;
          else
            e->pendingRx = true;
        }
      }
    }
  // Retain only recent completed flights so collision detection stays bounded.
  flights.erase(std::remove_if(flights.begin(), flights.end(),
                               [](const Transmission &f) {
                                 return f.done && simNow - f.end > 10000;
                               }),
                flights.end());
}
struct FakeRadio : Endpoint {
  int forcedStatus=0;
  uint8_t statusCommand=2,statusTrailingCommand=2;
  bool actualSleeping=false,statusReadable=true;
  uint32_t statusBusyBeforeUs=0,statusBusyAfterUs=0;
  unsigned statusTransfers=0,statusSelects=0;
  int forcedRawStatus=-1,statusDioOverride=-1;
  std::function<void()> statusTransferHook;
  uint16_t evidenceSync=0x1424,evidenceErrors=0;
  int statusSecondMode=-1;
  unsigned statusFrames=0;
  unsigned clearDeviceErrorCalls=0,xoscExercises=0;
  bool clearDeviceErrorFails=false;
  bool startupXoscActive=false;
  uint16_t xoscExerciseErrors=0,clearReadbackErrors=0;
  std::function<void()> afterClearDeviceErrors,atPublicNetwork,atRxStart;
  int initError=0,rxFailures=0,resetFailures=0;
  uint8_t fifoBytes=0;
  unsigned initCalls=0,imageCalibrations=0;
  bool badReadback=false;
  std::function<void()> atInit;
  int Init(RadioEvents_t *c) {
    actualSleeping=false;
    ++initCalls;callbacks=c;
    if(atInit)atInit();
    if(initCalls>1 && resetFailures){--resetFailures;return -1;}
    if(initError)return initError;
    return 0;
  }
  int GetStatus()const{return mode==RX?RF_RX_RUNNING:mode==TX?RF_TX_RUNNING:RF_IDLE;}
  void SetChannel(int) {}
  void SetPublicNetwork(bool p) { sync = p ? 0x34 : 0x12;if(atPublicNetwork)atPublicNetwork(); }
  void Sleep() { actualSleeping=true;stop(); }
  void Standby(){actualSleeping=false;startupXoscActive=false;mode=SLEEP;rxDeadline=0;} // Silicon retains pending IRQ/FIFO.
  void SetTxConfig(int, int, int, int, uint8_t s, int, int, bool, bool, int,
                   int, bool, int) {
    sf = s;
  }
  template <class... A> void SetRxConfig(A...) {}
  void Send(uint8_t *b, int n) { send(b, n); }
  void Rx(uint32_t t) { if(rxFailures){--rxFailures;return;}rx(t);if(atRxStart)atRxStart(); }
  int Rssi(int){return -80;}
  void IrqProcess() { if(pendingTx || pendingRx || pendingErr)irq=0; pump(); }
  uint32_t Random() { return esp_random(); }
};
struct SX1262 : Endpoint {
  std::function<void()> txHook;
  int forcedRxError=0, forcedTxError=0;
  uint32_t txEnd=0;
  int transmit(uint8_t *b,size_t n){ mode=TX; sent.emplace_back(b,b+n); delay(calcAir(int(n),sf)); mode=SLEEP; irq=0; txEnd=simNow; if(txHook)txHook(); return forcedTxError;}
  SX1262(Module *) {}
  int begin(float, float, uint8_t s, int, uint8_t syncword, int, int) {
    sf = s;
    sync = syncword;
    return 0;
  }
  int setSyncWord(uint8_t s) {
    sync = s;
    return 0;
  }
  int setSpreadingFactor(uint8_t s) {
    sf = s;
    return 0;
  }
  void standby() { stop(); }
  int startTransmit(uint8_t *b, size_t n) {
    send(b, n);
    return 0;
  }
  int finishTransmit() {
    stop();
    return 0;
  }
  template <class... A> int startReceive(A...) {
    if(forcedRxError) return forcedRxError;
    rx();
    return 0;
  }
  int setCRC(int) { return 0; }
  int autoLDRO() { return 0; }
  void setDio1Action(void (*f)()) { dio = f; }
  uint32_t getIrqFlags() { return irq; }
  size_t getPacketLength() { return received.size(); }
  int readData(uint8_t *b, size_t n) {
    memcpy(b, received.data(), n);
    irq = 0;
    return result;
  }
  float getRSSI() { return -100; }
  float getSNR() { return 5; }
};
#define PACKET_TYPE_LORA 1
struct PacketStatus_t {
  int packetType;
  struct {
    struct {
      int16_t RssiPkt;
      int8_t SnrPkt;
    } LoRa;
  } Params;
};
void SX126xGetPacketStatus(PacketStatus_t *s) {
  s->packetType = PACKET_TYPE_LORA;
  s->Params.LoRa.RssiPkt = -100;
  s->Params.LoRa.SnrPkt = 5;
}

void SX126xSetDioIrqParams(uint16_t, uint16_t, uint16_t, uint16_t) {}

long random(long a,long b){return a+random(b-a); }
double radians(double d){return d*PI/180.0;}

#define IRQ_RADIO_ALL 65535
void SX126xClearIrqStatus(uint16_t) {}
#define IRQ_RADIO_NONE 0
#define RADIOLIB_SX126X_IRQ_TX_DONE 1
#define RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED 4
#define RADIOLIB_SX126X_IRQ_HEADER_VALID 16
#define RADIOLIB_IRQ_HEADER_VALID 4
#define u8g2_font_6x10_tf 1

// Dock adapter API models. These do NOT prove electrical/NVS/silicon behavior.
#define RTC_DATA_ATTR
union RadioStatus_t {
 uint8_t Value;
 struct {uint8_t Reserved:1,CmdStatus:3,ChipMode:3,CpuBusy:1;} Fields;
};
using esp_err_t=int;
using nvs_handle_t=int;
enum {ESP_OK=0,NVS_READONLY=1,NVS_READWRITE=2,ESP_TIMER_TASK=0,GPIO_MODE_OUTPUT=OUTPUT};
enum {ESP_ERR_NVS_NOT_INITIALIZED=0x1101,ESP_ERR_NVS_NOT_FOUND=0x1102,
      ESP_ERR_NVS_TYPE_MISMATCH=0x1103,ESP_ERR_NVS_INVALID_HANDLE=0x1107};
const char* esp_err_to_name(esp_err_t e){
 switch(e){case ESP_OK:return "ESP_OK";case ESP_ERR_NVS_NOT_INITIALIZED:return "ESP_ERR_NVS_NOT_INITIALIZED";
 case ESP_ERR_NVS_NOT_FOUND:return "ESP_ERR_NVS_NOT_FOUND";case ESP_ERR_NVS_TYPE_MISMATCH:return "ESP_ERR_NVS_TYPE_MISMATCH";
 case ESP_ERR_NVS_INVALID_HANDLE:return "ESP_ERR_NVS_INVALID_HANDLE";default:return "UNKNOWN ERROR";}
}
bool fakeNvsExists=true;
int fakeNvsOpenError=0;
bool fakeNvsKeyMissing=false;
uint8_t fakeNvsValue=1,fakeNvsPending=1;
int fakeNvsReadError=0,fakeNvsWriteError=0,fakeNvsCommitError=0;
unsigned fakeNvsReads=0,fakeNvsWrites=0,fakeNvsCommits=0;
esp_err_t nvs_open(const char*ns,int mode,nvs_handle_t*h){assert(!strcmp(ns,"sf-dock-v1"));if(fakeNvsOpenError)return fakeNvsOpenError;*h=1;return fakeNvsExists||mode==NVS_READWRITE?ESP_OK:ESP_ERR_NVS_NOT_FOUND;}
esp_err_t nvs_get_u8(nvs_handle_t,const char*key,uint8_t*v){assert(!strcmp(key,"active"));fakeNvsReads++;if(fakeNvsReadError)return fakeNvsReadError;if(!fakeNvsExists||fakeNvsKeyMissing)return ESP_ERR_NVS_NOT_FOUND;*v=fakeNvsValue;return ESP_OK;}
esp_err_t nvs_set_u8(nvs_handle_t,const char*key,uint8_t v){assert(!strcmp(key,"active") && v==1);fakeNvsWrites++;if(fakeNvsWriteError)return fakeNvsWriteError;fakeNvsPending=v;return ESP_OK;}
esp_err_t nvs_commit(nvs_handle_t){fakeNvsCommits++;if(fakeNvsCommitError)return fakeNvsCommitError;fakeNvsValue=fakeNvsPending;fakeNvsExists=true;return ESP_OK;}
void nvs_close(nvs_handle_t){}
int fakeRtcError=0;
int fakeRtcInitError=0,fakeRtcPullError=0,fakeRtcDomainError=0;
uint64_t fakeRtcInputs=0,fakeRtcPullups=0;
bool fakeRtcDomainOn=false;
enum {RTC_GPIO_MODE_INPUT_ONLY=1,ESP_PD_DOMAIN_RTC_PERIPH=1,ESP_PD_OPTION_ON=1};
esp_err_t rtc_gpio_init(gpio_num_t p){if(fakeRtcInitError)return fakeRtcInitError;fakeRtcInputs|=uint64_t(1)<<p;return ESP_OK;}
esp_err_t rtc_gpio_set_direction(gpio_num_t,int mode){assert(mode==RTC_GPIO_MODE_INPUT_ONLY);return fakeRtcInitError;}
esp_err_t rtc_gpio_pullup_en(gpio_num_t p){if(fakeRtcPullError)return fakeRtcPullError;fakeRtcPullups|=uint64_t(1)<<p;return ESP_OK;}
esp_err_t rtc_gpio_pulldown_dis(gpio_num_t){return fakeRtcPullError;}
uint32_t rtc_gpio_get_level(gpio_num_t p){return uint32_t(pinLevels[p]);}
esp_err_t rtc_gpio_deinit(gpio_num_t p){if(fakeRtcError)return fakeRtcError;fakeRtcInputs&=~(uint64_t(1)<<p);fakeRtcPullups&=~(uint64_t(1)<<p);return ESP_OK;}
esp_err_t esp_sleep_pd_config(int domain,int mode){assert(domain==ESP_PD_DOMAIN_RTC_PERIPH && mode==ESP_PD_OPTION_ON);if(fakeRtcDomainError)return fakeRtcDomainError;fakeRtcDomainOn=true;return ESP_OK;}
unsigned fakeGpioWrites[64]={};
void gpio_set_level(gpio_num_t p,int v){pinLevels[p]=v;fakeGpioWrites[p]++;}
void gpio_set_direction(gpio_num_t p,int){pinMode(p,OUTPUT);}
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(p) ((void)(p))
#define portEXIT_CRITICAL(p) ((void)(p))
struct esp_timer_create_args_t {void(*callback)(void*);void*arg;int dispatch_method;const char*name;};
struct FakeDockTimer {void(*callback)(void*)=nullptr;void*arg=nullptr;bool created=false,running=false;} fakeDockTimer;
using esp_timer_handle_t=FakeDockTimer*;
int fakeTimerCreateError=0,fakeTimerStartError=0;
unsigned fakeTimerDeletes=0;
uint32_t fakeDockTickAt=0;
void pumpDockTimer(){
 if(fakeDockTimer.running && fakeDockTimer.callback && uint32_t(simNow-fakeDockTickAt)>=50UL){
  fakeDockTickAt=simNow;fakeDockTimer.callback(fakeDockTimer.arg);
 }
}
esp_err_t esp_timer_create(const esp_timer_create_args_t*a,esp_timer_handle_t*t){if(fakeTimerCreateError)return fakeTimerCreateError;assert(!fakeDockTimer.created);fakeDockTimer.created=true;fakeDockTimer.callback=a->callback;fakeDockTimer.arg=a->arg;*t=&fakeDockTimer;return ESP_OK;}
esp_err_t esp_timer_start_periodic(esp_timer_handle_t t,uint64_t us){assert(us==50000);if(fakeTimerStartError)return fakeTimerStartError;t->running=true;fakeDockTickAt=simNow;return ESP_OK;}
esp_err_t esp_timer_delete(esp_timer_handle_t t){t->created=false;t->running=false;fakeTimerDeletes++;return ESP_OK;}
int fakeWakeError=0;
std::function<void()> fakeWakeHook,fakeSleepHook;
uint64_t fakeWakeMask=0;
bool fakeWakePending=false;
unsigned fakeSleepCount=0;
enum {ESP_EXT1_WAKEUP_ANY_HIGH=1,ESP_EXT1_WAKEUP_ANY_LOW=0,ESP_SLEEP_WAKEUP_UNDEFINED=0,ESP_SLEEP_WAKEUP_EXT1=3};
int fakeWakeMode=ESP_EXT1_WAKEUP_ANY_HIGH,fakeWakeCause=ESP_SLEEP_WAKEUP_UNDEFINED;
uint64_t fakeWakeCauseMask=0;
int esp_sleep_get_wakeup_cause(){return fakeWakeCause;}
uint64_t esp_sleep_get_ext1_wakeup_status(){return fakeWakeCauseMask;}
esp_err_t esp_sleep_disable_ext1_wakeup_io(uint64_t){fakeWakeMask=0;return fakeWakeError;}
esp_err_t esp_sleep_enable_ext1_wakeup_io(uint64_t mask,int mode){assert(mode==ESP_EXT1_WAKEUP_ANY_HIGH || mode==ESP_EXT1_WAKEUP_ANY_LOW);fakeWakeMode=mode;fakeWakeMask=mask;if(fakeWakeHook)fakeWakeHook();return fakeWakeError;}
struct FakeDeepSleep {};
// Volatile injection point avoids optimizing a template's post-call return as
// unreachable. Default models a non-returning MCU sleep boundary by throwing.
volatile bool fakeDeepSleepTaken=true;
void esp_deep_sleep_start(){
 fakeSleepCount++;if(fakeSleepHook)fakeSleepHook();
 fakeWakePending=false;
 for(unsigned p=0;p<64;p++)if((fakeWakeMask&(uint64_t(1)<<p)) && pinLevels[p]==(fakeWakeMode==ESP_EXT1_WAKEUP_ANY_LOW?LOW:HIGH))fakeWakePending=true;
 if(fakeDeepSleepTaken)throw FakeDeepSleep();
}
