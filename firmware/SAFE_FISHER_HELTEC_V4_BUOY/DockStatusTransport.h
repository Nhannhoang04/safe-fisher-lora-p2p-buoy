#pragma once
#include <stdint.h>
// Semtech SX1261/2 Rev2.2 table13-77: C0, NOP -> RFU, Status.
// Only this read transaction is implemented; no mode change/reset/IRQ clear.
namespace sfstatus {
enum Error { OK, SLEEP_MODE_BLOCKED, BUSY_BEFORE, BUSY_AFTER };
inline const char* name(Error e) {
  switch(e){case OK:return "OK";case SLEEP_MODE_BLOCKED:return "SLEEP_MODE_BLOCKED";
    case BUSY_BEFORE:return "BUSY_BEFORE";default:return "BUSY_AFTER";}
}
struct Result {
  Error error;
  uint8_t raw;
  bool busyBefore,busyAfter,dioBefore,dioAfter;
  uint32_t elapsedUs;
  Result():error(OK),raw(0),busyBefore(false),busyAfter(false),
    dioBefore(false),dioAfter(false),elapsedUs(0){}
};
template<class IO> bool ready(IO& io) {
  const uint32_t at=io.clockUs();
  // A second iteration bound also handles a non-advancing clock. Failure is
  // indeterminate status, never permission to close or a forced radio reset.
  for(unsigned n=0;io.busy();++n) {
    if(n>=2000U || uint32_t(io.clockUs()-at)>=2000UL)return false;
    io.pause();
  }
  return true;
}
template<class IO> Result read(IO& io) {
  Result r;const uint32_t at=io.clockUs();
  r.busyBefore=io.busy();r.dioBefore=io.dio1();
  if(!io.modeReadable())r.error=SLEEP_MODE_BLOCKED;
  else if(!ready(io))r.error=BUSY_BEFORE;
  else {
    io.select(true);
    (void)io.transfer(0xC0);
    r.raw=io.transfer(0x00); // Byte1 is status; do not read/discard it as dummy.
    io.select(false);
    if(!ready(io))r.error=BUSY_AFTER;
  }
  r.busyAfter=io.busy();r.dioAfter=io.dio1();
  r.elapsedUs=uint32_t(io.clockUs()-at);
  return r;
}
// Read-only evidence, never FIFO/payload or an IRQ/error-clear command.
template<class IO> Result data(IO& io,const uint8_t* header,unsigned count,uint8_t* bytes,unsigned size) {
  Result r;const uint32_t at=io.clockUs();r.busyBefore=io.busy();r.dioBefore=io.dio1();
  if(!io.modeReadable())r.error=SLEEP_MODE_BLOCKED;
  else if(!ready(io))r.error=BUSY_BEFORE;
  else {
    io.select(true);
    for(unsigned i=0;i<count;++i)r.raw=io.transfer(header[i]);
    for(unsigned i=0;i<size;++i)bytes[i]=io.transfer(0);
    io.select(false);
    if(!ready(io))r.error=BUSY_AFTER;
  }
  r.busyAfter=io.busy();r.dioAfter=io.dio1();r.elapsedUs=uint32_t(io.clockUs()-at);return r;
}
struct Evidence {
  Result first,last,registerIO,errorIO;
  uint16_t sync,errors,expected;
  bool complete;
  uint8_t frames;
  Evidence():sync(0),errors(0xFFFF),expected(0x1424),complete(false),frames(0){}
};
inline uint8_t mode(uint8_t raw){return uint8_t((raw>>4)&7);}
inline uint8_t command(uint8_t raw){return uint8_t((raw>>1)&7);}
inline bool sane(uint8_t raw){return raw!=0 && raw!=0xFF && !(raw&0x81);}
inline bool commandError(uint8_t raw){const uint8_t c=command(raw);return c>=3 && c<=5;}
inline bool communicationState(const Evidence& e,uint8_t wanted) {
  return e.complete && sane(e.first.raw) && sane(e.last.raw) &&
    mode(e.first.raw)==wanted && mode(e.last.raw)==wanted && e.sync==e.expected;
}
inline bool sleepState(const Evidence& e) {
  // CMD is not a generic SetStandby success code. No special whitelist for1.
  // Independent mode/readback/error evidence is required for EVERY CMD value.
  return communicationState(e,2) && !commandError(e.first.raw) &&
    !commandError(e.last.raw) && e.errors==0;
}
inline bool receiveState(const Evidence& e) {
  return communicationState(e,5) && !commandError(e.first.raw) && !commandError(e.last.raw);
}
inline const char* issue(const Evidence& e,uint8_t wanted) {
  if(!e.complete)return "INCOMPLETE_IO";
  if(!sane(e.first.raw)||!sane(e.last.raw))return "SPI_STATUS_INVALID";
  if(mode(e.first.raw)!=wanted||mode(e.last.raw)!=wanted)return "MODE_UNSTABLE_OR_WRONG";
  if(e.sync!=e.expected)return "SYNC_READBACK_MISMATCH";
  if(commandError(e.first.raw)||commandError(e.last.raw))return "COMMAND_ERROR";
  if(e.errors)return "DEVICE_ERRORS_LATCHED";
  return "MODE_AND_READBACK_VERIFIED";
}
template<class IO> Evidence probe(IO& io,uint16_t expected) {
  Evidence e;e.expected=expected;e.first=read(io);e.frames=1;
  if(e.first.error!=OK)return e;
  // No further queries if status is not plausible or reports active TX.
  if(!sane(e.first.raw)||mode(e.first.raw)==6)return e;
  const uint8_t reg[]={0x1D,0x07,0x40,0x00};uint8_t bytes[2]={};
  e.registerIO=data(io,reg,4,bytes,2);e.frames=2;if(e.registerIO.error!=OK)return e;
  e.sync=uint16_t((uint16_t(bytes[0])<<8)|bytes[1]);
  const uint8_t error[]={0x17,0x00};
  e.errorIO=data(io,error,2,bytes,2);e.frames=3;if(e.errorIO.error!=OK)return e;
  e.errors=uint16_t((uint16_t(bytes[0])<<8)|bytes[1]);
  e.last=read(io);e.frames=4;e.complete=e.last.error==OK;return e;
}
}
