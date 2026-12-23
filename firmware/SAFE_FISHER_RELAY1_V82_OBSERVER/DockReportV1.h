#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#ifndef DOCKED_REPORTED_V1
#define DOCKED_REPORTED_V1 1
#endif
#ifndef DOCK_REPORT_ATTEMPTS
#define DOCK_REPORT_ATTEMPTS 1
#endif
#if DOCK_REPORT_ATTEMPTS < 1 || DOCK_REPORT_ATTEMPTS > 3
#error "DOCK_REPORT_ATTEMPTS must be 1..3"
#endif
// LAB_ONLY history advisory. No references to SOS core/observer/NVS/driver.
namespace dockreport {
enum { MAGIC=0xDA, VERSION=1, LENGTH=22, QUEUE=4, SEEN=16, HISTORY=8,
       SOURCE_WINDOW=4000, RELAY_WINDOW=6000, SEEN_MS=60000, HISTORY_MS=900000 };
struct Frame {uint8_t origin,sender,hop,ttl,attempt;uint32_t session,transaction,event;};
inline bool due(uint32_t n,uint32_t t){return int32_t(n-t)>=0;}
inline bool relay(uint8_t n){return n==0x21 || n==0x22;}
inline bool identity(const Frame&a,const Frame&b){return a.origin==b.origin && a.session==b.session && a.transaction==b.transaction;}
inline uint16_t crc(const uint8_t*p,size_t n){uint16_t c=0xffff;for(size_t i=0;i<n;++i){c^=uint16_t(p[i])<<8;for(unsigned j=0;j<8;++j)c=uint16_t((c&0x8000)?(c<<1)^0x1021:c<<1);}return c;}
inline void put(uint8_t*p,uint32_t v){for(unsigned i=0;i<4;++i)p[i]=uint8_t(v>>(8*i));}
inline uint32_t get(const uint8_t*p){uint32_t v=0;for(unsigned i=0;i<4;++i)v|=uint32_t(p[i])<<(8*i);return v;}
inline bool tagged(const uint8_t*p,size_t n){return n && p[0]==MAGIC;}
inline size_t encode(const Frame&f,uint8_t*p){
 p[0]=MAGIC;p[1]=VERSION;p[2]=1;p[3]=f.origin;p[4]=f.sender;p[5]=f.hop;p[6]=f.ttl;p[7]=f.attempt;
 put(p+8,f.session);put(p+12,f.transaction);put(p+16,f.event);const uint16_t c=crc(p,20);p[20]=uint8_t(c);p[21]=uint8_t(c>>8);return LENGTH;
}
inline bool decode(const uint8_t*p,size_t n,Frame&f){
 if(n!=LENGTH || !tagged(p,n) || p[1]!=VERSION || p[2]!=1 || p[3]!=1 ||
    p[5]>2 || p[5]+p[6]!=3 || !p[7] || p[7]>3 ||
    (p[5]==0?p[4]!=1:!relay(p[4])) || crc(p,20)!=(uint16_t(p[20])|uint16_t(p[21])<<8))return false;
 f={p[3],p[4],p[5],p[6],p[7],get(p+8),get(p+12),get(p+16)};
 return f.session && f.transaction && f.event;
}
struct Counters {uint32_t created,rx,duplicate,rejected,full,expired,tx,failed,forwarded,aborted,complete;};
struct Job {bool used,source;Frame f;uint32_t dueAt,expires;};
struct Seen {bool used;Frame f;uint32_t at;};
struct History {bool used;Frame f;uint32_t receivedAt;uint8_t reference;};
class Engine {
public:
 uint8_t role;Counters stats;Job jobs[QUEUE];Seen seen[SEEN];History history[HISTORY];
 Frame active,last;bool inFlight;uint32_t counter;volatile uint32_t oversized;
 const char* reason;uint32_t logAt;bool logged;
 explicit Engine(uint8_t r):role(r),stats(),jobs(),seen(),history(),active(),last(),inFlight(false),counter(0),oversized(0),reason(nullptr),logAt(0),logged(false),episode(false),historyCursor(0),activeJob(),canceled(false){}
 void note(const char*s,const Frame&f){reason=s;last=f;}
 void tick(uint32_t now){
  for(unsigned i=0;i<QUEUE;++i)if(jobs[i].used && due(now,jobs[i].expires)){jobs[i].used=false;++stats.expired;note("DEADLINE_EXPIRED",jobs[i].f);}
  for(unsigned i=0;i<SEEN;++i)if(seen[i].used && uint32_t(now-seen[i].at)>=SEEN_MS)seen[i].used=false;
  for(unsigned i=0;i<HISTORY;++i)if(history[i].used && uint32_t(now-history[i].receivedAt)>=HISTORY_MS)history[i].used=false;
 }
 bool enqueue(const Frame&f,bool source,uint32_t at,uint32_t expires){
  for(unsigned i=0;i<QUEUE;++i)if(!jobs[i].used){jobs[i]={true,source,f,at,expires};return true;}
  ++stats.full;note("QUEUE_FULL",f);return false;
 }
 bool pendingSource()const{for(unsigned i=0;i<QUEUE;++i)if(jobs[i].used && jobs[i].source)return true;return false;}
 // Caller owns real Hall debounce/authorization and baseline phase checks.
 void observe(bool eligible,bool authorized,bool confirmedUndock,uint32_t session,uint32_t event,uint32_t now){
  tick(now);
  if(!authorized){bool removed=false;Frame f=active;for(unsigned i=0;i<QUEUE;++i)if(jobs[i].used && jobs[i].source){f=jobs[i].f;jobs[i].used=false;removed=true;}
   if(inFlight && activeJob.source && !canceled){canceled=true;removed=true;}
   if(removed){++stats.aborted;note("ABORT_UNDOCK",f);}}
  if(confirmedUndock)episode=false;
  if(!eligible || episode || !authorized || !session || !event || counter==UINT32_MAX)return;
  episode=true;Frame f={1,role,0,3,1,session,++counter,event};
  if(enqueue(f,true,now,now+SOURCE_WINDOW)){++stats.created;note("PENDING",f);}
 }
 bool receive(const uint8_t*p,size_t n,uint32_t now,uint8_t reference=0){
  tick(now);Frame f={};if(!decode(p,n,f)){++stats.rejected;note("REJECT",f);return false;}
  ++stats.rx;if(role==1 || f.sender==role){++stats.duplicate;note("DUP",f);return true;}
  for(unsigned i=0;i<SEEN;++i)if(seen[i].used && identity(seen[i].f,f)){
   if(seen[i].f.event!=f.event){++stats.rejected;note("REJECT",f);return false;}
   ++stats.duplicate;note("DUP",f);return true;
  }
  int slot=-1;for(unsigned i=0;i<SEEN;++i)if(!seen[i].used){slot=int(i);break;}
  if(slot<0){++stats.full;note("QUEUE_FULL",f);return false;}
  seen[slot]={true,f,now};note("RX",f);
  if(role==0xf0){history[historyCursor]={true,f,now,reference};historyCursor=uint8_t((historyCursor+1)%HISTORY);return true;}
  if(relay(role) && f.hop<2){
   Frame forwarded=f;forwarded.sender=role;++forwarded.hop;--forwarded.ttl;
   return enqueue(forwarded,false,now+300+jitter(f,700),now+RELAY_WINDOW);
  }
  return true;
 }
 bool poll(uint32_t now,Frame&out){
  tick(now);if(inFlight)return false;
  for(unsigned i=0;i<QUEUE;++i)if(jobs[i].used && due(now,jobs[i].dueAt)){
   active=jobs[i].f;activeJob=jobs[i];jobs[i].used=false;inFlight=true;canceled=false;out=active;
   note(activeJob.source?"TX":"FWD",active);return true;
  }return false;
 }
 void finished(uint32_t now,bool ok,bool authorized){
  if(!inFlight)return;
  inFlight=false;++stats.tx;if(!ok)++stats.failed;
  if(!activeJob.source)++stats.forwarded;
  note(ok?"TX_DONE":"TX_FAILED",active);
  if(activeJob.source && !canceled && authorized && active.attempt<DOCK_REPORT_ATTEMPTS && !due(now,activeJob.expires)){
   Frame f=active;++f.attempt;enqueue(f,true,now+1200+jitter(f,400),activeJob.expires);
  }else if(activeJob.source){++stats.complete;note(ok?"LOCAL_COMPLETE":"TX_FAILED",active);}
 }
 bool logReady(uint32_t now){if(!reason || (logged && uint32_t(now-logAt)<250))return false;logAt=now;logged=true;return true;}
private:
 bool episode;uint8_t historyCursor;Job activeJob;bool canceled;
 static uint32_t jitter(const Frame&f,uint32_t n){return (f.transaction*2654435761UL+f.session+f.attempt*131UL+f.sender*17UL)%n;}
};
}
