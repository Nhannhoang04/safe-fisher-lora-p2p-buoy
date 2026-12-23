#pragma once
#include <stdint.h>
namespace sfdock {
enum State { WAKE_VERIFY, SENSOR_MISMATCH, SOS_ACTIVE, DOCK_VERIFY,
             DOCKED, CLOSING, DOCKED_SLEEP, SENSOR_FAULT, RADIO_FAULT };
inline const char* name(State s) {
  switch(s) {
  case WAKE_VERIFY: return "WAKE_VERIFY";
  case SENSOR_MISMATCH: return "HALL_MISMATCH";
  case SOS_ACTIVE: return "UNDOCKED";
  case DOCK_VERIFY: return "DOCK_VERIFY";
  case DOCKED: return "DOCKED";
  case CLOSING: return "CLOSING";
  case DOCKED_SLEEP: return "SLEEP";
  case RADIO_FAULT: return "RADIO_RECOVERY_FAILED";
  default: return "HALL_FAULT";
  }
}
// One owner of runtime SOS, persistent intent and its nested close transaction.
// Inputs are logical magnet presence, not raw GPIO; no ACK can clear this latch.
class Manager {
public:
  // Observation only. These counters never authorize close or advance debounce.
  enum SampleReset { FIRST_SAMPLE=1, SIGNAL_CHANGED=2, PROOF_CHANGED=4,
                     SAMPLE_GAP=8, INVALID_SAMPLE=16 };
  struct Sampling {
    uint32_t count,lastAt,gapMs,maxGapMs,gapResets,signalResets,proofResets;
    uint32_t invalidSamples,verifyMs,highMs,highAt,lastResetAt,lastResetGapMs;
    uint8_t reset,lastReset;
    bool highTracking;
    Sampling():count(0),lastAt(0),gapMs(0),maxGapMs(0),gapResets(0),
      signalResets(0),proofResets(0),invalidSamples(0),verifyMs(0),highMs(0),
      highAt(0),lastResetAt(0),lastResetGapMs(0),reset(0),lastReset(0),highTracking(false){}
  } sampling;
  enum Phase { RUN, DRAIN, COMMITTED, RECOVERY_BLOCKED };
  enum { CLOSE_LIMIT=3, CLOSE_BACKOFF_MS=2000 };
  enum RunBlock { NOT_DOCKED=1, STORAGE_BAD=2, INTENT_MISSING=4,
                  CAPABILITIES_MISSING=8, RETRY_WAIT=16, RETRY_LIMIT=32, TX_PENDING=64 };
  uint32_t afterRxCalls,afterRxAt;
  uint16_t runBlockers;
  bool lastCapabilities,lastTxPending;
  bool active,storageOK,durable,authorized;
  State hallState;
  Phase phase;
  uint8_t resetAttempts;
  Manager(uint32_t debounce=200, uint32_t dock=5000)
      : debounceMs(debounce),dockMs(dock) {begin(false,false);}
  void begin(bool healthy,bool intent) {
    sampling=Sampling();
    storageOK=healthy;durable=intent;active=!healthy;authorized=false;
    hallState=WAKE_VERIFY;phase=RUN;haveRaw=false;raw=0;
    since=lastSample=closeAt=lastEmptyAt=recoveryAt=bootAt=0;emptySeen=recoveryAttempts=0;aborting=false;closeTried=false;lastProof=false;bootObserved=false;
    resetAttempts=0;resetWaitAt=resetStableAt=0;resetWaiting=resetStable=false;
    closeAttempts=0;retryAt=0;afterRxCalls=afterRxAt=0;runBlockers=0;
    lastCapabilities=lastTxPending=false;
  }
  void storageFailed(){storageOK=false;active=true;}
  void update(bool h1,bool h2,bool valid,bool dockProof,uint32_t now) {
    sampling.gapMs=sampling.count?uint32_t(now-sampling.lastAt):0;
    sampling.lastAt=now;++sampling.count;
    if(sampling.gapMs>sampling.maxGapMs)sampling.maxGapMs=sampling.gapMs;
    sampling.reset=0;
    if(valid && h1 && h2) {
      if(!sampling.highTracking || sampling.gapMs>250UL)sampling.highAt=now;
      sampling.highTracking=true;sampling.highMs=uint32_t(now-sampling.highAt);
    } else {sampling.highTracking=false;sampling.highMs=0;}
    if(!bootObserved){bootObserved=true;bootAt=now;}
    authorized=valid && dockProof && h1 && h2;
    if(!valid) {
      sampling.reset=INVALID_SAMPLE;++sampling.invalidSamples;sampling.verifyMs=0;
      sampling.lastReset=sampling.reset;sampling.lastResetAt=now;
      sampling.lastResetGapMs=sampling.gapMs;
      haveRaw=false;hallState=SENSOR_FAULT;active=true;authorized=false;return;
    }
    const uint8_t pair=uint8_t((h1?2:0)|(h2?1:0));
    // Widely separated observations do not prove continuous 5s dock.
    if(!haveRaw || pair!=raw || dockProof!=lastProof || uint32_t(now-lastSample)>250UL) {
      if(!haveRaw)sampling.reset|=FIRST_SAMPLE;
      else {
        if(pair!=raw){sampling.reset|=SIGNAL_CHANGED;++sampling.signalResets;}
        if(dockProof!=lastProof){sampling.reset|=PROOF_CHANGED;++sampling.proofResets;}
        if(uint32_t(now-lastSample)>250UL){sampling.reset|=SAMPLE_GAP;++sampling.gapResets;}
      }
      sampling.lastReset=sampling.reset;sampling.lastResetAt=now;
      sampling.lastResetGapMs=sampling.gapMs;
      raw=pair;since=now;haveRaw=true;
    }
    lastSample=now;lastProof=dockProof;
    const uint32_t age=uint32_t(now-since);
    sampling.verifyMs=age;
    hallState=raw==3 ? (age>=dockMs?DOCKED:DOCK_VERIFY) :
              age<debounceMs ? WAKE_VERIFY : raw==0 ? SOS_ACTIVE : SENSOR_MISMATCH;
    if(!authorized && age>=debounceMs) active=true;
    // Chatter may not keep an unclassified state silent indefinitely.
    if(docked())bootObserved=false;
    else if(uint32_t(now-bootAt)>=dockMs+debounceMs)active=true;
    if(!authorized) closeTried=false;
    // A new episode needs confirmed undock, not a momentary Hall/proof glitch.
    // This does not alter the sensor state, debounce or SOS latch.
    if(hallState==SOS_ACTIVE){closeAttempts=0;retryAt=0;}
  }
  bool docked()const{return hallState==DOCKED && authorized;}
  State state()const{return phase==COMMITTED?DOCKED_SLEEP:
    phase==RECOVERY_BLOCKED?RADIO_FAULT:phase==DRAIN?CLOSING:hallState;}
  bool triedClose()const{return closeTried;}
  uint8_t closeAttemptCount()const{return closeAttempts;}
  uint32_t retryWaitMs(uint32_t now)const {
    const uint32_t age=uint32_t(now-retryAt);
    return closeTried && age<CLOSE_BACKOFF_MS?uint32_t(CLOSE_BACKOFF_MS-age):0;
  }
  template<class IO> bool afterRx(IO&io,bool capabilities,uint32_t now) {
    ++afterRxCalls;afterRxAt=now;lastCapabilities=capabilities;runBlockers=0;
    if(phase==COMMITTED)return false;
    if(phase==RECOVERY_BLOCKED) {
      // A late genuine IRQ/ACK must be drained before any recovery. Retaining
      // intent does not imply RF delivery: this phase blocks the TX scheduler.
      active=true;
      if(io.txPending() || io.irq() || !io.queueEmpty()) {resetStable=false;return false;}
      bool recovered=io.running();
      // RX restoration has its own non-destructive preflight; Sleep proof
      // must not prevent a safe attempt to restore the receiving state.
      if(!recovered && recoveryAttempts<3 &&
         (!recoveryAttempts || uint32_t(now-recoveryAt)>=10UL) && io.recoveryReady()) {
        ++recoveryAttempts;recoveryAt=now;recovered=io.resumeRx();
      }
      if(recovered) {
        resetStable=resetWaiting=false;
        retryAt=now;
        io.guard(false);phase=RUN;io.note("CLOSE_ABORT_RECOVERED_NO_RESET");return true;
      }
      // Optional HOST-only escalation. Budget is per boot, not per dock cycle.
      // Never reset to erase an unclassified IRQ or an unconsumed FIFO.
      if(!io.resetEnabled() || recoveryAttempts<3 || resetAttempts>=2)return false;
      if(!resetWaiting){resetWaiting=true;resetWaitAt=now;return false;}
      const uint32_t backoff=resetAttempts?5000UL:1000UL;
      if(uint32_t(now-resetWaitAt)<backoff)return false;
      if(!io.resetReady()){resetStable=false;return false;}
      if(!resetStable){resetStable=true;resetStableAt=now;return false;}
      if(uint32_t(now-resetStableAt)<100UL)return false;
      // Adapter rechecks the complete snapshot immediately before Radio.Init.
      const int result=io.resetRadio(); // -1 deferred, 0 failed, 1 RX restored.
      resetStable=false;
      if(result<0)return false;
      ++resetAttempts;resetWaitAt=now;
      if(result==0){io.note("RADIO_RECOVERY_FAILED_RESET");return false;}
      resetWaiting=false;io.guard(false);phase=RUN;
      retryAt=now;
      io.note("RADIO_RECOVERY_RESET_RX_RESTORED");return true;
    }
    if(phase==RUN) {
      lastTxPending=io.txPending();
      runBlockers=uint16_t((!docked()?NOT_DOCKED:0) | (!storageOK?STORAGE_BAD:0) |
        (!durable?INTENT_MISSING:0) | (!capabilities?CAPABILITIES_MISSING:0) |
        (retryWaitMs(now)?RETRY_WAIT:0) | (closeAttempts>=CLOSE_LIMIT?RETRY_LIMIT:0) |
        (lastTxPending?TX_PENDING:0));
      if(runBlockers)return true;
      closeTried=true;++closeAttempts;retryAt=now;io.guard(true);
      if(!io.docked()){io.guard(false);return true;}
      io.standby();closeAt=now;emptySeen=recoveryAttempts=0;aborting=false;phase=DRAIN;
      resetStable=resetWaiting=false;
      return false;
    }
    // A late TX indication must not be mistaken for an empty RX shutdown.
    // RUN already checks TX; recheck throughout DRAIN as well.
    if(io.txPending()) {
      emptySeen=0;
      if(uint32_t(now-closeAt)>=1000UL){phase=RECOVERY_BLOCKED;active=true;io.note("CLOSE_BLOCKED_TX_PENDING");}
      return false;
    }
    if(!docked() || !io.docked() || !storageOK || !io.stopped()) aborting=true;
    uint16_t irq=io.irq();
    const uint16_t partial=io.partialMask();
    // Only cancel a partial-only frame after confirmed Standby; never RxDone.
    if(io.stopped() && irq && !(irq & uint16_t(~partial))) {
      io.clearPartial(irq);irq=io.irq();
    }
    if(irq || !io.queueEmpty() || io.rxLost()) {
      emptySeen=0;
      if(uint32_t(now-closeAt)>=1000UL || io.rxLost()) {
        phase=RECOVERY_BLOCKED;active=true;io.note("CLOSE_BLOCKED_PENDING_OR_UNKNOWN_IRQ");
      }
      return false; // Only the genuine public worker may dispatch callbacks.
    }
    if(!io.stopped()) {
      phase=RECOVERY_BLOCKED;active=true;io.note("CLOSE_BLOCKED_RADIO_STATUS");return false;
    }
    if(!emptySeen){emptySeen=1;lastEmptyAt=now;return false;}
    if(now==lastEmptyAt)return false;
    if(aborting || !io.prepareWake() || !io.docked() || io.irq() || !io.queueEmpty()) {
      if(!io.resumeRx()) {recoveryAttempts=1;recoveryAt=now;phase=RECOVERY_BLOCKED;active=true;io.note("CLOSE_BLOCKED_RX_RESTORE");return false;}
      retryAt=now;io.guard(false);phase=RUN;io.note("CLOSE_ABORTED_SAME_SESSION");return true;
    }
    // Commit: subsequent undock uses level-sensitive EXT1 and a fresh boot.
    // Never attempt an unproven Radio.Sleep -> live-session rollback.
    phase=COMMITTED;active=false;io.localEnd();io.sleep();return false;
  }
private:
  uint32_t debounceMs,dockMs,since,lastSample,closeAt,lastEmptyAt,recoveryAt,bootAt;
  uint8_t raw,emptySeen,recoveryAttempts;
  bool haveRaw,aborting,closeTried,lastProof,bootObserved;
  uint32_t resetWaitAt,resetStableAt;
  uint32_t retryAt;
  uint8_t closeAttempts;
  bool resetWaiting,resetStable;
};
}
