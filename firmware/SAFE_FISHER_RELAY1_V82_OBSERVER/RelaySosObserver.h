#ifndef SAFE_FISHER_RELAY_SOS_OBSERVER_H
#define SAFE_FISHER_RELAY_SOS_OBSERVER_H

#include "SafeFisherMeshV8.h"

// Stage C: main-loop-only, fixed storage. No radio, GPIO, Wi-Fi, RTOS or I/O.
// Input MUST be the already-decoded frame, after mesh.receive has returned.
// Evidence is session-scoped, not a claim of unambiguous rescue-incident IDs.
namespace sfrelay {
static const uint8_t SESSION_CAPACITY = 4, CRITICAL_CAPACITY = 8;
static const uint8_t POSITION_CAPACITY = 4, PROOF_CAPACITY = 8;
static const uint32_t STALE_SECONDS = 90;

struct Event { sf8::Frame frame; uint32_t receivedAt; };
struct Evidence {
  bool used, alarm, sawAlert, sawFirst, ambiguous;
  bool alertAck, firstAck, haveLatest, haveFirst;
  uint8_t source;
  uint32_t session, alertId, firstId, latestId, latestAt;
  uint16_t latestSourceAge;
  int32_t lat, lon, firstLat, firstLon;
};
struct Proof { bool used; sf8::Key key; };
struct Counters {
  uint32_t accepted, ignored, criticalDrop, positionDrop, coalesced;
  uint32_t processed, newSos, duplicateCritical, sessionFull;
  uint32_t orphanAck, proofFull, oldPosition;
  uint8_t criticalHighWater;
};
enum Change : uint8_t { NONE, UPDATED, NEW_SOS, OVERLOAD };
struct Result { Change change; uint8_t slot; };

class Observer {
public:
  Observer() : stats(), evidence(), critical(), positions(), proofs(),
               head(0), tail(0), count(0), lost(false) {}

  // Bounded hook; main context only. Never waits for a consumer or logs.
  bool enqueue(const sf8::Frame &f, uint32_t at) {
    if (f.key.source != sf8::BUOY || f.sender == sf8::R1 ||
        (f.type != sf8::DATA && f.type != sf8::ACK_MOTHER) ||
        (f.type == sf8::DATA && f.event != sf8::ALERT &&
         f.event != sf8::FIRST_FIX && f.event != sf8::POSITION)) {
      ++stats.ignored;
      return false;
    }
    ++stats.accepted;
    if (f.type == sf8::DATA && f.event == sf8::POSITION) {
      int free = -1;
      for (uint8_t i = 0; i < POSITION_CAPACITY; ++i) {
        if (!positions[i].frame.key.id) { free = i; continue; }
        if (positions[i].frame.key.source == f.key.source &&
            positions[i].frame.key.session == f.key.session) {
          if (f.key.id > positions[i].frame.key.id)
            positions[i] = Event{f, at};
          ++stats.coalesced;
          return true;
        }
      }
      if (free >= 0) { positions[free] = Event{f, at}; return true; }
      ++stats.positionDrop; lost = true; return false;
    }
    if (count == CRITICAL_CAPACITY) {
      ++stats.criticalDrop; lost = true; return false;
    }
    critical[head] = Event{f, at};
    head = uint8_t((head + 1) % CRITICAL_CAPACITY);
    ++count;
    if (count > stats.criticalHighWater) stats.criticalHighWater = count;
    return true;
  }

  // Consume at most one event. Caller decides when radio work permits this.
  Result service() {
    Event e = {};
    if (count) {
      e = critical[tail]; tail = uint8_t((tail + 1) % CRITICAL_CAPACITY); --count;
    } else {
      bool found = false;
      for (uint8_t i = 0; i < POSITION_CAPACITY; ++i)
        if (positions[i].frame.key.id) {
          e = positions[i]; positions[i].frame.key.id = 0; found = true; break;
        }
      if (!found) return Result{NONE, 0};
    }
    ++stats.processed;
    return observe(e);
  }

  const Evidence &get(uint8_t slot) const { return evidence[slot]; }
  uint8_t sessions() const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < SESSION_CAPACITY; ++i) if (evidence[i].used) ++n;
    return n;
  }
  bool alarmActive() const {
    if (lost) return true;
    for (uint8_t i = 0; i < SESSION_CAPACITY; ++i)
      if (evidence[i].alarm) return true;
    return false;
  }
  bool incomplete() const { return lost; }
  uint8_t queuedCritical() const { return count; }
  // Age is based on the source-reported age AND receipt uptime, not last alert.
  // UINT32_MAX means unknown/saturated. Unsigned delta handles millis rollover
  // provided the snapshot is read within one 32-bit millis cycle.
  uint32_t gpsAgeSeconds(uint8_t slot, uint32_t now) const {
    const Evidence &s = evidence[slot];
    if (!s.haveLatest || s.latestSourceAge == UINT16_MAX) return UINT32_MAX;
    return uint32_t(s.latestSourceAge) + uint32_t(now - s.latestAt) / 1000UL;
  }
  bool gpsStale(uint8_t slot, uint32_t now) const {
    return gpsAgeSeconds(slot, now) >= STALE_SECONDS;
  }
  Counters stats;

private:
  Evidence evidence[SESSION_CAPACITY];
  Event critical[CRITICAL_CAPACITY], positions[POSITION_CAPACITY];
  Proof proofs[PROOF_CAPACITY];
  uint8_t head, tail, count;
  bool lost;

  int find(const sf8::Key &key) const {
    for (uint8_t i = 0; i < SESSION_CAPACITY; ++i)
      if (evidence[i].used && evidence[i].source == key.source &&
          evidence[i].session == key.session) return i;
    return -1;
  }
  bool takeProof(const sf8::Key &key) {
    for (uint8_t i = 0; i < PROOF_CAPACITY; ++i)
      if (proofs[i].used && sf8::same(proofs[i].key, key)) {
        proofs[i].used = false; return true;
      }
    return false;
  }
  void pendingProof(const sf8::Key &key) {
    int free = -1;
    for (uint8_t i = 0; i < PROOF_CAPACITY; ++i) {
      if (!proofs[i].used) free = i;
      else if (sf8::same(proofs[i].key, key)) return;
    }
    if (free < 0) { ++stats.proofFull; lost = true; return; }
    proofs[free] = Proof{true, key};
  }
  void gps(Evidence &s, const Event &e) {
    const sf8::Frame &f = e.frame;
    if ((f.flags & sf8::HAS_FIRST) && !s.haveFirst) {
      s.haveFirst = true; s.firstLat = f.firstLat; s.firstLon = f.firstLon;
    }
    if (!(f.flags & sf8::HAS_LATEST)) return;
    // IDs increase within a boot session. Replays never refresh GPS age.
    // Source age determines freshness; UTC is optional in the real protocol.
    if (s.haveLatest && f.key.id <= s.latestId) { ++stats.oldPosition; return; }
    s.haveLatest = true; s.latestId = f.key.id; s.latestAt = e.receivedAt;
    s.latestSourceAge = f.age; s.lat = f.lat; s.lon = f.lon;
  }
  Result observe(const Event &e) {
    const sf8::Frame &f = e.frame;
    int slot = find(f.key);
    if (f.type == sf8::ACK_MOTHER) {
      if (slot >= 0) {
        Evidence &s = evidence[slot];
        if (s.sawAlert && f.key.id == s.alertId) {
          s.alertAck = true; return Result{UPDATED, uint8_t(slot)};
        }
        if (s.sawFirst && f.key.id == s.firstId) {
          s.firstAck = true; return Result{UPDATED, uint8_t(slot)};
        }
      }
      ++stats.orphanAck;
      // ACK_MOTHER carries the original DATA event. Routine POSITION receipts
      // must not exhaust the small pre-DATA critical-proof store on a long run.
      if (f.event == sf8::ALERT || f.event == sf8::FIRST_FIX) pendingProof(f.key);
      return Result{NONE, 0};
    }
    if (slot < 0 && f.event == sf8::POSITION) return Result{NONE, 0};
    if (slot < 0) {
      for (uint8_t i = 0; i < SESSION_CAPACITY; ++i)
        if (!evidence[i].used) { slot = i; break; }
      if (slot < 0) { ++stats.sessionFull; lost = true; return Result{OVERLOAD, 0}; }
      evidence[slot].used = true; evidence[slot].source = f.key.source;
      evidence[slot].session = f.key.session;
    }
    Evidence &s = evidence[slot];
    bool isNew = false;
    if (f.event == sf8::ALERT) {
      if (!s.sawAlert || f.key.id > s.alertId) {
        // A late ALERT below an already-observed FIRST_FIX is not new proof
        // of another rescue. Multiple ALERT anchors remain explicitly ambiguous.
        isNew = !s.alarm || (!s.sawFirst || f.key.id > s.firstId);
        if (s.sawAlert) s.ambiguous = true;
        s.sawAlert = true; s.alertId = f.key.id;
        s.alertAck = takeProof(f.key);
      } else ++stats.duplicateCritical;
    } else if (f.event == sf8::FIRST_FIX) {
      if (!s.sawFirst || f.key.id > s.firstId) {
        isNew = !s.alarm;
        if (s.sawFirst) s.ambiguous = true;
        s.sawFirst = true; s.firstId = f.key.id;
        s.firstAck = takeProof(f.key);
      } else ++stats.duplicateCritical;
    }
    if (f.event == sf8::ALERT || f.event == sf8::FIRST_FIX) s.alarm = true;
    gps(s, e);
    if (isNew) ++stats.newSos;
    return Result{isNew ? NEW_SOS : UPDATED, uint8_t(slot)};
  }
};
static_assert(sizeof(Observer) <= 2048, "Observer exceeds Stage C SRAM budget");
} // namespace sfrelay
#endif
