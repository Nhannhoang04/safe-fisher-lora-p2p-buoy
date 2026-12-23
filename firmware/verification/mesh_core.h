// SAFE FISHER V8.1: portable, fixed-memory protocol and nonblocking scheduler.
// Fixed PHY parameters come from SafeFisherConfig.h; all nodes must match.
// This trusted prototype network has no cryptographic authentication.
#ifndef SAFE_FISHER_V8_CORE_H
#define SAFE_FISHER_V8_CORE_H
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#ifndef SAFE_FISHER_IMPLICIT_NEXT_ACK
#define SAFE_FISHER_IMPLICIT_NEXT_ACK 1
#endif
namespace sf8 {
static const uint8_t BUOY = 0x01, R1 = 0x21, R2 = 0x22, MOTHER = 0xF0,
                     BROADCAST = 0xFF;
static const uint8_t DATA = 1, ACK_NEXT = 2, ACK_MOTHER = 3;
static const uint8_t ALERT = 1, FIRST_FIX = 2, POSITION = 3, HEARTBEAT = 4;
static const uint8_t HAS_LATEST = 1, HAS_FIRST = 2, HAS_UTC = 4;
static const size_t ACK_LEN = 18, DATA_LEN = 44, TABLE_SIZE = 48,
                    ACK_QUEUE_SIZE = 12;
static const uint32_t ACK_RESERVE_MS = 6200, SUPPRESS_MS = 14000;
static const uint32_t FORWARD_GUARD_MS = 250;
static const uint32_t CACHE_MS = 900000, WORK_MS = 300000,
                      QUIET_RETRY_MS = 60000;
static const uint8_t MAX_HOPS = 3, MAX_ATTEMPTS = 6;
static const uint32_t PROBE_MIN_MS = 45000, PROBE_JITTER_MS = 15000;
// A lost Mother receipt must be recoverable when the buoy later repeats the
// same critical DATA. Keep the interval well beyond the normal receipt-copy
// wave so ordinary duplicates cannot create ACK ping-pong.
static const uint32_t RECEIPT_REARM_MS = 30000;
static const uint8_t MOTHER_KNOWN =
    0x80; // ACK-only status, encoded at byte 6 bit 0
inline bool due(uint32_t now, uint32_t deadline) {
  return int32_t(now - deadline) >= 0;
}
inline bool rescue(uint8_t n) { return n == R1 || n == R2 || n == MOTHER; }
inline bool node(uint8_t n) { return n == BUOY || rescue(n); }
inline uint16_t u16(const uint8_t *p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}
inline uint32_t u32(const uint8_t *p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) |
         (uint32_t(p[3]) << 24);
}
inline void w16(uint8_t *p, uint16_t v) {
  p[0] = uint8_t(v);
  p[1] = uint8_t(v >> 8);
}
inline void w32(uint8_t *p, uint32_t v) {
  for (uint8_t i = 0; i < 4; i++)
    p[i] = uint8_t(v >> (8 * i));
}
struct Key {
  uint8_t source;
  uint32_t session, id;
};
inline bool same(const Key &a, const Key &b) {
  return a.source == b.source && a.session == b.session && a.id == b.id;
}
struct Frame {
  uint8_t type, sender, destination, hop, ttl;
  Key key;
  uint16_t token;
  uint8_t event, flags;
  uint16_t age;
  uint32_t utc;
  int32_t lat, lon, firstLat, firstLon;
  uint8_t satellites, hdop10;
};
inline size_t encode(const Frame &f, uint8_t *p) {
  memset(p, 0, DATA_LEN);
  p[0] = 0xD8;
  p[1] = 8;
  p[2] = f.type;
  p[3] = f.key.source;
  p[4] = f.sender;
  p[5] = f.destination;
  p[6] = f.hop;
  p[7] = f.ttl;
  w32(p + 8, f.key.session);
  w32(p + 12, f.key.id);
  w16(p + 16, f.token);
  if (f.type == ACK_NEXT) {
    p[6] = (f.flags & MOTHER_KNOWN) ? 1 : 0;
    p[7] = (f.flags & MOTHER_KNOWN) ? f.hop : 0;
    return ACK_LEN;
  }
  p[18] = f.event;
  p[19] = f.flags;
  w16(p + 20, f.age);
  w32(p + 22, f.utc);
  w32(p + 26, uint32_t(f.lat));
  w32(p + 30, uint32_t(f.lon));
  w32(p + 34, uint32_t(f.firstLat));
  w32(p + 38, uint32_t(f.firstLon));
  p[42] = f.satellites;
  p[43] = f.hdop10;
  return DATA_LEN;
}
inline bool coordinate(int32_t lat, int32_t lon) {
  return lat >= -900000000 && lat <= 900000000 && lon >= -1800000000 &&
         lon <= 1800000000;
}
inline bool decode(const uint8_t *p, size_t n, Frame &f) {
  if (n < ACK_LEN || p[0] != 0xD8 || p[1] != 8 || p[2] < DATA ||
      p[2] > ACK_MOTHER)
    return false;
  if (n != (p[2] == ACK_NEXT ? ACK_LEN : DATA_LEN))
    return false;
  memset(&f, 0, sizeof(f));
  f.type = p[2];
  f.key = {p[3], u32(p + 8), u32(p + 12)};
  f.sender = p[4];
  f.destination = p[5];
  f.hop = p[6];
  f.ttl = p[7];
  f.token = u16(p + 16);
  if (f.key.source != BUOY || !f.key.session || !f.key.id || !node(f.sender) ||
      f.hop > MAX_HOPS || f.ttl > MAX_HOPS)
    return false;
  if (f.type == ACK_NEXT) {
    if (p[6] > 1 || p[7] > MAX_HOPS || (!p[6] && p[7]))
      return false;
    f.flags = p[6] ? MOTHER_KNOWN : 0;
    f.hop = p[7];
    f.ttl = 0;
    return rescue(f.sender) && node(f.destination);
  }
  if (f.destination != BROADCAST || f.hop + f.ttl != MAX_HOPS)
    return false;
  if (f.type == DATA &&
      ((f.sender == BUOY && f.hop != 0) || (rescue(f.sender) && f.hop == 0)))
    return false;
  if (f.type == ACK_MOTHER &&
      (!rescue(f.sender) || (f.sender == MOTHER && f.hop != 0) ||
       (f.sender != MOTHER && f.hop == 0)))
    return false;
  f.event = p[18];
  f.flags = p[19];
  f.age = u16(p + 20);
  f.utc = u32(p + 22);
  f.lat = int32_t(u32(p + 26));
  f.lon = int32_t(u32(p + 30));
  f.firstLat = int32_t(u32(p + 34));
  f.firstLon = int32_t(u32(p + 38));
  f.satellites = p[42];
  f.hdop10 = p[43];
  return f.event >= ALERT && f.event <= HEARTBEAT && !(f.flags & ~7) &&
         (!(f.flags & HAS_LATEST) || coordinate(f.lat, f.lon)) &&
         (!(f.flags & HAS_FIRST) || coordinate(f.firstLat, f.firstLon));
}
struct Entry {
  bool used, localReceived, nextHopConfirmed, motherConfirmed, forwardPending;
  bool sent, receiptSeen;
  bool criticalPending, probeMode;
  uint32_t probeAt, workStartedAt;
  Frame data;
  uint32_t createdAt, storedAt, lastHeardAt;
  uint32_t nextAt, suppressedUntil, lastForwardAt, receiptAt,
      lastReceiptArmAt;
  uint8_t retryCount, receiptCopies, receiptHop, receiptTtl;
  uint16_t lastToken;
};
struct AckJob {
  bool used;
  Frame f;
  uint32_t dueAt, expires;
};
enum AckMatchResult : uint8_t {
  ACK_MATCH_NONE = 0,
  ACK_MATCH_YES,
  ACK_REJECT_KEY,
  ACK_REJECT_DEST,
  ACK_REJECT_LATE,
  ACK_REJECT_TOKEN
};
inline const char *ackMatchReason(uint8_t result) {
  switch (result) {
  case ACK_MATCH_YES:
    return "MATCH";
  case ACK_REJECT_KEY:
    return "KEY_MISMATCH";
  case ACK_REJECT_DEST:
    return "DEST_MISMATCH";
  case ACK_REJECT_LATE:
    return "LATE";
  case ACK_REJECT_TOKEN:
    return "TOKEN_MISMATCH";
  default:
    return "NONE";
  }
}
struct Stats {
  uint32_t rx, invalid, duplicates, tx, txErrors, tableFull, ackQueueFull,
      ackMissed, criticalProbes, criticalRearms, workExpired, ackScheduled,
      ackTxStarted, ackTxDone, ackRfReceived, ackMatched, ackRejected,
      implicitAckMatched, receiptRearms;
};
class Mesh {
public:
  uint8_t me;
  Entry entries[TABLE_SIZE];
  AckJob acks[ACK_QUEUE_SIZE];
  Stats stats;
  uint32_t quietUntil;
  bool transmitting;
  bool activeIsProbe = false;
  Frame active;
  uint8_t lastAckMatchResult;
  uint16_t lastAckExpectedToken;
  explicit Mesh(uint8_t id, uint32_t seed = 1)
      : me(id), quietUntil(0), transmitting(false),
        lastAckMatchResult(ACK_MATCH_NONE), lastAckExpectedToken(0),
        rng(seed ? seed : 1), serialToken(0), activeIndex(-1), activeAck(-1) {
    memset(entries, 0, sizeof(entries));
    memset(acks, 0, sizeof(acks));
    memset(&stats, 0, sizeof(stats));
    memset(&active, 0, sizeof(active));
  }
  void reseed(uint32_t seed) { rng = seed ? seed : 1; }
  uint32_t randomN(uint32_t n) {
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return n ? rng % n : 0;
  }
  void start(uint32_t now) { quietUntil = now; }
  void reserve(uint32_t now, uint32_t duration) {
    if (due(now, quietUntil) || int32_t((now + duration) - quietUntil) > 0)
      quietUntil = now + duration;
  }
  int find(const Key &k) const {
    for (size_t i = 0; i < TABLE_SIZE; i++)
      if (entries[i].used && same(entries[i].data.key, k))
        return int(i);
    return -1;
  }
  // UI receives only well-formed data, even when scheduler is awaiting an ACK.
  int receive(const uint8_t *p, size_t n, uint32_t now) {
    Frame f;
    if (!decode(p, n, f) || f.sender == me) {
      stats.invalid++;
      return -1;
    }
    stats.rx++;
    if (f.type == ACK_NEXT) {
      stats.ackRfReceived++;
      lastAckMatchResult = ACK_MATCH_NONE;
      lastAckExpectedToken = 0;
      handleAck(f, now);
      return -1;
    }
    int idx = find(f.key);
    bool fresh = idx < 0;
    if (fresh) {
      idx = allocate(now);
      if (idx < 0) {
        stats.tableFull++;
        return -1;
      }
      initEntry(idx, f, now);
    } else {
      stats.duplicates++;
      entries[idx].lastHeardAt = now;
    }
    Entry &e = entries[idx];
    if (f.type == ACK_MOTHER) {
      learnMother(e, f.hop, now);
      return idx;
    }
    // Better incoming route may replace the route, but never reset retry
    // counters.
    if (!fresh && f.hop < e.data.hop) {
      e.data = f;
      e.storedAt = now;
    }
    if (me == BUOY) {
      // Hearing a rescue node rebroadcast the immutable source key proves that
      // at least one next hop decoded the DATA. This is deliberately not
      // end-to-end proof; only ACK_MOTHER sets motherConfirmed.
      if (f.key.source == me && rescue(f.sender) && e.sent &&
          !e.nextHopConfirmed) {
        e.nextHopConfirmed = true;
        e.forwardPending = false;
        stats.implicitAckMatched++;
        if (e.criticalPending && !e.motherConfirmed && !e.probeMode)
          scheduleProbe(e, now);
      }
      return idx; // Source listens/records; never acts as a relay.
    }
#if !SAFE_FISHER_IMPLICIT_NEXT_ACK
    scheduleAck(f, now);
#endif
    if (me == MOTHER) {
      confirmMother(e, now);
      return idx;
    }
    bool superseded = f.event == ALERT && sessionHasFirst(f.key);
    // Renew an exhausted/expired critical job when DATA is heard again.
    // Rate-limit renewals and retain original TTL/cache lifetime: a neighbor
    // retry is not allowed to reset work on every duplicate.
    if (!fresh && criticalEvent(f.event) && !superseded && !e.motherConfirmed &&
        f.ttl && now - e.lastForwardAt >= PROBE_MIN_MS &&
        (!e.forwardPending || e.retryCount >= MAX_ATTEMPTS ||
         now - e.workStartedAt >= WORK_MS)) {
      e.workStartedAt = now;
      e.retryCount = 0;
      e.sent = false;
      e.forwardPending = true;
      e.suppressedUntil = now;
      e.nextAt = now + FORWARD_GUARD_MS + dataBackoff(f.sender);
      stats.criticalRearms++;
    }
    if (superseded)
      e.forwardPending = false;
    if (fresh && f.ttl && !superseded) {
      e.forwardPending = true;
      e.nextAt = now + FORWARD_GUARD_MS + dataBackoff(f.sender);
    }
    // A peer DATA is work handed to this relay. Direct-copy suppression must
    // not cut off the second hop, even if this relay also heard the original
    // buoy.
    if (rescue(f.sender) && !e.motherConfirmed && f.ttl && !superseded &&
        e.retryCount < MAX_ATTEMPTS) {
      e.forwardPending = true;
      e.suppressedUntil = now;
      if (!e.sent)
        e.nextAt = now + FORWARD_GUARD_MS + dataBackoff(f.sender);
    }
    return idx;
  }
  int originate(Frame f, uint32_t now) {
    if (me != BUOY)
      return -1;
    int idx = allocate(now);
    if (idx < 0) {
      stats.tableFull++;
      return -1;
    }
    f.type = DATA;
    f.sender = me;
    f.destination = BROADCAST;
    f.hop = 0;
    f.ttl = MAX_HOPS;
    f.token = 0;
    initEntry(idx, f, now);
    Entry &e = entries[idx];
    e.forwardPending = true;
    e.nextAt = now + randomN(400);
    return idx;
  }
  // Return one job to the hardware. Caller MUST call txFinished on completion
  // or failure, and continue delivering all received frame types in between.
  bool poll(uint32_t now, bool channelBusy, Frame &out) {
    if (transmitting)
      return false;
    expire(now);
    int ai = -1;
    for (size_t i = 0; i < ACK_QUEUE_SIZE; i++)
      if (acks[i].used) {
        if (due(now, acks[i].expires)) {
          acks[i].used = false;
          stats.ackMissed++;
          continue;
        }
        if (due(now, acks[i].dueAt) &&
            (ai < 0 || int32_t(acks[i].dueAt - acks[ai].dueAt) < 0))
          ai = int(i);
      }
    if (ai >= 0) {
      if (channelBusy)
        return false;
      activeIsProbe = false;
      active = acks[ai].f;
      int known = find(active.key);
      if (me == MOTHER || (known >= 0 && entries[known].motherConfirmed)) {
        active.flags |= MOTHER_KNOWN;
        uint8_t proof = me == MOTHER ? 0 : entries[known].receiptHop + 1;
        active.hop = proof > MAX_HOPS ? MAX_HOPS : proof;
      }
      activeAck = ai;
      activeIndex = -1;
      transmitting = true;
      stats.ackTxStarted++;
      out = active;
      return true;
    }
    if (!due(now, quietUntil) || channelBusy)
      return false;
    // Reserve all imminent ACK slots; DATA/receipt airtime must not overlap
    // them.
    for (size_t i = 0; i < ACK_QUEUE_SIZE; i++)
      if (acks[i].used)
        return false;
    int idx = -1;
    bool receipt = false;
    for (size_t i = 0; i < TABLE_SIZE; i++) {
      Entry &e = entries[i];
      if (!e.used)
        continue;
      if (e.receiptCopies && due(now, e.receiptAt)) {
        idx = int(i);
        receipt = true;
        break;
      }
      if (e.forwardPending && due(now, e.nextAt) &&
          due(now, e.suppressedUntil)) {
        if (idx < 0 ||
            priority(e.data.event) < priority(entries[idx].data.event))
          idx = int(i);
      }
    }
    if (idx < 0)
      return false;
    Entry &e = entries[idx];
    activeIsProbe = !receipt && me == BUOY && e.probeMode && e.criticalPending;
    if (activeIsProbe)
      stats.criticalProbes++;
    active = e.data;
    active.sender = me;
    active.destination = BROADCAST;
    active.token = ++serialToken;
    if (!active.token)
      active.token = ++serialToken;
    uint32_t age = uint32_t(e.data.age) + (now - e.storedAt) / 1000;
    active.age = uint16_t(age > 65535 ? 65535 : age);
    if (receipt) {
      active.type = ACK_MOTHER;
      active.hop = me == MOTHER ? 0 : e.receiptHop + 1;
      active.ttl = me == MOTHER ? MAX_HOPS : e.receiptTtl - 1;
    } else {
      active.type = DATA;
      if (me != BUOY) {
        if (!e.data.ttl) {
          e.forwardPending = false;
          return false;
        }
        active.hop = e.data.hop + 1;
        active.ttl = e.data.ttl - 1;
      }
      e.lastToken = active.token;
      e.sent = true;
      e.lastForwardAt = now;
    }
    activeIndex = idx;
    activeAck = -1;
    transmitting = true;
    out = active;
    return true;
  }
  // Control TX occupies the radio, unlike an OLED update. Protect both
  // incoming ACK slots and pending outbound mesh work for its full airtime.
  bool controlAllowed(uint32_t now, uint32_t budget) const {
    if (transmitting || !due(now, quietUntil))
      return false;
    for (size_t i = 0; i < ACK_QUEUE_SIZE; ++i)
      if (acks[i].used)
        return false;
    for (size_t i = 0; i < TABLE_SIZE; ++i) {
      const Entry &e = entries[i];
      if (!e.used)
        continue;
      if (e.receiptCopies && int32_t(e.receiptAt - now) <= int32_t(budget))
        return false;
      if (e.forwardPending && int32_t(e.nextAt - now) <= int32_t(budget) &&
          int32_t(e.suppressedUntil - now) <= int32_t(budget))
        return false;
    }
    return true;
  }
  bool uiAllowed(uint32_t now, uint32_t budget) const {
    if (transmitting)
      return false;
    for (size_t i = 0; i < ACK_QUEUE_SIZE; i++)
      if (acks[i].used && int32_t(acks[i].dueAt - now) <= int32_t(budget))
        return false;
    return true;
  }
  void txFinished(uint32_t now, bool ok) {
    if (!transmitting)
      return;
    stats.tx++;
    if (!ok)
      stats.txErrors++;
    if (activeAck >= 0) {
      if (ok)
        stats.ackTxDone++;
      acks[activeAck].used = false;
    }
    if (activeIndex >= 0 && entries[activeIndex].used) {
      Entry &e = entries[activeIndex];
      if (active.type == ACK_MOTHER) {
        if (e.receiptCopies)
          e.receiptCopies--;
        e.receiptAt = now + 7000 + randomN(4000);
      } else {
        if (e.retryCount < 255)
          e.retryCount++;
        reserve(now, ACK_RESERVE_MS);
        e.nextAt = now + ACK_RESERVE_MS + 1500 + randomN(3500);
        if (me == BUOY && e.criticalPending &&
            (e.probeMode || e.retryCount >= MAX_ATTEMPTS)) {
          scheduleProbe(e, now);
        } else if (e.retryCount >= MAX_ATTEMPTS) {
          if ((e.data.event == ALERT || e.data.event == FIRST_FIX) &&
              !e.motherConfirmed) {
            e.nextAt = now + QUIET_RETRY_MS;
          } else
            e.forwardPending = false;
        }
      }
    }
    transmitting = false;
    activeIndex = -1;
    activeAck = -1;
  }

private:
  uint32_t rng;
  uint16_t serialToken;
  int activeIndex, activeAck;
  static bool criticalEvent(uint8_t event) {
    return event == ALERT || event == FIRST_FIX;
  }
  void scheduleProbe(Entry &e, uint32_t now) {
    e.probeMode = true;
    e.forwardPending = false;
    e.probeAt = now + PROBE_MIN_MS + randomN(PROBE_JITTER_MS + 1);
  }
  bool sessionHasFirst(const Key &key) const {
    for (size_t i = 0; i < TABLE_SIZE; i++)
      if (entries[i].used && entries[i].data.key.source == key.source &&
          entries[i].data.key.session == key.session &&
          entries[i].data.event == FIRST_FIX)
        return true;
    return false;
  }
  static uint8_t priority(uint8_t event) {
    return event == FIRST_FIX  ? 0
           : event == ALERT    ? 1
           : event == POSITION ? 2
                               : 3;
  }
  uint32_t dataBackoff(uint8_t sender) {
    // R1 priority applies only to duplicate DIRECT buoy receptions.
    if (sender == BUOY && me == R2)
      return 4200 + randomN(2000);
    return 500 + randomN(1800);
  }
  void initEntry(int idx, const Frame &f, uint32_t now) {
    Entry &e = entries[idx];
    memset(&e, 0, sizeof(e));
    e.used = e.localReceived = true;
    e.data = f;
    e.createdAt = e.storedAt = e.lastHeardAt = e.workStartedAt = now;
    e.criticalPending =
        (me == BUOY && f.sender == BUOY && criticalEvent(f.event));
    e.nextAt = e.suppressedUntil = e.receiptAt = now;
    // FIRST_FIX also contains SOS; stop retrying an older no-GPS ALERT.
    // Keep its cache entry so a lost ACK can still be answered.
    if (f.event == FIRST_FIX)
      for (size_t i = 0; i < TABLE_SIZE; i++) {
        Entry &old = entries[i];
        if (int(i) != idx && old.used && old.data.key.source == f.key.source &&
            old.data.key.session == f.key.session && old.data.event == ALERT) {
          old.forwardPending = false;
          old.criticalPending = false;
          old.probeMode = false;
        }
      }
  }
  int allocate(uint32_t now) {
    for (size_t i = 0; i < TABLE_SIZE; i++)
      if (!entries[i].used)
        return int(i);
    int old = -1;
    uint32_t age = 0;
    for (size_t i = 0; i < TABLE_SIZE; i++) {
      const Entry &e = entries[i];
      if (int(i) == activeIndex || e.forwardPending || e.receiptCopies ||
          e.criticalPending)
        continue;
      uint32_t a = now - e.createdAt;
      if (old < 0 || a > age) {
        old = int(i);
        age = a;
      }
    }
    return old;
  }
  void expire(uint32_t now) {
    for (size_t i = 0; i < TABLE_SIZE; i++) {
      Entry &e = entries[i];
      if (!e.used || int(i) == activeIndex)
        continue;
      if (me == BUOY && e.criticalPending && !e.motherConfirmed) {
        // Keep the current emergency anchor even after 5/15 minutes or
        // ACK_NEXT. It is released by Mother knowledge or replaced by
        // FIRST_FIX.
        if (e.probeMode && due(now, e.probeAt)) {
          e.forwardPending = true;
          e.nextAt = now;
          e.suppressedUntil = now;
        }
        continue;
      }
      if (now - e.workStartedAt >= WORK_MS && e.forwardPending) {
        e.forwardPending = false;
        stats.workExpired++;
      }
      if (e.forwardPending && e.retryCount >= MAX_ATTEMPTS &&
          due(now, e.nextAt))
        e.retryCount = 0;
      if (now - e.createdAt >= CACHE_MS && !e.receiptCopies &&
          !e.forwardPending)
        e.used = false;
    }
  }
  void scheduleAck(const Frame &f, uint32_t now) {
    int free = -1;
    for (size_t i = 0; i < ACK_QUEUE_SIZE; i++) {
      if (acks[i].used && same(acks[i].f.key, f.key) &&
          acks[i].f.destination == f.sender && acks[i].f.token == f.token)
        return;
      if (!acks[i].used && free < 0)
        free = int(i);
    }
    if (free < 0) {
      stats.ackQueueFull++;
      return;
    }
    AckJob &j = acks[free];
    memset(&j, 0, sizeof(j));
    j.used = true;
    j.f.type = ACK_NEXT;
    j.f.sender = me;
    j.f.destination = f.sender;
    j.f.key = f.key;
    j.f.token = f.token;
    j.dueAt = now + (me == MOTHER ? 200 : me == R1 ? 2100 : 4000);
    j.expires = j.dueAt + 300;
    stats.ackScheduled++;
  }
  void learnMother(Entry &e, uint8_t proofHop, uint32_t now) {
    e.motherConfirmed = true;
    e.forwardPending = false;
    e.criticalPending = false;
    e.probeMode = false;
    const bool firstReceipt = !e.receiptSeen;
    const bool renewedReceipt =
        criticalEvent(e.data.event) && e.receiptSeen && !e.receiptCopies &&
        proofHop <= e.receiptHop &&
        now - e.lastReceiptArmAt >= RECEIPT_REARM_MS;
    if (firstReceipt || renewedReceipt) {
      e.receiptSeen = true;
      e.receiptHop = proofHop;
      e.receiptTtl = MAX_HOPS - proofHop;
      if (rescue(me) && me != MOTHER && proofHop < MAX_HOPS) {
        e.receiptCopies = 2;
        e.receiptAt = now + 1500 + randomN(2000);
        e.lastReceiptArmAt = now;
        if (renewedReceipt)
          stats.receiptRearms++;
      }
    }
  }
  void confirmMother(Entry &e, uint32_t now) {
    e.motherConfirmed = true;
    e.forwardPending = false;
    e.criticalPending = false;
    e.probeMode = false;
    const bool firstReceipt = !e.receiptSeen;
    const bool renewedReceipt = criticalEvent(e.data.event) && e.receiptSeen &&
                                !e.receiptCopies &&
                                now - e.lastReceiptArmAt >= RECEIPT_REARM_MS;
    if (firstReceipt || renewedReceipt) {
      e.receiptSeen = true;
      e.receiptCopies = 2;
      e.receiptAt = now + 500 + randomN(700);
      e.lastReceiptArmAt = now;
      e.receiptHop = 0;
      e.receiptTtl = MAX_HOPS;
      if (renewedReceipt)
        stats.receiptRearms++;
    }
  }
  void handleAck(const Frame &f, uint32_t now) {
    int idx = find(f.key);
    if (idx < 0) {
      lastAckMatchResult = ACK_REJECT_KEY;
      stats.ackRejected++;
      return;
    }
    Entry &e = entries[idx];
    lastAckExpectedToken = e.lastToken;
    if (f.destination != me)
      lastAckMatchResult = ACK_REJECT_DEST;
    else if (!e.sent)
      lastAckMatchResult = ACK_REJECT_LATE;
    else if (f.token != e.lastToken)
      lastAckMatchResult = ACK_REJECT_TOKEN;
    else
      lastAckMatchResult = ACK_MATCH_YES;
    if (lastAckMatchResult == ACK_MATCH_YES)
      stats.ackMatched++;
    else
      stats.ackRejected++;
    // Legacy ACK_NEXT is only a one-hop confirmation. Never interpret
    // sender==MOTHER or the legacy MOTHER_KNOWN bit as proof that the
    // destination received the critical DATA. Only a properly decoded
    // ACK_MOTHER (type 3) may set motherConfirmed.
    if (f.destination == me && e.sent && f.token == e.lastToken) {
      e.nextHopConfirmed = true;
      if (me == BUOY) {
        e.forwardPending = false;
        if (e.criticalPending && !e.motherConfirmed && !e.probeMode)
          scheduleProbe(e, now);
      } else if (!e.motherConfirmed) {
        e.suppressedUntil = now + SUPPRESS_MS;
        e.nextAt = e.suppressedUntil + randomN(1500);
      }
    } else if (me != BUOY && e.forwardPending && !e.motherConfirmed) {
      // Keep responsibility bounded: hearing a peer ACK is not Mother delivery.
      // Do not suppress if the ACK is addressed TO the buoy and this is already
      // a peer-derived packet waiting to carry the next hop.
      if (f.destination != BUOY || e.data.sender == BUOY)
        e.suppressedUntil = now + SUPPRESS_MS;
    }
  }
};
} // namespace sf8
#endif
