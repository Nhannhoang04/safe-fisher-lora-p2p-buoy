#ifndef SAFE_FISHER_ADAPTIVE_CONTROL_PLANE_H
#define SAFE_FISHER_ADAPTIVE_CONTROL_PLANE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Fixed-memory adaptive-SF control plane. It is deliberately independent of
// Arduino and the radio drivers so every state transition can be host-tested.
namespace sfcontrol {

static const uint8_t CONTROL_MAGIC = 0xD9;
static const uint8_t CONTROL_VERSION = 5;
static const size_t CONTROL_LEN = 48;
static const uint8_t REQUIRED_MASK = 0x0F;
static const uint8_t MAX_CONTROL_HOPS = 3;
static const uint8_t TX_QUEUE_SIZE = 16;
static const uint8_t SEEN_CACHE_SIZE = 24;
// SF12 airtime is long. Each node gets a deterministic startup slot and then
// publishes one report every two minutes. A report becomes stale after two
// missed cycles plus scheduling/forwarding margin.
static const uint32_t REPORT_INTERVAL_MS = 120000UL;
static const uint32_t REPORT_FRESH_MS = 180000UL;
static const uint32_t REPORT_STALE_MS = 270000UL;
static const uint32_t FIRST_REPORT_DELAY_MS = 15000UL;
// A three-hop 48-byte flood at SF12 can approach twelve seconds including
// relay backoff, so keep a full 15-second guard between node origins.
static const uint32_t REPORT_SLOT_MS = 30000UL;
static const uint32_t TRANSACTION_TIMEOUT_MS = 90000UL;
static const uint32_t ACTIVATE_DELAY_MS = 12000UL;
static const uint32_t FALLBACK_DELAY_MS = 3500UL;
static const uint8_t REQUIRED_GOOD_WINDOWS = 3;

enum MessageType : uint8_t {
  QUALITY_REPORT = 1,
  PROPOSE = 2,
  VOTE = 3,
  COMMIT = 4,
  COMMIT_ACK = 5,
  ACTIVATE = 6,
  FALLBACK = 7
};

enum Quality : uint8_t { LEARNING = 0, GOOD = 1, FAIR = 2, BAD = 3 };

enum ControlHealth : uint8_t {
  CONTROL_LEARNING = 0,
  CONTROL_OK = 1,
  CONTROL_WARN = 2,
  CONTROL_BAD = 3
};

enum State : uint8_t {
  STATE_LEARNING = 0,
  STATE_STABLE = 1,
  STATE_VOTING = 2,
  STATE_ARMED = 3,
  STATE_TRANSITION = 4,
  STATE_FALLBACK = 5
};

enum Reason : uint8_t {
  REASON_NONE = 0,
  REASON_WEAK_QUALITY = 1,
  REASON_NOT_ENOUGH_SAMPLES = 2,
  REASON_STALE_MEMBER = 3,
  REASON_SOS_ACTIVE = 4,
  REASON_UNSUPPORTED_TARGET = 5,
  REASON_EPOCH_MISMATCH = 6,
  REASON_NACK = 7,
  REASON_TIMEOUT = 8,
  REASON_OPERATOR = 9
};

struct QualitySample {
  uint8_t ackMode;
  uint8_t quality;
  uint8_t recommendedSf;
  uint16_t pdrPermille;
  int16_t avgSnr10;
  int8_t minSnr;
  uint8_t ackSamples;
  uint16_t ackPermille;
  uint32_t retries;
  uint32_t ackTimeouts;
  uint32_t evidenceSequence;
  uint16_t metricsAgeSec;
};

struct ControlFrame {
  uint8_t ackMode;
  uint8_t type;
  uint8_t origin;
  uint8_t sender;
  uint8_t hop;
  uint8_t ttl;
  uint8_t memberMask;
  uint8_t currentSf;
  uint8_t targetSf;
  uint8_t quality;
  uint8_t reason;
  uint8_t voteYes;
  uint8_t goodWindows;
  uint16_t messageId;
  uint32_t epoch;
  uint32_t evidenceSequence;
  uint16_t metricsAgeSec;
  uint16_t pdrPermille;
  int16_t avgSnr10;
  int8_t minSnr;
  uint8_t ackSamples;
  uint16_t ackPermille;
  uint32_t retries;
  uint32_t ackTimeouts;
  uint16_t activationDelaySec;
  // Random per-boot identity. Message IDs and evidence counters restart after
  // reset, so they are not sufficient to distinguish a new report session.
  uint32_t bootId;
};

struct MemberReport {
  bool seen;
  uint32_t receivedAt;
  ControlFrame frame;
};

struct Snapshot {
  uint8_t state;
  uint8_t currentSf;
  uint8_t targetSf;
  uint8_t networkQuality;
  uint8_t controlHealth;
  uint8_t seenMask;
  uint8_t goodMask;
  uint8_t learningMask;
  uint8_t fairMask;
  uint8_t badMask;
  uint8_t staleMask;
  uint8_t votesMask;
  uint8_t commitAckMask;
  uint8_t lastReason;
  uint32_t epoch;
  bool sosActive;
  bool switchingEnabled;
  bool readyForSf9;
  bool phyChangePending;
};

inline uint8_t memberBit(uint8_t node) {
  return node == 0x01 ? 0x01
         : node == 0x21 ? 0x02
         : node == 0x22 ? 0x04
         : node == 0xF0 ? 0x08
                        : 0;
}

inline int memberIndex(uint8_t node) {
  return node == 0x01 ? 0 : node == 0x21 ? 1 : node == 0x22 ? 2
                                      : node == 0xF0   ? 3
                                                       : -1;
}

inline void put16(uint8_t *p, uint16_t v) {
  p[0] = uint8_t(v);
  p[1] = uint8_t(v >> 8);
}

inline void put32(uint8_t *p, uint32_t v) {
  for (uint8_t i = 0; i < 4; ++i)
    p[i] = uint8_t(v >> (8 * i));
}

inline uint16_t get16(const uint8_t *p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

inline uint32_t get32(const uint8_t *p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
         (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

inline bool supportedSf(uint8_t sf) { return sf == 7 || sf == 9 || sf == 12; }

inline size_t encode(const ControlFrame &f, uint8_t *p) {
  memset(p, 0, CONTROL_LEN);
  p[0] = CONTROL_MAGIC;
  p[1] = CONTROL_VERSION;
  p[2] = f.type;
  p[3] = f.origin;
  p[4] = f.sender;
  p[5] = f.hop;
  p[6] = f.ttl;
  p[7] = f.memberMask;
  p[8] = f.currentSf;
  p[9] = f.targetSf;
  p[10] = f.quality;
  p[11] = f.reason;
  p[12] = f.voteYes;
  p[13] = f.goodWindows;
  put16(p + 14, f.messageId);
  put32(p + 16, f.epoch);
  put32(p + 20, f.evidenceSequence);
  put16(p + 24, f.metricsAgeSec);
  put16(p + 26, f.pdrPermille);
  put16(p + 28, uint16_t(f.avgSnr10));
  p[30] = uint8_t(f.minSnr);
  // Byte 31 was reserved in control protocol v1. Older firmware sends zero,
  // so carrying ACK sample count here remains wire-compatible.
  p[31] = f.ackSamples;
  put16(p + 32, f.ackPermille);
  put32(p + 34, f.retries);
  put32(p + 38, f.ackTimeouts);
  // QUALITY_REPORT has no activation delay; identify its ACK evidence instead.
  put16(p + 42, f.type == QUALITY_REPORT ? f.ackMode : f.activationDelaySec);
  put32(p + 44, f.bootId);
  return CONTROL_LEN;
}

inline bool decode(const uint8_t *p, size_t n, ControlFrame &f) {
  if (n != CONTROL_LEN || p[0] != CONTROL_MAGIC ||
      p[1] != CONTROL_VERSION || p[2] < QUALITY_REPORT ||
      p[2] > FALLBACK)
    return false;
  memset(&f, 0, sizeof(f));
  f.type = p[2];
  f.origin = p[3];
  f.sender = p[4];
  f.hop = p[5];
  f.ttl = p[6];
  f.memberMask = p[7];
  f.currentSf = p[8];
  f.targetSf = p[9];
  f.quality = p[10];
  f.reason = p[11];
  f.voteYes = p[12];
  f.goodWindows = p[13];
  f.messageId = get16(p + 14);
  f.epoch = get32(p + 16);
  f.evidenceSequence = get32(p + 20);
  f.metricsAgeSec = get16(p + 24);
  f.pdrPermille = get16(p + 26);
  f.avgSnr10 = int16_t(get16(p + 28));
  f.minSnr = int8_t(p[30]);
  f.ackSamples = p[31];
  f.ackPermille = get16(p + 32);
  f.retries = get32(p + 34);
  f.ackTimeouts = get32(p + 38);
  if (f.type == QUALITY_REPORT) {
    if (get16(p + 42) > 1)
      return false;
    f.ackMode = uint8_t(get16(p + 42));
  } else {
    f.activationDelaySec = get16(p + 42);
  }
  f.bootId = get32(p + 44);
  if (!memberBit(f.origin) || !memberBit(f.sender) ||
      f.memberMask != REQUIRED_MASK || f.hop > MAX_CONTROL_HOPS ||
      f.ttl > MAX_CONTROL_HOPS || f.hop + f.ttl != MAX_CONTROL_HOPS ||
      !supportedSf(f.currentSf) || !supportedSf(f.targetSf) ||
      f.quality > BAD || f.voteYes > (f.type == QUALITY_REPORT ? 0 : 1) ||
      f.pdrPermille > 1000 || f.ackPermille > 1000 || f.ackSamples > 32 ||
      !f.bootId)
    return false;
  return true;
}

class AdaptiveControlPlane {
public:
  explicit AdaptiveControlPlane(uint8_t nodeId)
      : node(nodeId), mother(nodeId == 0xF0) {
    reset();
  }

  void reset() {
    state = STATE_LEARNING;
    currentSf = targetSf = requestedSf = 12;
    epoch = transactionStartedAt = switchAt = 0;
    nextQualityAt = lastLocalEvidence = 0;
    localGoodWindows = votesMask = commitAckMask = 0;
    lastReason = REASON_NONE;
    switchingEnabled = qualityScheduleStarted = false;
    sosActive = phyChangePending = false;
    localBootId = 0x53460000UL | uint32_t(node);
    nextMessageId = uint16_t(localBootId);
    memset(&local, 0, sizeof(local));
    local.quality = LEARNING;
    local.recommendedSf = 12;
    memset(reports, 0, sizeof(reports));
    memset(txQueue, 0, sizeof(txQueue));
    memset(seen, 0, sizeof(seen));
    memset(retiredBootIds, 0, sizeof(retiredBootIds));
    memset(retiredBootCursor, 0, sizeof(retiredBootCursor));
    seenCursor = 0;
    queueDrops = 0;
  }

  void setSwitchingEnabled(bool enabled) { switchingEnabled = enabled; }
  void setBootId(uint32_t id) {
    localBootId = id ? id : (0x53460000UL | uint32_t(node));
    nextMessageId = uint16_t(localBootId);
  }
  uint32_t queueDropCount() const { return queueDrops; }

  void setCurrentSf(uint8_t sf) {
    if (supportedSf(sf)) {
      currentSf = targetSf = requestedSf = sf;
      phyChangePending = false;
      state = STATE_STABLE;
    }
  }

  void setSosActive(bool active, uint32_t now) {
    sosActive = active;
    if (active && (currentSf < 12 || state == STATE_VOTING ||
                   state == STATE_ARMED || state == STATE_TRANSITION))
      startFallback(REASON_SOS_ACTIVE, now, true);
  }

  void updateLocal(const QualitySample &sample, uint32_t now) {
    if (sample.evidenceSequence != lastLocalEvidence) {
      lastLocalEvidence = sample.evidenceSequence;
      if (sample.quality == GOOD) {
        if (localGoodWindows < 255)
          ++localGoodWindows;
      } else {
        localGoodWindows = 0;
      }
    }
    local = sample;
    storeLocalReport(now);
    if (currentSf < 12 && sample.quality == BAD)
      startFallback(REASON_WEAK_QUALITY, now, true);
  }

  bool publishQuality(uint32_t now) {
    if (!qualityScheduleStarted) {
      qualityScheduleStarted = true;
      int index = memberIndex(node);
      nextQualityAt = now + FIRST_REPORT_DELAY_MS +
                      uint32_t(index < 0 ? 0 : index) * REPORT_SLOT_MS;
      return false;
    }
    if (int32_t(now - nextQualityAt) < 0)
      return false;
    nextQualityAt = now + REPORT_INTERVAL_MS;
    ControlFrame f = baseFrame(QUALITY_REPORT);
    fillQuality(f);
    // A QUALITY_REPORT is periodic and will be refreshed. One flooded copy is
    // enough; duplicate copies would consume excessive SF12 airtime.
    queueOrigin(f, now, 1);
    return true;
  }

  uint8_t networkQuality(uint32_t now) const {
    bool learning = false;
    bool fair = false;
    for (uint8_t i = 0; i < 4; ++i) {
      const MemberReport &r = reports[i];
      if (!r.seen) {
        learning = true;
        continue;
      }
      // A once-seen member that stops reporting is unsafe even when its last
      // report was LEARNING. Staleness therefore takes precedence.
      if (reportAgeMs(r, now) >= REPORT_STALE_MS)
        return BAD;
      if (r.frame.quality == LEARNING) {
        learning = true;
        continue;
      }
      if (r.frame.quality == BAD)
        return BAD;
      if (r.frame.quality != GOOD ||
          r.frame.goodWindows < REQUIRED_GOOD_WINDOWS)
        fair = true;
    }
    if (learning)
      return LEARNING;
    return fair ? FAIR : GOOD;
  }

  uint8_t getControlHealth(uint32_t now) const {
    bool unseen = false;
    bool warning = false;
    for (uint8_t i = 0; i < 4; ++i) {
      const MemberReport &r = reports[i];
      if (!r.seen) {
        unseen = true;
        continue;
      }
      const uint32_t age = reportAgeMs(r, now);
      if (age >= REPORT_STALE_MS)
        return CONTROL_BAD;
      if (age >= REPORT_FRESH_MS)
        warning = true;
    }
    if (unseen)
      return CONTROL_LEARNING;
    return warning ? CONTROL_WARN : CONTROL_OK;
  }

  bool isReadyForSf9(uint32_t now) const {
    if (!mother || currentSf != 12 || sosActive ||
        networkQuality(now) != GOOD || getControlHealth(now) != CONTROL_OK)
      return false;
    for (uint8_t i = 0; i < 4; ++i)
      if (!reports[i].seen || reports[i].frame.targetSf > 9)
        return false;
    return true;
  }

  bool beginProposal(uint8_t target, uint32_t now) {
    if (!mother || !switchingEnabled || sosActive ||
        networkQuality(now) != GOOD || getControlHealth(now) != CONTROL_OK ||
        !validDownshift(target))
      return false;
    for (uint8_t i = 0; i < 4; ++i)
      if (reports[i].frame.targetSf > target)
        return false;
    ++epoch;
    if (!epoch)
      ++epoch;
    targetSf = target;
    state = STATE_VOTING;
    transactionStartedAt = now;
    votesMask = memberBit(node);
    commitAckMask = 0;
    lastReason = REASON_NONE;
    ControlFrame f = baseFrame(PROPOSE);
    queueOrigin(f, now, 3);
    return true;
  }

  bool receive(const ControlFrame &incoming, uint32_t now) {
    if (!validSemantic(incoming) || wasSeen(incoming))
      return false;
    remember(incoming);
    if (incoming.origin != node)
      forward(incoming, now);
    if (incoming.type == QUALITY_REPORT) {
      storeReport(incoming, now);
      return true;
    }
    if (incoming.type == FALLBACK) {
      startFallback(Reason(incoming.reason), now, false);
      return true;
    }
    if (incoming.origin == 0xF0 && incoming.type == PROPOSE) {
      handleProposal(incoming, now);
      return true;
    }
    if (mother && incoming.type == VOTE) {
      handleVote(incoming, now);
      return true;
    }
    if (incoming.origin == 0xF0 && incoming.type == COMMIT) {
      handleCommit(incoming, now);
      return true;
    }
    if (mother && incoming.type == COMMIT_ACK) {
      handleCommitAck(incoming, now);
      return true;
    }
    if (incoming.origin == 0xF0 && incoming.type == ACTIVATE) {
      handleActivate(incoming, now);
      return true;
    }
    return true;
  }

  void tick(uint32_t now) {
    if ((state == STATE_VOTING || state == STATE_ARMED) &&
        uint32_t(now - transactionStartedAt) >= TRANSACTION_TIMEOUT_MS) {
      startFallback(REASON_TIMEOUT, now, true);
    }
    if (currentSf < 12 && reportsStale(now))
      startFallback(REASON_STALE_MEMBER, now, true);
    if ((state == STATE_TRANSITION || state == STATE_FALLBACK) &&
        !phyChangePending && int32_t(now - switchAt) >= 0) {
      requestedSf = state == STATE_FALLBACK ? 12 : targetSf;
      phyChangePending = requestedSf != currentSf;
      if (!phyChangePending)
        state = STATE_STABLE;
    }
  }

  bool poll(uint32_t now, ControlFrame &out) {
    int selected = -1;
    for (uint8_t i = 0; i < TX_QUEUE_SIZE; ++i)
      if (txQueue[i].used && int32_t(now - txQueue[i].dueAt) >= 0 &&
          (selected < 0 ||
           int32_t(txQueue[i].dueAt - txQueue[selected].dueAt) < 0))
        selected = i;
    if (selected < 0)
      return false;
    out = txQueue[selected].frame;
    txQueue[selected].used = false;
    return true;
  }

  bool hasPendingPhyChange() const { return phyChangePending; }
  uint8_t pendingSf() const { return requestedSf; }

  void confirmPhyApplied(uint8_t sf) {
    if (!phyChangePending || sf != requestedSf || !supportedSf(sf))
      return;
    currentSf = targetSf = sf;
    phyChangePending = false;
    state = STATE_STABLE;
    votesMask = commitAckMask = 0;
  }

  Snapshot snapshot(uint32_t now) const {
    Snapshot s = {};
    s.state = state;
    s.currentSf = currentSf;
    s.targetSf = targetSf;
    s.networkQuality = networkQuality(now);
    s.controlHealth = getControlHealth(now);
    s.votesMask = votesMask;
    s.commitAckMask = commitAckMask;
    s.lastReason = lastReason;
    s.epoch = epoch;
    s.sosActive = sosActive;
    s.switchingEnabled = switchingEnabled;
    s.readyForSf9 = isReadyForSf9(now);
    s.phyChangePending = phyChangePending;
    for (uint8_t i = 0; i < 4; ++i) {
      const uint8_t bit = uint8_t(1U << i);
      const MemberReport &r = reports[i];
      if (!r.seen) {
        s.learningMask |= bit;
        continue;
      }
      s.seenMask |= bit;
      if (reportAgeMs(r, now) >= REPORT_STALE_MS) {
        s.staleMask |= bit;
      } else if (r.frame.quality == LEARNING) {
        s.learningMask |= bit;
      } else if (r.frame.quality == BAD) {
        s.badMask |= bit;
      } else if (r.frame.quality == GOOD &&
                 r.frame.goodWindows >= REQUIRED_GOOD_WINDOWS) {
        s.goodMask |= bit;
      } else {
        // Includes explicit FAIR and GOOD reports still inside hysteresis.
        s.fairMask |= bit;
      }
    }
    return s;
  }

  const MemberReport &member(uint8_t index) const { return reports[index]; }

private:
  struct TxJob {
    bool used;
    uint32_t dueAt;
    ControlFrame frame;
  };
  struct SeenKey {
    bool used;
    uint8_t origin, type, variant;
    uint16_t messageId;
    uint32_t epoch;
    uint32_t bootId;
  };

  uint8_t node;
  bool mother;
  uint8_t state, currentSf, targetSf, requestedSf;
  uint32_t epoch, transactionStartedAt, switchAt, nextQualityAt;
  uint32_t lastLocalEvidence;
  uint8_t localGoodWindows, votesMask, commitAckMask, lastReason;
  bool switchingEnabled, qualityScheduleStarted, sosActive, phyChangePending;
  uint16_t nextMessageId;
  uint32_t localBootId;
  QualitySample local;
  MemberReport reports[4];
  TxJob txQueue[TX_QUEUE_SIZE];
  SeenKey seen[SEEN_CACHE_SIZE];
  // Remember the two most recently retired sessions for every member. This
  // prevents a delayed packet from an older boot replacing a fresh report.
  uint32_t retiredBootIds[4][2];
  uint8_t retiredBootCursor[4];
  uint8_t seenCursor;
  uint32_t queueDrops;

  bool validDownshift(uint8_t target) const {
    return (currentSf == 12 && target == 9) ||
           (currentSf == 9 && target == 7);
  }

  bool validSemantic(const ControlFrame &f) const {
    return memberBit(f.origin) && memberBit(f.sender) &&
           f.memberMask == REQUIRED_MASK && supportedSf(f.currentSf) &&
           supportedSf(f.targetSf) && f.type >= QUALITY_REPORT &&
           f.type <= FALLBACK;
  }

  ControlFrame baseFrame(uint8_t type) {
    ControlFrame f = {};
    f.type = type;
    f.origin = f.sender = node;
    f.ttl = MAX_CONTROL_HOPS;
    f.memberMask = REQUIRED_MASK;
    f.currentSf = currentSf;
    f.targetSf = targetSf;
    f.quality = local.quality;
    f.goodWindows = localGoodWindows;
    f.epoch = epoch;
    f.bootId = localBootId;
    f.messageId = ++nextMessageId;
    if (!f.messageId)
      f.messageId = ++nextMessageId;
    return f;
  }

  void fillQuality(ControlFrame &f) const {
    f.ackMode = local.ackMode;
    f.targetSf = local.recommendedSf;
    f.evidenceSequence = local.evidenceSequence;
    f.metricsAgeSec = local.metricsAgeSec;
    f.pdrPermille = local.pdrPermille;
    f.avgSnr10 = local.avgSnr10;
    f.minSnr = local.minSnr;
    f.ackSamples = local.ackSamples;
    f.ackPermille = local.ackPermille;
    f.retries = local.retries;
    f.ackTimeouts = local.ackTimeouts;
  }

  bool enqueue(const ControlFrame &f, uint32_t dueAt) {
    // QUALITY_REPORT is periodic state, not an event. If RF is busy, replace
    // an older queued copy from the same boot instead of transmitting stale
    // telemetry later and adding more SF12 congestion.
    if (f.type == QUALITY_REPORT) {
      for (uint8_t i = 0; i < TX_QUEUE_SIZE; ++i)
        if (txQueue[i].used && txQueue[i].frame.type == QUALITY_REPORT &&
            txQueue[i].frame.origin == f.origin &&
            txQueue[i].frame.bootId == f.bootId) {
          txQueue[i].dueAt = dueAt;
          txQueue[i].frame = f;
          return true;
        }
    }
    for (uint8_t i = 0; i < TX_QUEUE_SIZE; ++i)
      if (!txQueue[i].used) {
        txQueue[i].used = true;
        txQueue[i].dueAt = dueAt;
        txQueue[i].frame = f;
        return true;
      }
    if (queueDrops != UINT32_MAX)
      ++queueDrops;
    return false;
  }

  void queueOrigin(ControlFrame f, uint32_t now, uint8_t copies) {
    for (uint8_t i = 0; i < copies; ++i) {
      if (i) {
        f.messageId = ++nextMessageId;
        if (!f.messageId)
          f.messageId = ++nextMessageId;
      }
      enqueue(f, now + uint32_t(i) * 1600UL);
    }
  }

  void forward(const ControlFrame &incoming, uint32_t now) {
    if (mother && incoming.type == QUALITY_REPORT) {
      // Mother is the sink for routine telemetry. Do not turn every report
      // into a return flood: SOS/DATA ACK remains reliable independently,
      // while transition messages retain their strict confirmations.
      return;
    }
    if (!incoming.ttl)
      return;
    ControlFrame f = incoming;
    f.sender = node;
    ++f.hop;
    --f.ttl;
    uint8_t slot = uint8_t(memberIndex(node));
    // Leave a full SF12 frame between nominal forwarding slots.
    enqueue(f, now + 450UL + uint32_t(slot) *
                   (f.type == QUALITY_REPORT ? 2800UL : 310UL) +
                   uint32_t(f.hop) * 170UL);
  }

  bool wasSeen(const ControlFrame &f) const {
    const uint8_t variant = 0;
    for (uint8_t i = 0; i < SEEN_CACHE_SIZE; ++i)
      if (seen[i].used && seen[i].origin == f.origin &&
          seen[i].type == f.type && seen[i].messageId == f.messageId &&
          seen[i].epoch == f.epoch && seen[i].variant == variant &&
          seen[i].bootId == f.bootId)
        return true;
    return false;
  }

  void remember(const ControlFrame &f) {
    SeenKey &k = seen[seenCursor++ % SEEN_CACHE_SIZE];
    k.used = true;
    k.origin = f.origin;
    k.type = f.type;
    k.variant = 0;
    k.messageId = f.messageId;
    k.epoch = f.epoch;
    k.bootId = f.bootId;
  }

  void storeLocalReport(uint32_t now) {
    int index = memberIndex(node);
    if (index < 0)
      return;
    // This cached view is not transmitted, so it must not consume wire message
    // IDs every loop iteration.
    ControlFrame f = {};
    f.type = QUALITY_REPORT;
    f.origin = f.sender = node;
    f.ttl = MAX_CONTROL_HOPS;
    f.memberMask = REQUIRED_MASK;
    f.currentSf = currentSf;
    f.targetSf = local.recommendedSf;
    f.quality = local.quality;
    f.goodWindows = localGoodWindows;
    f.epoch = epoch;
    f.bootId = localBootId;
    fillQuality(f);
    reports[index].seen = true;
    reports[index].receivedAt = now;
    reports[index].frame = f;
  }

  void storeReport(const ControlFrame &f, uint32_t now) {
    int index = memberIndex(f.origin);
    if (index < 0)
      return;
    if (reports[index].seen) {
      const uint32_t activeBoot = reports[index].frame.bootId;
      if (f.bootId == activeBoot) {
        if (int32_t(f.evidenceSequence -
                    reports[index].frame.evidenceSequence) < 0)
          return;
      } else {
        // A report from a retired boot is delayed traffic, not another reboot.
        for (uint8_t i = 0; i < 2; ++i)
          if (retiredBootIds[index][i] == f.bootId)
            return;
        retiredBootIds[index][retiredBootCursor[index]++ % 2] = activeBoot;
      }
    }
    reports[index].seen = true;
    reports[index].receivedAt = now;
    reports[index].frame = f;
  }

  bool reportsStale(uint32_t now) const {
    for (uint8_t i = 0; i < 4; ++i)
      if (!reports[i].seen ||
          reportAgeMs(reports[i], now) >= REPORT_STALE_MS)
        return true;
    return false;
  }

  static uint32_t reportAgeMs(const MemberReport &report, uint32_t now) {
    uint32_t transportAge = uint32_t(now - report.receivedAt);
    uint32_t metricsAge = uint32_t(report.frame.metricsAgeSec) * 1000UL;
    if (UINT32_MAX - metricsAge < transportAge)
      return UINT32_MAX;
    return metricsAge + transportAge;
  }

  uint8_t localVoteReason(uint8_t target) const {
    if (!switchingEnabled)
      return REASON_UNSUPPORTED_TARGET;
    if (sosActive)
      return REASON_SOS_ACTIVE;
    if (!validDownshift(target))
      return REASON_UNSUPPORTED_TARGET;
    if (localGoodWindows < REQUIRED_GOOD_WINDOWS)
      return REASON_NOT_ENOUGH_SAMPLES;
    if (local.quality != GOOD || local.recommendedSf > target)
      return REASON_WEAK_QUALITY;
    return REASON_NONE;
  }

  void handleProposal(const ControlFrame &f, uint32_t now) {
    if (f.epoch < epoch ||
        (f.epoch == epoch && state != STATE_VOTING))
      return;
    epoch = f.epoch;
    targetSf = f.targetSf;
    state = STATE_VOTING;
    transactionStartedAt = now;
    uint8_t reason = localVoteReason(targetSf);
    ControlFrame vote = baseFrame(VOTE);
    vote.voteYes = reason == REASON_NONE;
    vote.reason = reason;
    queueOrigin(vote, now, 3);
  }

  void handleVote(const ControlFrame &f, uint32_t now) {
    if (state != STATE_VOTING || f.epoch != epoch ||
        f.targetSf != targetSf)
      return;
    if (!f.voteYes) {
      startFallback(REASON_NACK, now, true);
      return;
    }
    votesMask |= memberBit(f.origin);
    if (votesMask == REQUIRED_MASK) {
      state = STATE_ARMED;
      transactionStartedAt = now;
      commitAckMask = memberBit(node);
      ControlFrame commit = baseFrame(COMMIT);
      queueOrigin(commit, now, 3);
    }
  }

  void handleCommit(const ControlFrame &f, uint32_t now) {
    if ((state == STATE_ARMED || state == STATE_TRANSITION) &&
        f.epoch == epoch && f.targetSf == targetSf) {
      // COMMIT is intentionally repeated. Re-ack while armed and never turn
      // an idempotent retry into a false epoch failure.
      if (state == STATE_ARMED) {
        ControlFrame ack = baseFrame(COMMIT_ACK);
        ack.voteYes = 1;
        queueOrigin(ack, now, 1);
      }
      return;
    }
    if (state != STATE_VOTING || f.epoch != epoch ||
        f.targetSf != targetSf) {
      startFallback(REASON_EPOCH_MISMATCH, now, true);
      return;
    }
    state = STATE_ARMED;
    transactionStartedAt = now;
    ControlFrame ack = baseFrame(COMMIT_ACK);
    ack.voteYes = 1;
    queueOrigin(ack, now, 3);
  }

  void handleCommitAck(const ControlFrame &f, uint32_t now) {
    if (state != STATE_ARMED || f.epoch != epoch ||
        f.targetSf != targetSf)
      return;
    commitAckMask |= memberBit(f.origin);
    if (commitAckMask == REQUIRED_MASK) {
      state = STATE_TRANSITION;
      switchAt = now + ACTIVATE_DELAY_MS;
      ControlFrame activate = baseFrame(ACTIVATE);
      activate.activationDelaySec = uint16_t(ACTIVATE_DELAY_MS / 1000UL);
      queueOrigin(activate, now, 3);
    }
  }

  void handleActivate(const ControlFrame &f, uint32_t now) {
    if (state == STATE_TRANSITION && f.epoch == epoch)
      return;
    if (state != STATE_ARMED || f.epoch != epoch ||
        f.targetSf != targetSf) {
      startFallback(REASON_EPOCH_MISMATCH, now, true);
      return;
    }
    state = STATE_TRANSITION;
    uint32_t delayMs = uint32_t(f.activationDelaySec) * 1000UL;
    switchAt = now + (delayMs ? delayMs : ACTIVATE_DELAY_MS);
  }

  void startFallback(Reason reason, uint32_t now, bool announce) {
    if (state == STATE_FALLBACK)
      return;
    lastReason = reason;
    votesMask = commitAckMask = 0;
    targetSf = 12;
    if (currentSf == 12) {
      state = STATE_STABLE;
      phyChangePending = false;
      if (announce) {
        ControlFrame fallback = baseFrame(FALLBACK);
        fallback.reason = reason;
        queueOrigin(fallback, now, 3);
      }
      return;
    }
    state = STATE_FALLBACK;
    switchAt = now + FALLBACK_DELAY_MS;
    if (announce) {
      ControlFrame fallback = baseFrame(FALLBACK);
      fallback.reason = reason;
      queueOrigin(fallback, now, 3);
    }
  }
};

inline const char *qualityName(uint8_t quality) {
  return quality == GOOD ? "GOOD"
         : quality == FAIR ? "FAIR"
         : quality == BAD  ? "BAD"
                           : "LEARNING";
}

inline const char *stateName(uint8_t state) {
  return state == STATE_STABLE       ? "STABLE"
         : state == STATE_VOTING     ? "VOTING"
         : state == STATE_ARMED      ? "ARMED"
         : state == STATE_TRANSITION ? "TRANSITION"
         : state == STATE_FALLBACK   ? "FALLBACK"
                                     : "LEARNING";
}

inline const char *controlHealthName(uint8_t health) {
  return health == CONTROL_OK ? "OK"
         : health == CONTROL_WARN ? "WARN"
         : health == CONTROL_BAD  ? "BAD"
                                  : "LEARNING";
}

} // namespace sfcontrol
#endif
