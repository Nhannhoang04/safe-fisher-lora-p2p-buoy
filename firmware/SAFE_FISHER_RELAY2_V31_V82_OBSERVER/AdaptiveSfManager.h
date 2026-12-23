#ifndef SAFE_FISHER_ADAPTIVE_SF_MANAGER_H
#define SAFE_FISHER_ADAPTIVE_SF_MANAGER_H
#include "SafeFisherConfig.h"

#include <stdint.h>
#include <string.h>

// SAFE FISHER V8.2 adaptive-SF observer.
// IMPORTANT: this file does NOT switch the radio yet.
// It only measures local quality and recommends the next common network SF.
// SafeFisherMeshV8.h remains untouched.
namespace sfadapt {

static const uint8_t OBS_WINDOW = 32;
static const uint8_t SNR_WINDOW = 16;
// A 16-sample window makes a 95% gate equivalent to requiring 16/16 ACKs.
// Keep 32 samples so one isolated loss still permits 31/32 = 96.8% once the
// window is mature, while two losses remain below the 95% SF9 gate.
static const uint8_t ACK_WINDOW = 32;
// Measured from DATA launch: allow SF12 DATA airtime plus all ACK slots.
static const uint32_t ACK_WAIT_MS = SAFE_FISHER_ACK_WAIT_MS;
// Score delivery once per immutable source packet, not once per RF attempt.
// A retry may use a new token and a later ACK_MOTHER can still prove that the
// original packet reached the coordinator.
static const uint32_t DELIVERY_WAIT_MS = 60000UL;
enum AckMode : uint8_t { ACK_NONE = 0, ACK_DATA = 1 };

// Initial conservative thresholds. These are deliberately field-tunable,
// not claims about a universal LoRa threshold.
static const uint16_t SF9_MIN_PDR_PERMILLE = 980;   // 98.0%
static const int16_t  SF9_MIN_AVG_SNR10 = 50;      // +5.0 dB
static const int8_t   SF9_MIN_SNR = 0;              // no recent sample < 0 dB
static const uint16_t SF9_MIN_ACK_PERMILLE = 950;   // 95.0%

static const uint16_t SF7_MIN_PDR_PERMILLE = 995;   // 99.5%
static const int16_t  SF7_MIN_AVG_SNR10 = 100;     // +10.0 dB
static const int8_t   SF7_MIN_SNR = 6;              // +6 dB
static const uint16_t SF7_MIN_ACK_PERMILLE = 980;   // 98.0%

static const uint8_t MIN_SOURCE_SPAN = 8;
static const uint8_t MIN_SNR_SAMPLES = 8;
static const uint8_t MIN_ACK_SAMPLES = 4;

struct Snapshot {
  uint8_t currentSf;
  uint8_t recommendedSf;
  uint8_t observedSpan;
  uint8_t observedUnique;
  uint8_t snrSamples;
  int16_t avgSnr10;
  int8_t minSnr;
  uint8_t ackSamples;
  uint8_t ackSuccesses;
  uint16_t pdrPermille;
  uint16_t ackPermille;
  uint32_t rxFrames;
  uint32_t txDataAttempts;
  uint32_t retries;
  uint32_t ackTimeouts;
  uint32_t radioTxFailures;
  uint32_t rssiInvalid;
};

class AdaptiveSfManager {
public:
  explicit AdaptiveSfManager(uint8_t nodeId = 0) : node(nodeId) { reset(); }

  void reset() {
    currentSf = 12;
    sourceSession = 0;
    maxSourceId = 0;
    seenMask = 0;
    sourceSpan = 0;
    memset(snrRing, 0, sizeof(snrRing));
    snrCount = snrPos = 0;
    memset(deliveries, 0, sizeof(deliveries));
    deliveryCursor = 0;
    ackMode = ACK_NONE;
    rxFrames = txDataAttempts = retries = ackTimeouts = 0;
    radioTxFailures = rssiInvalid = 0;
  }

  void setCurrentSf(uint8_t sf) {
    if (sf == 7 || sf == 8 || sf == 9 || sf == 12)
      currentSf = sf;
  }

  uint8_t getCurrentSf() const { return currentSf; }
  bool awaitingAck() const {
    for (uint8_t i = 0; i < ACK_WINDOW; ++i)
      if (deliveries[i].pending) return true;
    return false;
  }
  uint8_t getAckMode() const { return ackMode; }
  uint8_t ackSamplesFor(uint8_t mode) const {
    uint8_t count = 0;
    if (mode == ACK_DATA)
      for (uint8_t i = 0; i < ACK_WINDOW; ++i)
        if (deliveries[i].state >= FAILED) ++count;
    return count;
  }
  uint8_t ackSuccessesFor(uint8_t mode) const {
    uint8_t count = 0;
    if (mode == ACK_DATA)
      for (uint8_t i = 0; i < ACK_WINDOW; ++i)
        if (deliveries[i].state == CONFIRMED) ++count;
    return count;
  }

  // type: SAFE FISHER frame type (1 DATA, 2 ACK_NEXT, 3 ACK_MOTHER).
  void onRxFrame(uint8_t type, uint32_t session, uint32_t packetId,
                 int16_t rssi, int8_t snr, uint32_t now) {
    (void)now;
    rxFrames++;
    if (rssi >= 0)
      rssiInvalid++;

    // Every valid RF frame is useful for SNR observation. Keep a short rolling
    // window so field changes are reflected quickly without reacting to one
    // sample only.
    snrRing[snrPos] = snr;
    snrPos = uint8_t((snrPos + 1) % SNR_WINDOW);
    if (snrCount < SNR_WINDOW)
      snrCount++;

    // ACK_NEXT repeats the same source packet key and must not inflate source
    // delivery PDR. DATA and ACK_MOTHER both carry the full source packet.
    if (type != 2)
      observeSourcePacket(session, packetId);
  }

  void onDataTx(uint32_t session, uint32_t packetId, uint16_t token,
                uint32_t now) {
    ackMode = ACK_DATA;
    tick(now);
    txDataAttempts++;
    int index = findDelivery(session, packetId);
    if (index >= 0) {
      retries++;
    } else {
      index = deliveryCursor;
      deliveryCursor = uint8_t((deliveryCursor + 1) % ACK_WINDOW);
      deliveries[index] = Delivery{};
      deliveries[index].state = OPEN;
      deliveries[index].session = session;
      deliveries[index].id = packetId;
      deliveries[index].firstAt = now;
    }
    Delivery &d = deliveries[index];
    // A critical probe after hop confirmation is still a TX attempt, but
    // cannot turn an already proven packet into another failed sample.
    d.pending = d.state != CONFIRMED;
    d.token = token;
    d.at = now;
  }

  void onAckNext(uint32_t session, uint32_t packetId, uint16_t token,
                 uint8_t destination, uint32_t now) {
    (void)now;
    if (destination != node)
      return;
    int index = findDelivery(session, packetId);
    if (index >= 0 && deliveries[index].token == token)
      confirmDelivery(session, packetId);
  }

  // A relay rebroadcast of the same immutable key is hop-level delivery
  // evidence. Token matching is intentionally not required because each
  // forwarder owns its transmitter token; the source key is the identity.
  bool onImplicitAck(uint32_t session, uint32_t packetId, uint32_t now) {
    (void)now;
    return confirmDelivery(session, packetId);
  }

  // End-to-end Mother receipt is stronger evidence than a lost hop ACK. It
  // carries no matching transmitter token, so match the immutable source key.
  void onMotherReceipt(uint32_t session, uint32_t packetId) {
    confirmDelivery(session, packetId);
  }

  void onRadioTxFailure(uint32_t session, uint32_t packetId, uint16_t token) {
    radioTxFailures++;
    int index = findDelivery(session, packetId);
    if (index >= 0 && deliveries[index].token == token)
      deliveries[index].pending = false;
  }

  void tick(uint32_t now) {
    for (uint8_t i = 0; i < ACK_WINDOW; ++i) {
      Delivery &d = deliveries[i];
      if (d.pending && uint32_t(now - d.at) >= ACK_WAIT_MS) {
        ackTimeouts++;
        d.pending = false;
      }
      if (d.state == OPEN && uint32_t(now - d.firstAt) >= DELIVERY_WAIT_MS)
        d.state = FAILED;
    }
  }

  // Observer recommendation is intentionally one step at a time.
  uint8_t recommendedSf() const {
    const Snapshot s = snapshot();
    if (!enoughEvidence(s))
      return 12;

    if (currentSf == 12) {
      return qualifiesForSf9(s) ? 9 : 12;
    }
    if (currentSf == 9) {
      if (!qualifiesForSf9(s))
        return 12;
      return qualifiesForSf7(s) ? 7 : 9;
    }
    // At SF7, any loss of the stronger criterion recommends stepping back.
    return qualifiesForSf7(s) ? 7 : 9;
  }

  // Future V8.2 COMMIT logic can call this. Going to a more robust SF is
  // always accepted; going to a faster/lower SF requires local evidence.
  bool acceptsProposal(uint8_t targetSf) const {
    if (targetSf != 7 && targetSf != 9 && targetSf != 12)
      return false;
    if (targetSf >= currentSf)
      return true;
    return recommendedSf() <= targetSf;
  }

  Snapshot snapshot() const {
    Snapshot s = {};
    s.currentSf = currentSf;
    s.observedSpan = sourceSpan;
    s.observedUnique = popcount32(seenMask & spanMask(sourceSpan));
    s.pdrPermille = sourceSpan
                        ? uint16_t((uint32_t(s.observedUnique) * 1000U) /
                                   uint32_t(sourceSpan))
                        : 0;

    s.snrSamples = snrCount;
    if (snrCount) {
      int32_t sum = 0;
      int8_t mn = 127;
      for (uint8_t i = 0; i < snrCount; i++) {
        sum += snrRing[i];
        if (snrRing[i] < mn)
          mn = snrRing[i];
      }
      s.avgSnr10 = int16_t((sum * 10) / snrCount);
      s.minSnr = mn;
    } else {
      s.avgSnr10 = 0;
      s.minSnr = 0;
    }

    s.ackSamples = ackSamplesFor(ackMode);
    s.ackSuccesses = ackSuccessesFor(ackMode);
    s.ackPermille = s.ackSamples
                        ? uint16_t((uint32_t(s.ackSuccesses) * 1000U) /
                                   uint32_t(s.ackSamples))
                        : 1000; // no local DATA TX (e.g. Mother): neutral
    s.rxFrames = rxFrames;
    s.txDataAttempts = txDataAttempts;
    s.retries = retries;
    s.ackTimeouts = ackTimeouts;
    s.radioTxFailures = radioTxFailures;
    s.rssiInvalid = rssiInvalid;
    s.recommendedSf = recommendationFromSnapshot(s);
    return s;
  }

  const char *qualityText() const {
    Snapshot s = snapshot();
    if (!enoughEvidence(s))
      return "LEARN";
    if (s.pdrPermille < 900 || s.avgSnr10 < 0 ||
        (ackMode == ACK_DATA && s.ackSamples >= MIN_ACK_SAMPLES &&
         s.ackPermille < 850))
      return "BAD";
    if (s.recommendedSf < currentSf)
      return "GOOD";
    return "FAIR";
  }

private:
  uint8_t node;
  uint8_t currentSf;

  uint32_t sourceSession, maxSourceId, seenMask;
  uint8_t sourceSpan;

  int8_t snrRing[SNR_WINDOW];
  uint8_t snrCount, snrPos;

  enum DeliveryState : uint8_t { UNUSED, OPEN, FAILED, CONFIRMED };
  struct Delivery {
    uint32_t session, id, firstAt, at;
    uint16_t token;
    uint8_t state;
    bool pending;
  };
  // Last 32 distinct transmitted keys, fixed memory. Late proof repairs a
  // failed sample while retained; duplicate echoes never add samples.
  Delivery deliveries[ACK_WINDOW];
  uint8_t deliveryCursor;
  uint8_t ackMode;

  uint32_t rxFrames, txDataAttempts, retries, ackTimeouts;
  uint32_t radioTxFailures, rssiInvalid;

  void observeSourcePacket(uint32_t session, uint32_t id) {
    if (!session || !id)
      return;
    if (sourceSession != session) {
      sourceSession = session;
      maxSourceId = id;
      seenMask = 1U;
      sourceSpan = 1;
      return;
    }

    if (id > maxSourceId) {
      uint32_t delta = id - maxSourceId;
      if (delta >= OBS_WINDOW) {
        seenMask = 1U;
        sourceSpan = OBS_WINDOW;
      } else {
        seenMask = (seenMask << delta) | 1U;
        uint32_t span = uint32_t(sourceSpan) + delta;
        sourceSpan = uint8_t(span > OBS_WINDOW ? OBS_WINDOW : span);
      }
      maxSourceId = id;
      return;
    }

    uint32_t back = maxSourceId - id;
    if (back < OBS_WINDOW) {
      seenMask |= (1UL << back);
      uint8_t need = uint8_t(back + 1);
      if (need > sourceSpan)
        sourceSpan = need;
    }
  }

  int findDelivery(uint32_t session, uint32_t id) const {
    for (uint8_t i = 0; i < ACK_WINDOW; ++i)
      if (deliveries[i].state != UNUSED && deliveries[i].session == session &&
          deliveries[i].id == id) return i;
    return -1;
  }
  bool confirmDelivery(uint32_t session, uint32_t id) {
    int index = findDelivery(session, id);
    if (index < 0 || deliveries[index].state == CONFIRMED) return false;
    deliveries[index].state = CONFIRMED;
    deliveries[index].pending = false;
    return true;
  }

  static uint8_t popcount32(uint32_t v) {
    uint8_t n = 0;
    while (v) {
      n += uint8_t(v & 1U);
      v >>= 1;
    }
    return n;
  }

  static uint32_t spanMask(uint8_t n) {
    if (!n)
      return 0;
    if (n >= 32)
      return 0xFFFFFFFFUL;
    return (1UL << n) - 1UL;
  }

  static uint32_t ackSpanMask(uint8_t n) {
    if (!n)
      return 0;
    if (n >= 32)
      return 0xFFFFFFFFUL;
    return (1UL << n) - 1UL;
  }

  bool enoughEvidence(const Snapshot &s) const {
    return s.observedSpan >= MIN_SOURCE_SPAN && s.snrSamples >= MIN_SNR_SAMPLES &&
           (ackMode != ACK_DATA || s.ackSamples >= MIN_ACK_SAMPLES);
  }

  bool ackOkay(const Snapshot &s, uint16_t threshold) const {
    // Only DATA delivery ACK is allowed to influence RF quality. Routine
    // QUALITY_REPORT transport is liveness evidence and is classified by the
    // control plane; it must never make a healthy data path BAD.
    return ackMode != ACK_DATA || s.ackSamples < MIN_ACK_SAMPLES ||
           s.ackPermille >= threshold;
  }

  bool qualifiesForSf9(const Snapshot &s) const {
    return s.pdrPermille >= SF9_MIN_PDR_PERMILLE &&
           s.avgSnr10 >= SF9_MIN_AVG_SNR10 && s.minSnr >= SF9_MIN_SNR &&
           ackOkay(s, SF9_MIN_ACK_PERMILLE);
  }

  bool qualifiesForSf7(const Snapshot &s) const {
    return s.pdrPermille >= SF7_MIN_PDR_PERMILLE &&
           s.avgSnr10 >= SF7_MIN_AVG_SNR10 && s.minSnr >= SF7_MIN_SNR &&
           ackOkay(s, SF7_MIN_ACK_PERMILLE);
  }

  uint8_t recommendationFromSnapshot(const Snapshot &s) const {
    // SF8 experiment is deliberately fixed-PHY. Preserve local PDR/SNR/ACK
    // statistics without producing a runtime SF recommendation.
    if (currentSf == 8)
      return 8;
    if (!enoughEvidence(s))
      return 12;
    if (currentSf == 12)
      return qualifiesForSf9(s) ? 9 : 12;
    if (currentSf == 9) {
      if (!qualifiesForSf9(s))
        return 12;
      return qualifiesForSf7(s) ? 7 : 9;
    }
    return qualifiesForSf7(s) ? 7 : 9;
  }
};

} // namespace sfadapt
#endif
