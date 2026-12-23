#include <assert.h>
#include <stdio.h>
#include <vector>
#include "../SAFE_FISHER_RAK_V82_OBSERVER/AdaptiveControlPlane.h"

using sfcontrol::AdaptiveControlPlane;
using sfcontrol::ControlFrame;
using sfcontrol::QualitySample;

static QualitySample good(uint32_t sequence, uint8_t recommendation = 9) {
  QualitySample q = {};
  q.quality = sfcontrol::GOOD;
  q.recommendedSf = recommendation;
  q.pdrPermille = 1000;
  q.avgSnr10 = 80;
  q.minSnr = 5;
  q.ackPermille = 1000;
  q.ackSamples = 32;
  q.evidenceSequence = sequence;
  return q;
}

static void deliverAll(AdaptiveControlPlane *nodes[], uint32_t now) {
  bool progress;
  do {
    progress = false;
    for (int sender = 0; sender < 4; ++sender) {
      ControlFrame f;
      while (nodes[sender]->poll(now, f)) {
        progress = true;
        uint8_t bytes[sfcontrol::CONTROL_LEN];
        ControlFrame decoded;
        assert(sfcontrol::encode(f, bytes) == sfcontrol::CONTROL_LEN);
        assert(sfcontrol::decode(bytes, sizeof(bytes), decoded));
        assert(decoded.ackSamples == f.ackSamples);
        assert(decoded.bootId == f.bootId);
        for (int receiver = 0; receiver < 4; ++receiver)
          if (receiver != sender)
            nodes[receiver]->receive(decoded, now);
      }
    }
  } while (progress);
}

static void makeNetworkGood(AdaptiveControlPlane *nodes[], uint32_t &now) {
  for (uint32_t window = 1; window <= 3; ++window) {
    for (int i = 0; i < 4; ++i) {
      nodes[i]->updateLocal(good(window), now);
      nodes[i]->publishQuality(now);
    }
    deliverAll(nodes, now + 5000);
    now += sfcontrol::REPORT_INTERVAL_MS;
  }
  for (int i = 0; i < 4; ++i)
    assert(nodes[i]->networkQuality(now) == sfcontrol::GOOD);
}

int main() {
  // Reports start in deterministic per-node slots rather than all nodes
  // transmitting at boot. A periodic report queues one flooded copy only.
  {
    AdaptiveControlPlane scheduled(0x21);
    scheduled.updateLocal(good(1), 100);
    assert(!scheduled.publishQuality(100));
    const uint32_t due = 100 + sfcontrol::FIRST_REPORT_DELAY_MS +
                         sfcontrol::REPORT_SLOT_MS;
    assert(!scheduled.publishQuality(due - 1));
    assert(scheduled.publishQuality(due));
    ControlFrame one;
    assert(scheduled.poll(due, one));
    assert(one.type == sfcontrol::QUALITY_REPORT);
    assert(!scheduled.poll(due + 10000, one));

    // QUALITY_REPORT is one-way periodic telemetry. Relays flood one copy,
    // while Mother consumes it without creating confirmation traffic.
    AdaptiveControlPlane pathRelay(0x22), pathMother(0xF0);
    assert(pathRelay.receive(one, due));
    ControlFrame outboundCopy;
    assert(pathRelay.poll(due + 8000, outboundCopy));
    assert(outboundCopy.voteYes == 0);
    assert(pathMother.receive(one, due));
    ControlFrame noReceipt;
    assert(!pathMother.poll(due + 30000, noReceipt));

    // A report arriving at the last allowed hop is still stored, but never
    // echoed. DATA ACK and transition confirmations are separate protocols.
    AdaptiveControlPlane lastHopMother(0xF0);
    one.ttl = 0;
    one.hop = sfcontrol::MAX_CONTROL_HOPS;
    assert(lastHopMother.receive(one, due));
    assert(lastHopMother.member(1).seen);
    assert(!lastHopMother.poll(due + 30000, noReceipt));
  }

  AdaptiveControlPlane buoy(0x01), r1(0x21), r2(0x22), mother(0xF0);
  AdaptiveControlPlane *nodes[] = {&buoy, &r1, &r2, &mother};
  for (int i = 0; i < 4; ++i)
    nodes[i]->setSwitchingEnabled(true);

  uint32_t now = 1;
  makeNetworkGood(nodes, now);
  sfcontrol::Snapshot ready = mother.snapshot(now);
  assert(ready.readyForSf9);
  assert(ready.controlHealth == sfcontrol::CONTROL_OK);
  assert(ready.goodMask == sfcontrol::REQUIRED_MASK);
  assert(ready.learningMask == 0 && ready.fairMask == 0 &&
         ready.badMask == 0 && ready.staleMask == 0);

  // A reboot restarts message/evidence counters. The new boot identity must
  // bypass the old dedup key and replace the cached report immediately.
  {
    AdaptiveControlPlane collector(0xF0);
    ControlFrame before = {};
    before.type = sfcontrol::QUALITY_REPORT;
    before.origin = before.sender = 0x21;
    before.ttl = sfcontrol::MAX_CONTROL_HOPS;
    before.memberMask = sfcontrol::REQUIRED_MASK;
    before.currentSf = 12;
    before.targetSf = 9;
    before.quality = sfcontrol::GOOD;
    before.messageId = 7;
    before.evidenceSequence = 99;
    before.pdrPermille = before.ackPermille = 1000;
    before.ackSamples = 8;
    before.bootId = 0x11111111UL;
    assert(collector.receive(before, 100));

    ControlFrame after = before;
    after.bootId = 0x22222222UL;
    after.evidenceSequence = 1;
    assert(collector.receive(after, 200));
    assert(collector.member(1).frame.bootId == after.bootId);
    assert(collector.member(1).frame.evidenceSequence == 1);
    assert(!collector.receive(after, 201));

    // A delayed frame from the retired boot must not roll the cache back.
    before.messageId = 8;
    assert(collector.receive(before, 300));
    assert(collector.member(1).frame.bootId == after.bootId);
    assert(collector.member(1).receivedAt == 200);
  }

  // A freshly received frame cannot hide observer metrics that were already
  // stale at the sender.
  ControlFrame stale = {};
  stale.type = sfcontrol::QUALITY_REPORT;
  stale.origin = stale.sender = 0x01;
  stale.ttl = sfcontrol::MAX_CONTROL_HOPS;
  stale.memberMask = sfcontrol::REQUIRED_MASK;
  stale.currentSf = 12;
  stale.targetSf = 9;
  stale.quality = sfcontrol::GOOD;
  stale.goodWindows = sfcontrol::REQUIRED_GOOD_WINDOWS;
  stale.messageId = 60000;
  stale.bootId = 0x01010101UL;
  stale.evidenceSequence = 1000;
  stale.metricsAgeSec = uint16_t(sfcontrol::REPORT_STALE_MS / 1000UL);
  stale.pdrPermille = stale.ackPermille = 1000;
  assert(mother.receive(stale, now));
  assert(mother.networkQuality(now) == sfcontrol::BAD);
  sfcontrol::Snapshot staleSnapshot = mother.snapshot(now);
  assert(staleSnapshot.staleMask == sfcontrol::memberBit(0x01));
  assert(!staleSnapshot.readyForSf9);

  // Refresh the same member before exercising consensus below.
  stale.messageId++;
  stale.evidenceSequence++;
  stale.metricsAgeSec = 0;
  assert(mother.receive(stale, now));
  assert(mother.networkQuality(now) == sfcontrol::GOOD);
  assert(mother.beginProposal(9, now));

  // Deliver proposal, votes, commit, commit ACK and ACTIVATE copies.
  for (int round = 0; round < 12; ++round) {
    deliverAll(nodes, now);
    now += 2000;
  }
  for (int i = 0; i < 4; ++i) {
    nodes[i]->tick(now + sfcontrol::ACTIVATE_DELAY_MS);
    assert(nodes[i]->hasPendingPhyChange());
    assert(nodes[i]->pendingSf() == 9);
    nodes[i]->confirmPhyApplied(9);
    assert(nodes[i]->snapshot(now).currentSf == 9);
  }

  // A BAD node at SF9 announces and independently schedules robust fallback.
  QualitySample weak = good(10);
  weak.quality = sfcontrol::BAD;
  weak.recommendedSf = 12;
  r2.updateLocal(weak, now);
  deliverAll(nodes, now + 5000);
  for (int i = 0; i < 4; ++i) {
    nodes[i]->tick(now + 5000 + sfcontrol::FALLBACK_DELAY_MS);
    assert(nodes[i]->hasPendingPhyChange());
    assert(nodes[i]->pendingSf() == 12);
    nodes[i]->confirmPhyApplied(12);
  }

  // Missing membership can never authorize a downshift.
  AdaptiveControlPlane isolatedMother(0xF0);
  isolatedMother.setSwitchingEnabled(true);
  for (uint32_t i = 1; i <= 3; ++i)
    isolatedMother.updateLocal(good(i), i * 1000);
  assert(isolatedMother.networkQuality(4000) == sfcontrol::LEARNING);
  assert(!isolatedMother.beginProposal(9, 4000));

  // Active SOS vetoes a proposal and cancels an in-flight transition.
  AdaptiveControlPlane safetyMother(0xF0);
  safetyMother.setSwitchingEnabled(true);
  safetyMother.setSosActive(true, 1);
  assert(!safetyMother.beginProposal(9, 2));

  // Codec rejects malformed membership and unsupported PHY values.
  ControlFrame invalid = {};
  invalid.type = sfcontrol::QUALITY_REPORT;
  invalid.origin = invalid.sender = 0x01;
  invalid.memberMask = sfcontrol::REQUIRED_MASK;
  invalid.currentSf = invalid.targetSf = 12;
  invalid.ttl = sfcontrol::MAX_CONTROL_HOPS;
  invalid.bootId = 0x01010101UL;
  uint8_t raw[sfcontrol::CONTROL_LEN];
  sfcontrol::encode(invalid, raw);
  raw[7] = 1;
  assert(!sfcontrol::decode(raw, sizeof(raw), invalid));

  puts("Adaptive control-plane assertions: PASS");
  // Quality evidence type survives codec and relaying; activation delay is
  // still encoded independently for non-report control messages.
  invalid.memberMask = sfcontrol::REQUIRED_MASK;
  invalid.ackMode = 1;
  sfcontrol::encode(invalid, raw);
  ControlFrame modeDecoded;
  assert(sfcontrol::decode(raw, sizeof(raw), modeDecoded));
  assert(modeDecoded.ackMode == 1);
  raw[12] = 1;
  assert(!sfcontrol::decode(raw, sizeof(raw), modeDecoded));
  invalid.type = sfcontrol::ACTIVATE;
  invalid.activationDelaySec = 12;
  sfcontrol::encode(invalid, raw);
  assert(sfcontrol::decode(raw, sizeof(raw), modeDecoded));
  assert(modeDecoded.activationDelaySec == 12);
  AdaptiveControlPlane congested(0x21);
  congested.publishQuality(0);
  for (uint32_t j = 1; j <= sfcontrol::TX_QUEUE_SIZE + 1; ++j)
    congested.publishQuality(j * sfcontrol::REPORT_INTERVAL_MS);
  // Periodic state is coalesced, so a blocked radio cannot accumulate stale
  // reports or overflow the fixed queue.
  assert(congested.queueDropCount() == 0);
  ControlFrame latest;
  assert(congested.poll((sfcontrol::TX_QUEUE_SIZE + 2UL) *
                            sfcontrol::REPORT_INTERVAL_MS,
                        latest));
  assert(!congested.poll((sfcontrol::TX_QUEUE_SIZE + 2UL) *
                             sfcontrol::REPORT_INTERVAL_MS,
                         latest));
  congested.reset();
  assert(congested.queueDropCount() == 0);
  return 0;
}
