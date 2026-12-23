#include <assert.h>
#include <stdio.h>
#include "../SAFE_FISHER_RAK_V82_OBSERVER/AdaptiveControlPlane.h"

using sfcontrol::AdaptiveControlPlane;
using sfcontrol::ControlFrame;
using sfcontrol::QualitySample;

struct Network {
  AdaptiveControlPlane buoy, r1, r2, mother;
  AdaptiveControlPlane *nodes[4];
  bool dropCommitToBuoy;
  bool dropActivateToBuoy;

  Network()
      : buoy(0x01), r1(0x21), r2(0x22), mother(0xF0),
        dropCommitToBuoy(false), dropActivateToBuoy(false) {
    nodes[0] = &buoy;
    nodes[1] = &r1;
    nodes[2] = &r2;
    nodes[3] = &mother;
    for (int i = 0; i < 4; ++i)
      nodes[i]->setSwitchingEnabled(true);
  }

  bool linked(int a, int b) const { return a + 1 == b || b + 1 == a; }

  bool dropped(const ControlFrame &f, int receiver) const {
    return (dropCommitToBuoy && f.type == sfcontrol::COMMIT && receiver == 0) ||
           (dropActivateToBuoy && f.type == sfcontrol::ACTIVATE &&
            receiver == 0);
  }

  void run(uint32_t &now, uint32_t duration) {
    uint32_t end = now + duration;
    while (int32_t(now - end) < 0) {
      for (int i = 0; i < 4; ++i) {
        nodes[i]->tick(now);
        nodes[i]->publishQuality(now);
        if (nodes[i]->hasPendingPhyChange())
          nodes[i]->confirmPhyApplied(nodes[i]->pendingSf());
      }
      for (int sender = 0; sender < 4; ++sender) {
        ControlFrame f;
        if (!nodes[sender]->poll(now, f))
          continue;
        uint8_t senderSf = nodes[sender]->snapshot(now).currentSf;
        for (int receiver = 0; receiver < 4; ++receiver) {
          if (!linked(sender, receiver) || dropped(f, receiver))
            continue;
          // A split network cannot exchange frames across different PHYs.
          if (nodes[receiver]->snapshot(now).currentSf != senderSf)
            continue;
          nodes[receiver]->receive(f, now);
        }
      }
      now += 100;
    }
  }

  void makeGood(uint32_t &now) {
    for (uint32_t window = 1; window <= 3; ++window) {
      for (int i = 0; i < 4; ++i) {
        QualitySample q = {};
        q.quality = sfcontrol::GOOD;
        q.recommendedSf = 9;
        q.pdrPermille = q.ackPermille = 1000;
        q.avgSnr10 = 80;
        q.minSnr = 5;
        q.evidenceSequence = window;
        nodes[i]->updateLocal(q, now);
      }
      run(now, sfcontrol::REPORT_INTERVAL_MS);
    }
    run(now, 15000);
    for (int i = 0; i < 4; ++i)
      assert(nodes[i]->networkQuality(now) == sfcontrol::GOOD);
  }
};

static void assertAllSf(Network &n, uint32_t now, uint8_t sf) {
  for (int i = 0; i < 4; ++i) {
    sfcontrol::Snapshot s = n.nodes[i]->snapshot(now);
    assert(s.currentSf == sf);
    assert(!s.phyChangePending);
  }
}

int main() {
  // Consensus and activation traverse a strict three-hop chain.
  {
    Network n;
    uint32_t now = 1;
    n.makeGood(now);
    assert(n.mother.beginProposal(9, now));
    n.run(now, 80000);
    assertAllSf(n, now, 9);
  }

  // If one required node never receives COMMIT, no node may change PHY.
  {
    Network n;
    uint32_t now = 1;
    n.makeGood(now);
    n.dropCommitToBuoy = true;
    assert(n.mother.beginProposal(9, now));
    n.run(now, sfcontrol::TRANSACTION_TIMEOUT_MS + 40000UL);
    assertAllSf(n, now, 12);
  }

  // Lost ACTIVATE can create a temporary split. Mandatory report staleness
  // must make both sides converge at the robust SF12 without communication.
  {
    Network n;
    uint32_t now = 1;
    n.makeGood(now);
    n.dropActivateToBuoy = true;
    assert(n.mother.beginProposal(9, now));
    n.run(now, sfcontrol::REPORT_STALE_MS * 2UL + 90000UL);
    assertAllSf(n, now, 12);
  }

  // A node reboot at SF9 returns at SF12. The remaining membership detects
  // its stale report and also falls back to SF12.
  {
    Network n;
    uint32_t now = 1;
    n.makeGood(now);
    assert(n.mother.beginProposal(9, now));
    n.run(now, 80000);
    assertAllSf(n, now, 9);
    n.r1.reset();
    n.r1.setSwitchingEnabled(true);
    n.run(now, sfcontrol::REPORT_STALE_MS * 2UL + 30000UL);
    assertAllSf(n, now, 12);
  }

  puts("Adaptive multi-hop/failover assertions: PASS");
  return 0;
}
