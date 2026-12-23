#include <assert.h>
#include <stdio.h>
#include "../SAFE_FISHER_RAK_V82_OBSERVER/AdaptiveSfManager.h"
#include "mesh_core.h"

int main() {
  assert(sfadapt::ACK_WAIT_MS == 9500UL);
  sfadapt::AdaptiveSfManager a(1);

  // Eight clean sequential source packets with strong SNR => SF9 recommendation.
  for (uint32_t id = 1; id <= 8; ++id)
    a.onRxFrame(1, 0x1234, id, -80, 7, id * 1000);

  auto s = a.snapshot();
  assert(s.observedUnique == 8 && s.observedSpan == 8 &&
         s.pdrPermille == 1000);
  assert(s.recommendedSf == 9);

  // One DATA transaction receives a matching ACK.
  a.onDataTx(0x1234, 8, 44, 10000);
  a.onAckNext(0x1234, 8, 44, 1, 10500);
  s = a.snapshot();
  assert(s.ackSamples == 1 && s.ackSuccesses == 1);

  // Missing two source IDs lowers rolling PDR and blocks downshift.
  a.onRxFrame(1, 0x1234, 11, -80, 7, 12000);
  s = a.snapshot();
  assert(s.pdrPermille < 980);
  assert(s.recommendedSf == 12);

  // More robust target is always accepted.
  assert(a.acceptsProposal(12));

  // With a mature 32-sample ACK window, one isolated loss remains above the
  // 95% SF9 gate (31/32 = 96.8%). The former 16-sample window made the same
  // single loss 15/16 = 93.7% and unnecessarily blocked the whole network.
  sfadapt::AdaptiveSfManager ackWindow(1);
  for (uint32_t id = 1; id <= 8; ++id)
    ackWindow.onRxFrame(1, 0x5678, id, -80, 7, id * 1000);
  for (uint32_t id = 1; id <= 32; ++id) {
    const uint32_t at = 20000 + id * 10000;
    ackWindow.onDataTx(0x5678, id, uint16_t(id), at);
    if (id == 32)
      ackWindow.tick(at + sfadapt::DELIVERY_WAIT_MS);
    else
      ackWindow.onAckNext(0x5678, id, uint16_t(id), 1, at + 500);
  }
  s = ackWindow.snapshot();
  assert(s.ackSamples == 32 && s.ackSuccesses == 31);
  assert(s.ackPermille == 968 && s.recommendedSf == 9);

  // Reproduce control TX slipping into the receive-only ACK reserve.
  sf8::Mesh mesh(sf8::BUOY);
  mesh.start(100);
  mesh.reserve(100, sf8::ACK_RESERVE_MS);
  assert(mesh.uiAllowed(101, 2600));
  assert(!mesh.controlAllowed(101, 2600));
  assert(mesh.controlAllowed(6300, 2600));
  mesh.entries[0].used = true;
  mesh.entries[0].forwardPending = true;
  mesh.entries[0].nextAt = 7000;
  mesh.entries[0].suppressedUntil = 6300;
  assert(!mesh.controlAllowed(6300, 2600));
  mesh.entries[0].used = false;
  mesh.acks[0].used = true;
  mesh.acks[0].dueAt = 10000;
  assert(!mesh.controlAllowed(6300, 2600));
  mesh.acks[0].used = false;
  mesh.start(0xFFFFFF00UL);
  mesh.reserve(0xFFFFFF00UL, sf8::ACK_RESERVE_MS);
  assert(!mesh.controlAllowed(100, 2600));
  assert(mesh.controlAllowed(uint32_t(0xFFFFFF00UL + sf8::ACK_RESERVE_MS), 2600));

  // A valid late SF12 ACK must not be timed out at the old 7s deadline.
  sfadapt::AdaptiveSfManager late(0x21);
  for (uint32_t id = 1; id <= 8; ++id)
    late.onRxFrame(1, 99, id, -80, 7, id * 1000);
  for (uint16_t token = 1; token <= 4; ++token) {
    uint32_t at = uint32_t(token) * 20000;
    late.onDataTx(99, token, token, at);
    late.tick(at + 7000);
    assert(late.awaitingAck());
    late.onAckNext(99, token, token, 0x22, at + 8000);
    assert(late.awaitingAck());
    late.onAckNext(99, token, token, 0x21, at + 8300);
    assert(!late.awaitingAck());
    if (token < 4)
      assert(late.recommendedSf() == 12);
  }
  assert(late.snapshot().ackTimeouts == 0);
  assert(late.recommendedSf() == 9);
  late.onDataTx(99, 5, 5, 100000);
  late.tick(100000 + sfadapt::ACK_WAIT_MS);
  assert(late.snapshot().ackTimeouts == 1);
  assert(late.snapshot().ackSamples == 4);
  late.onMotherReceipt(99, 5);
  assert(late.snapshot().ackSamples == 5);
  assert(late.snapshot().ackSuccesses == 5);

  // ACK quality is one sample per source packet, never one sample per RF
  // attempt. Two timed-out attempts followed by a retry and Mother receipt
  // are one successful delivery, while RETRY/ACKTO retain the difficulty.
  sfadapt::AdaptiveSfManager retried(0x21);
  retried.onDataTx(500, 10, 1, 1000);
  retried.tick(1000 + sfadapt::ACK_WAIT_MS);
  assert(retried.snapshot().ackSamples == 0);
  retried.onDataTx(500, 10, 2, 12000);
  retried.tick(12000 + sfadapt::ACK_WAIT_MS);
  assert(retried.snapshot().ackSamples == 0);
  retried.onDataTx(500, 10, 3, 23000);
  retried.onAckNext(500, 10, 2, 0x21, 23500); // obsolete token
  assert(retried.awaitingAck());
  retried.onMotherReceipt(500, 10);
  s = retried.snapshot();
  assert(s.txDataAttempts == 3 && s.retries == 2 && s.ackTimeouts == 2);
  assert(s.ackSamples == 1 && s.ackSuccesses == 1 && s.ackPermille == 1000);

  // Interleaving another packet must not fail an unrelated open delivery.
  sfadapt::AdaptiveSfManager lostDelivery(0x22);
  lostDelivery.onDataTx(600, 1, 1, 1000);
  lostDelivery.tick(1000 + sfadapt::DELIVERY_WAIT_MS);
  assert(lostDelivery.snapshot().ackSamples == 1);
  assert(lostDelivery.snapshot().ackSuccesses == 0);
  lostDelivery.onDataTx(600, 2, 2, 70000);
  lostDelivery.onDataTx(600, 3, 3, 71000);
  assert(lostDelivery.snapshot().ackSamples == 1);
  assert(lostDelivery.snapshot().ackSuccesses == 0);
  assert(lostDelivery.onImplicitAck(600, 2, 72000));
  assert(lostDelivery.onImplicitAck(600, 3, 73000));
  assert(lostDelivery.snapshot().ackSamples == 3);
  assert(lostDelivery.snapshot().ackSuccesses == 2);
  // Late Mother proof repairs the retained failure, not an extra sample.
  lostDelivery.onMotherReceipt(600, 1);
  assert(lostDelivery.snapshot().ackSamples == 3);
  assert(lostDelivery.snapshot().ackSuccesses == 3);
  assert(!lostDelivery.onImplicitAck(600, 1, 74000));
  assert(!lostDelivery.onImplicitAck(601, 1, 74000));
  lostDelivery.onDataTx(600, 1, 4, 75000);
  lostDelivery.tick(150000);
  assert(lostDelivery.snapshot().ackSamples == 3);
  assert(lostDelivery.snapshot().ackSuccesses == 3);
  assert(lostDelivery.snapshot().retries == 1);

  // Bounded history evicts oldest keys; unrelated/evicted proof cannot
  // manufacture success. Deadline arithmetic also survives millis rollover.
  sfadapt::AdaptiveSfManager bounded(1);
  for (uint32_t id = 1; id <= 33; ++id) {
    bounded.onDataTx(700, id, uint16_t(id), id * 1000);
    bounded.onImplicitAck(700, id, id * 1000 + 10);
  }
  assert(bounded.snapshot().ackSamples == 32);
  assert(!bounded.onImplicitAck(700, 1, 34000));
  sfadapt::AdaptiveSfManager rollover(1);
  rollover.onDataTx(800, 1, 1, 0xFFFFFF00UL);
  rollover.tick(uint32_t(0xFFFFFF00UL + sfadapt::DELIVERY_WAIT_MS));
  assert(rollover.snapshot().ackSamples == 1);
  assert(rollover.snapshot().ackSuccesses == 0);
  assert(rollover.onImplicitAck(800, 1, 70000));
  assert(rollover.snapshot().ackSuccesses == 1);

  // A matching end-to-end Mother receipt closes a DATA attempt even when the
  // hop ACK was lost. A receipt for another source key must not do so.
  sfadapt::AdaptiveSfManager receipt(0x21);
  for (uint32_t id = 1; id <= 8; ++id)
    receipt.onRxFrame(1, 102, id, -80, 7, id * 1000);
  receipt.onDataTx(102, 8, 77, 10000);
  receipt.onMotherReceipt(102, 7);
  assert(receipt.awaitingAck());
  receipt.onMotherReceipt(102, 8);
  assert(!receipt.awaitingAck());
  assert(receipt.snapshot().ackSamples == 1);
  assert(receipt.snapshot().ackPermille == 1000);

  puts("Adaptive observer assertions: PASS");
  return 0;
}
