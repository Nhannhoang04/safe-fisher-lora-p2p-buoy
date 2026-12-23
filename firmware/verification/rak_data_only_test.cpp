#define SAFE_FISHER_RAK_DATA_ONLY 1
#include "all.inc"
#include <iostream>
#include <vector>
#include <array>

static unsigned checks;
#define CHECK_RAK(x) do { ++checks; if (!(x)) { std::cerr << "RAK failure line " << __LINE__ << "\n"; std::abort(); } } while (0)
struct Trace {
  std::vector<uint32_t> times;
  std::vector<std::array<uint8_t, sf8::DATA_LEN> > bytes;
};
static void reset(uint32_t now) {
  simNow = now;
  B::mesh = sf8::Mesh(sf8::BUOY, 719);
  B::mesh.start(now);
  memset(B::rakDataJobs, 0, sizeof(B::rakDataJobs));
  B::rakDataActive = -1;
  B::rakDataToken = 0;
  B::rakDataRng = 719;
  B::sourceSession = 0x301CDB04;
  B::sourceId = 0;
  B::activeSosId = B::buttonSosId = B::supersedesSosId = 0;
  B::activeSosType = 0;
  B::activeSosCounted = B::activeSosSlaMiss = false;
  B::incidentConfirmedCounted = B::incidentSlaCounted = false;
  B::gotFix = false;
  B::logHead = B::logTail = 0;
}
static void receive(sf8::Frame frame, uint32_t now) {
  uint8_t bytes[sf8::DATA_LEN];
  const size_t n = sf8::encode(frame, bytes);
  CHECK_RAK(n != 0);
  CHECK_RAK(B::mesh.receive(bytes, n, now) >= 0);
}
static Trace run(unsigned evidence, bool fail, uint32_t start, bool evict = false) {
  reset(start);
  CHECK_RAK(B::publishEvent(sf8::ALERT));
  Trace trace;
  uint32_t finished = 0;
  for (uint32_t elapsed = 0; elapsed < 180000; ++elapsed) {
    const uint32_t now = start + elapsed;
    simNow = now;
    // Simulate a local RX-busy interval; overdue jobs must remain bounded.
    const bool busy = elapsed < 500 || (elapsed >= 11000 && elapsed < 15000);
    sf8::Frame out;
    if (B::mesh.transmitting) {
      CHECK_RAK(!B::rakPoll(now, busy, out));
      if (int32_t(now - finished) < 0)
        continue;
      B::rakTxFinished(now, !fail);
      if (trace.times.size() == 1 && evidence) {
        sf8::Frame proof = B::mesh.entries[0].data;
        proof.sender = sf8::R1;
        proof.destination = sf8::BROADCAST;
        proof.hop = 1;
        proof.ttl = sf8::MAX_HOPS - 1;
        proof.type = sf8::DATA;
        receive(proof, now);
        CHECK_RAK(B::mesh.entries[0].nextHopConfirmed);
        CHECK_RAK(!B::mesh.entries[0].motherConfirmed);
        if (evidence == 2) {
          proof.sender = sf8::MOTHER;
          proof.hop = 0;
          proof.ttl = sf8::MAX_HOPS;
          proof.type = sf8::ACK_MOTHER;
          receive(proof, now);
          CHECK_RAK(B::mesh.entries[0].motherConfirmed);
        }
        if (evict)
          B::mesh.entries[0].used = false;
      }
    }
    if (B::rakPoll(now, busy, out)) {
      CHECK_RAK(!busy);
      CHECK_RAK(out.type == sf8::DATA && out.key.id == 1);
      CHECK_RAK(out.hop == 0 && out.ttl == sf8::MAX_HOPS);
      std::array<uint8_t, sf8::DATA_LEN> bytes = {};
      CHECK_RAK(sf8::encode(out, bytes.data()) == sf8::DATA_LEN);
      trace.times.push_back(elapsed);
      trace.bytes.push_back(bytes);
      finished = now + 337;
    }
  }
  CHECK_RAK(trace.times.size() == SAFE_FISHER_RAK_DATA_COPIES);
  CHECK_RAK(B::mesh.stats.tx == SAFE_FISHER_RAK_DATA_COPIES);
  CHECK_RAK(B::mesh.stats.txErrors == uint32_t(fail ? SAFE_FISHER_RAK_DATA_COPIES : 0));
  CHECK_RAK(!B::mesh.transmitting);
  return trace;
}
int main() {
  for (uint32_t start : {1000UL, 0xfffff000UL}) {
    const Trace reference = run(0, false, start);
    for (unsigned evidence : {1U, 2U}) {
      const Trace candidate = run(evidence, false, start);
      CHECK_RAK(reference.times == candidate.times);
      CHECK_RAK(reference.bytes == candidate.bytes);
    }
    const Trace failed = run(0, true, start);
    CHECK_RAK(reference.times == failed.times);
    const Trace evicted = run(2, false, start, true);
    CHECK_RAK(reference.times == evicted.times && reference.bytes == evicted.bytes);
  }
  reset(1000);
  CHECK_RAK(B::publishEvent(sf8::ALERT));
  simNow += 1;
  CHECK_RAK(B::publishEvent(sf8::FIRST_FIX));
  CHECK_RAK(B::activeSosId == 2 && B::supersedesSosId == 1);
  CHECK_RAK(B::rakDataJobs[0].data.key.id == 2);
  for (uint32_t t = 1001; t < 200000; t += 100) {
    simNow = t;
    sf8::Frame out;
    if (B::rakPoll(t, false, out)) {
      CHECK_RAK(out.key.id == 2 && out.event == sf8::FIRST_FIX);
      B::rakTxFinished(t + 337, true);
    }
  }
  CHECK_RAK(B::mesh.stats.tx == SAFE_FISHER_RAK_DATA_COPIES);
  reset(1000);
  for (size_t i = 0; i < sf8::TABLE_SIZE; ++i) {
    B::rakDataJobs[i].remaining = 1;
    B::rakDataJobs[i].data.event = sf8::POSITION;
  }
  CHECK_RAK(!B::publishEvent(sf8::ALERT) && B::sourceId == 0);
  std::cout << "RAK DATA_ONLY bounded TX / ACK-independent bytes+timing / busy / failure / wrap / FIRST_FIX: " << checks << " PASS (HOST ONLY)\n";
}
