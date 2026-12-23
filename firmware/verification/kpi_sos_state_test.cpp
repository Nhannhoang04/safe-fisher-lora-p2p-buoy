#include "all.inc"
#include <iostream>

static unsigned checks = 0;
#define CHECK_KPI(x) do { ++checks; if (!(x)) { \
  std::cerr << "KPI FAIL line " << __LINE__ << ": " << #x << "\n"; \
  std::abort(); } } while (0)

static void resetKpi(uint32_t now = 1000) {
  simNow = now;
  HB::mesh = sf8::Mesh(sf8::BUOY, 719);
  HB::mesh.start(now);
  HB::sourceSession = 0x301CDB04;
  HB::sourceId = 0;
  HB::activeSosId = HB::supersedesSosId = HB::buttonSosId = 0;
  HB::activeSosType = 0;
  HB::activeSosCounted = HB::activeSosSlaMiss = false;
  HB::incidentConfirmedCounted = HB::incidentSlaCounted = false;
  HB::sosTx = HB::motherFirstTry = HB::motherAfterRetry = 0;
  HB::motherFail = HB::e2eLastMs = HB::e2eMaxMs = 0;
  HB::gotFix = false;
  HB::logHead = HB::logTail = 0;
  HB::logDropped = HB::logTelemetryDropped = 0;
}
static std::string takeLog() {
  std::string text;
  while (HB::logTail != HB::logHead) {
    text += HB::logBytes[HB::logTail];
    HB::logTail = uint16_t((HB::logTail + 1) % HB::LOG_CAPACITY);
  }
  return text;
}
static int currentIndex() {
  sf8::Key key = {sf8::BUOY, HB::sourceSession, HB::activeSosId};
  return HB::mesh.find(key);
}
static int deliver(sf8::Mesh &mesh, const sf8::Frame &frame, uint32_t at) {
  uint8_t bytes[sf8::DATA_LEN];
  const size_t length = sf8::encode(frame, bytes);
  return mesh.receive(bytes, length, at);
}
static sf8::Frame receiptFor(uint32_t id) {
  sf8::Frame receipt = HB::mesh.entries[currentIndex()].data;
  receipt.type = sf8::ACK_MOTHER;
  receipt.sender = sf8::MOTHER;
  receipt.destination = sf8::BROADCAST;
  receipt.key.id = id;
  return receipt;
}
static void t1Alert() {
  resetKpi();
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  CHECK_KPI(HB::activeSosId == 1 && HB::activeSosType == sf8::ALERT);
  CHECK_KPI(HB::sosTx == 1 && HB::buttonSosId == 1);
  CHECK_KPI(HB::mesh.entries[currentIndex()].criticalPending);
  std::string log = takeLog();
  CHECK_KPI(log.find("ACTIVE_ID=1 ACTIVE_TYPE=ALERT") != std::string::npos);
  CHECK_KPI(log.find("E2E_CONFIRMED=0 PENDING=1 ENTRY_FOUND=1 CORE_PENDING=1") != std::string::npos);
  std::cout << "T1 ALERT tracking: PASS\n";
}
static void t2FirstFix() {
  resetKpi();
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  const int oldIndex = currentIndex();
  takeLog();
  simNow += 2000;
  CHECK_KPI(HB::publishEvent(sf8::FIRST_FIX));
  CHECK_KPI(HB::activeSosId == 2 && HB::activeSosType == sf8::FIRST_FIX);
  CHECK_KPI(HB::supersedesSosId == 1 && HB::buttonSosId == 1);
  CHECK_KPI(!HB::mesh.entries[oldIndex].criticalPending);
  CHECK_KPI(HB::mesh.entries[currentIndex()].criticalPending);
  std::string log = takeLog();
  CHECK_KPI(log.find("OLD_ID=1 OLD_TYPE=ALERT STATUS=SUPERSEDED") != std::string::npos);
  CHECK_KPI(log.find("WAS_PENDING=1 PENDING=0") != std::string::npos);
  CHECK_KPI(log.find("ACTIVE_ID=2 ACTIVE_TYPE=FIRST_FIX SUPERSEDES_ID=1") != std::string::npos);
  // Late ACK for retired ALERT must not confirm the new FIRST_FIX KPI.
  deliver(HB::mesh, receiptFor(1), simNow + 100);
  simNow += 100;
  HB::serviceRescueKpi();
  CHECK_KPI(!HB::activeSosCounted && HB::mesh.entries[currentIndex()].criticalPending);
  CHECK_KPI(HB::activeSosMotherConfirmed()); // Original button semantics unchanged.
  deliver(HB::mesh, receiptFor(2), simNow + 100);
  simNow += 100;
  HB::serviceRescueKpi();
  CHECK_KPI(HB::activeSosCounted && !HB::mesh.entries[currentIndex()].criticalPending);
  CHECK_KPI(HB::motherFirstTry + HB::motherAfterRetry == 1);
  log = takeLog();
  CHECK_KPI(log.find("E2E_CONFIRMED=1 PENDING=0") != std::string::npos);
  CHECK_KPI(HB::publishEvent(sf8::POSITION));
  CHECK_KPI(HB::activeSosId == 2 && HB::sourceId == 3);
  std::cout << "T2 FIRST_FIX replacement, old/new ACK keys, button isolation: PASS\n";
}
static void t3LateMother(bool echoBeforeMother) {
  resetKpi(0);
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  simNow = 1000;
  CHECK_KPI(HB::publishEvent(sf8::FIRST_FIX));
  const uint32_t session = HB::sourceSession;
  const uint32_t readyAt = 180000;
  sf8::Mesh mother(sf8::MOTHER, 1019);
  mother.start(readyAt);
  uint32_t confirmedAt = 0;
  uint32_t busyUntil = 0;
  sf8::Frame airborne = {};
  uint8_t sender = 0;
  for (simNow = 1100; simNow < readyAt + 180000; simNow += 100) {
    if (sender && simNow >= busyUntil) {
      if (sender == sf8::BUOY) {
        HB::mesh.txFinished(simNow, true);
        if (simNow >= readyAt) deliver(mother, airborne, simNow);
        else if (echoBeforeMother) {
          sf8::Frame echo = airborne;
          echo.sender = sf8::R2;
          echo.hop = 1;
          echo.ttl = 2;
          deliver(HB::mesh, echo, simNow);
        }
      } else {
        mother.txFinished(simNow, true);
        deliver(HB::mesh, airborne, simNow);
      }
      sender = 0;
    }
    if (!sender) {
      if (simNow >= readyAt && mother.poll(simNow, false, airborne))
        sender = sf8::MOTHER;
      else if (HB::mesh.poll(simNow, false, airborne))
        sender = sf8::BUOY;
      if (sender) {
        CHECK_KPI(airborne.type != sf8::ACK_NEXT);
        busyUntil = simNow + 400;
      }
    }
    HB::serviceRescueKpi();
    takeLog(); // Connected host; not a USB throughput/RF measurement.
    if (simNow < readyAt) CHECK_KPI(!HB::activeSosCounted);
    if (HB::activeSosCounted) { confirmedAt = simNow; break; }
  }
  CHECK_KPI(confirmedAt >= readyAt && confirmedAt < readyAt + 180000);
  CHECK_KPI(HB::sourceSession == session && HB::activeSosId == 2);
  CHECK_KPI(HB::motherFail == 1 && HB::activeSosSlaMiss);
  CHECK_KPI(HB::mesh.stats.criticalProbes > 0);
  CHECK_KPI(!HB::mesh.entries[currentIndex()].criticalPending);
  std::cout << "T3 HOST MODEL Mother-ready-to-ACK=" << confirmedAt - readyAt
            << "ms, implicit-before-Mother=" << echoBeforeMother
            << ", same session/id, historical SLA miss retained: PASS\n";
}
static void t4NoMotherReceipt() {
  resetKpi();
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  CHECK_KPI(HB::publishEvent(sf8::FIRST_FIX));
  const int index = currentIndex();
  sf8::Frame tx = {};
  CHECK_KPI(HB::mesh.poll(simNow + 500, false, tx));
  HB::mesh.txFinished(simNow + 900, true);
  sf8::Frame echo = tx;
  echo.sender = sf8::R2;
  echo.hop = 1;
  echo.ttl = 2;
  deliver(HB::mesh, echo, simNow + 2000);
  simNow += 2000;
  HB::serviceRescueKpi();
  CHECK_KPI(HB::mesh.entries[index].nextHopConfirmed);
  CHECK_KPI(!HB::activeSosCounted && HB::mesh.entries[index].criticalPending);
  sf8::Frame receipt = receiptFor(2);
  receipt.key.session++;
  deliver(HB::mesh, receipt, simNow + 100);
  HB::serviceRescueKpi();
  CHECK_KPI(!HB::activeSosCounted);
  receipt = receiptFor(999);
  deliver(HB::mesh, receipt, simNow + 200);
  HB::serviceRescueKpi();
  CHECK_KPI(!HB::activeSosCounted);
  takeLog();
  HB::logActiveSosState("TEST");
  std::string log = takeLog();
  CHECK_KPI(log.find("E2E_CONFIRMED=0 PENDING=1") != std::string::npos);
  CHECK_KPI(log.find("HOP_CONFIRMED=1") != std::string::npos);
  // Mother really receives DATA and generates two receipts; both are lost.
  sf8::Mesh mother(sf8::MOTHER, 23);
  mother.start(simNow);
  deliver(mother, tx, simNow);
  int mi = mother.find(tx.key);
  CHECK_KPI(mi >= 0 && mother.entries[mi].motherConfirmed);
  unsigned dropped = 0;
  for (; dropped < 2; ++dropped) {
    simNow = mother.entries[mi].receiptAt;
    sf8::Frame lost = {};
    CHECK_KPI(mother.poll(simNow, false, lost));
    CHECK_KPI(lost.type == sf8::ACK_MOTHER && sf8::same(lost.key, tx.key));
    simNow += 400;
    mother.txFinished(simNow, true);
    HB::serviceRescueKpi(); // Deliberately no deliver(HB::mesh, lost, ...).
    CHECK_KPI(!HB::activeSosCounted && HB::mesh.entries[index].criticalPending);
    takeLog();
  }
  CHECK_KPI(dropped == 2 && mother.entries[mi].receiptCopies == 0);
  // Legacy ACK_NEXT with a Mother-known flag is not end-to-end proof either.
  sf8::Frame legacy = tx;
  legacy.type = sf8::ACK_NEXT;
  legacy.sender = sf8::MOTHER;
  legacy.destination = sf8::BUOY;
  legacy.flags = sf8::MOTHER_KNOWN;
  deliver(HB::mesh, legacy, simNow);
  HB::serviceRescueKpi();
  CHECK_KPI(!HB::activeSosCounted);
  std::cout << "T4 implicit ACK / wrong-session / wrong-ID never confirms active SOS: PASS\n";
}
static void reportingOnlyAndHistory() {
  resetKpi();
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  simNow += SAFE_FISHER_E2E_SLA_MS;
  unsigned char before[sizeof(HB::mesh)];
  std::memcpy(before, &HB::mesh, sizeof(before));
  HB::serviceRescueKpi();
  HB::logActiveSosState("TEST");
  CHECK_KPI(std::memcmp(before, &HB::mesh, sizeof(before)) == 0);
  CHECK_KPI(HB::motherFail == 1);
  takeLog();
  CHECK_KPI(HB::publishEvent(sf8::FIRST_FIX));
  CHECK_KPI(!HB::activeSosSlaMiss && HB::motherFail == 1);
  simNow += SAFE_FISHER_E2E_SLA_MS;
  HB::serviceRescueKpi();
  CHECK_KPI(HB::activeSosSlaMiss && HB::motherFail == 1);
  takeLog();
  deliver(HB::mesh, receiptFor(2), simNow);
  HB::serviceRescueKpi();
  CHECK_KPI(HB::activeSosCounted && HB::motherFail == 1);
  HB::serviceRescueKpi();
  CHECK_KPI(HB::motherFirstTry + HB::motherAfterRetry == 1);
  // When ALERT was already confirmed, FIRST_FIX has its own current state,
  // but historical incident-success counters must not double-count it.
  resetKpi();
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  deliver(HB::mesh, receiptFor(1), simNow);
  HB::serviceRescueKpi();
  CHECK_KPI(HB::publishEvent(sf8::FIRST_FIX));
  CHECK_KPI(!HB::activeSosCounted);
  deliver(HB::mesh, receiptFor(2), simNow);
  HB::serviceRescueKpi();
  CHECK_KPI(HB::motherFirstTry + HB::motherAfterRetry == 1 && HB::sosTx == 1);
  // Unknown/cache-missing entry is explicit, never reported as success.
  resetKpi();
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  HB::mesh.entries[currentIndex()].used = false;
  takeLog();
  HB::serviceRescueKpi();
  HB::logActiveSosState("TEST");
  CHECK_KPI(takeLog().find("E2E_CONFIRMED=0 PENDING=1 ENTRY_FOUND=0") != std::string::npos);
  // New telemetry uses the existing bounded reserve and never blocks.
  HB::logHead = HB::LOG_CAPACITY - HB::LOG_TELEMETRY_RESERVE - 1;
  HB::logTail = 0;
  HB::logActiveSosState("TEST_RESERVE");
  CHECK_KPI(HB::logTelemetryDropped == 0);
  HB::logHead = HB::LOG_CAPACITY - 1;
  HB::logActiveSosState("TEST_FULL");
  CHECK_KPI(HB::logTelemetryDropped == 1);
  std::cout << "Read-only mesh snapshot, historical counters, bounded logging: PASS\n";
}
static void wireScheduleParity() {
  resetKpi();
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  CHECK_KPI(HB::publishEvent(sf8::FIRST_FIX));
  sf8::Mesh untouched = HB::mesh;
  unsigned transmissions = 0;
  for (simNow = 1500; simNow < 200000; simNow += 100) {
    HB::serviceRescueKpi();
    // Deliberately let USB log fill: reporting must never change core state.
    HB::logActiveSosState("PARITY_QUEUE_PRESSURE");
    sf8::Frame a = {}, b = {};
    const bool ap = HB::mesh.poll(simNow, false, a);
    const bool bp = untouched.poll(simNow, false, b);
    CHECK_KPI(ap == bp);
    if (ap) {
      uint8_t ab[sf8::DATA_LEN], bb[sf8::DATA_LEN];
      const size_t an = sf8::encode(a, ab), bn = sf8::encode(b, bb);
      CHECK_KPI(an == bn && !std::memcmp(ab, bb, an));
      HB::mesh.txFinished(simNow + 400, true);
      untouched.txFinished(simNow + 400, true);
      ++transmissions;
    }
  }
  CHECK_KPI(transmissions > 6 && HB::logTelemetryDropped > 0);
  CHECK_KPI(HB::mesh.stats.criticalProbes == untouched.stats.criticalProbes);
  std::cout << "Wire bytes / TX schedule parity with reporting off, USB queue full: PASS\n";
}
static void publicationFailureAndWrap() {
  resetKpi();
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  const int current = currentIndex();
  for (size_t i = 0; i < sf8::TABLE_SIZE; ++i) {
    if (int(i) == current) continue;
    sf8::Entry &entry = HB::mesh.entries[i];
    entry.used = true;
    entry.criticalPending = true;
    entry.data.key = {sf8::BUOY, HB::sourceSession, uint32_t(100 + i)};
  }
  takeLog();
  CHECK_KPI(!HB::publishEvent(sf8::FIRST_FIX));
  CHECK_KPI(HB::activeSosId == 1 && HB::activeSosType == sf8::ALERT);
  CHECK_KPI(HB::sourceId == 1 && HB::supersedesSosId == 0);
  CHECK_KPI(HB::mesh.entries[current].criticalPending);
  CHECK_KPI(takeLog().empty());
  resetKpi(0xFFFFF000U);
  CHECK_KPI(HB::publishEvent(sf8::ALERT));
  simNow += SAFE_FISHER_E2E_SLA_MS - 1;
  HB::serviceRescueKpi();
  CHECK_KPI(!HB::activeSosSlaMiss && HB::motherFail == 0);
  ++simNow;
  HB::serviceRescueKpi();
  CHECK_KPI(HB::activeSosSlaMiss && HB::motherFail == 1);
  takeLog();
  deliver(HB::mesh, receiptFor(1), simNow);
  HB::serviceRescueKpi();
  CHECK_KPI(HB::activeSosCounted && HB::motherFail == 1);
  CHECK_KPI(HB::e2eLastMs == SAFE_FISHER_E2E_SLA_MS);
  std::cout << "Rejected FIRST_FIX does not move KPI; SLA across millis wrap: PASS\n";
}
int main() {
  t1Alert();
  t2FirstFix();
  t3LateMother(false);
  t3LateMother(true);
  t4NoMotherReceipt();
  reportingOnlyAndHistory();
  wireScheduleParity();
  publicationFailureAndWrap();
  std::cout << "SOS KPI assertions: " << checks << " PASS (HOST ONLY)\n";
}
