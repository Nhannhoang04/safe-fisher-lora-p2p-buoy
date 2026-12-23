#include "all.inc"
#include <iostream>
int count = 0;
#define CHECK(x)                                                               \
  do {                                                                         \
    count++;                                                                   \
    if (!(x)) {                                                                \
      std::cerr << "FAIL " << __LINE__ << ": " << #x << "\n";                  \
      abort();                                                                 \
    }                                                                          \
  } while (0)
sf8::Frame data(uint32_t id = 25) {
  sf8::Frame f = {};
  f.type = sf8::DATA;
  f.sender = sf8::BUOY;
  f.destination = sf8::BROADCAST;
  f.ttl = 3;
  f.event = sf8::ALERT;
  f.key = {sf8::BUOY, 0x46F65FDE, id};
  return f;
}
int receive(sf8::Mesh &m, sf8::Frame f, uint32_t now) {
  uint8_t buf[44];
  size_t n = sf8::encode(f, buf);
  return m.receive(buf, n, now);
}
bool contains(const std::string &needle) {
  for (auto &s : oledText)
    if (s.find(needle) != std::string::npos)
      return true;
  return false;
}
void implicitAckForwarding() {
  sf8::Mesh relay(sf8::R2, 41);
  relay.start(0);
  auto f = data(24);
  f.token = 77;
  int idx = receive(relay, f, 1000);
  CHECK(idx >= 0 && relay.entries[idx].forwardPending);
  int queued = 0;
  for (size_t i = 0; i < sf8::ACK_QUEUE_SIZE; ++i)
    if (relay.acks[i].used)
      queued++;
  CHECK(queued == 0);

  // Duplicate DATA never creates a separate ACK packet. R2 retains its
  // delayed forwarding duty so hidden/asymmetric links still get a fallback.
  receive(relay, f, 2500);
  queued = 0;
  for (size_t i = 0; i < sf8::ACK_QUEUE_SIZE; ++i)
    if (relay.acks[i].used)
      queued++;
  CHECK(queued == 0);

  sf8::Frame tx;
  CHECK(relay.poll(9000, false, tx));
  CHECK(tx.type == sf8::DATA && tx.sender == sf8::R2 &&
        tx.destination == sf8::BROADCAST && sf8::same(tx.key, f.key));
  relay.txFinished(9340, true);
  CHECK(relay.entries[idx].forwardPending);
}
void probes() {
  sf8::Mesh source(sf8::BUOY, 31);
  source.start(0);
  auto f = data();
  int i = source.originate(f, 0);
  sf8::Frame tx;
  CHECK(source.poll(500, false, tx));
  source.txFinished(2640, true);
  auto ack = sf8::Frame{};
  ack.type = sf8::ACK_NEXT;
  ack.sender = sf8::R1;
  ack.destination = sf8::BUOY;
  ack.key = f.key;
  ack.token = tx.token;
  receive(source, ack, 6000);
  auto &e = source.entries[i];
  CHECK(e.nextHopConfirmed && !e.motherConfirmed && e.criticalPending &&
        e.probeMode && !e.forwardPending);
  uint32_t due = e.probeAt;
  CHECK(due >= 51000 && due <= 66000);
  CHECK(!source.poll(due - 1, false, tx));
  CHECK(source.poll(due, false, tx));
  CHECK(source.activeIsProbe && tx.key.id == 25 &&
        tx.key.session == f.key.session && tx.token != ack.token);
  source.txFinished(due + 2140, true);
  CHECK(!e.forwardPending && e.criticalPending);
  CHECK(e.probeAt >= due + 2140 + 45000);
  // Late duplicate ACKs must not postpone the recovery timer.
  uint32_t originalDeadline = e.probeAt;
  receive(source, ack, due + 3000);
  CHECK(e.probeAt == originalDeadline);
  for (uint32_t now = 100000; now <= 1200000; now += 1000)
    if (source.poll(now, false, tx))
      source.txFinished(now + 2140, true);
  CHECK(source.find(f.key) == i && e.criticalPending &&
        source.stats.criticalProbes > 10);
  // Cache pressure cannot evict the active critical anchor.
  for (unsigned k = 100; k < 170; k++) {
    auto x = data(k);
    x.event = sf8::HEARTBEAT;
    int n = source.originate(x, 1200000);
    if (n >= 0)
      source.entries[n].forwardPending = false;
  }
  CHECK(source.find(f.key) == i);
  auto receipt = f;
  receipt.type = sf8::ACK_MOTHER;
  receipt.sender = sf8::MOTHER;
  receive(source, receipt, 1210000);
  CHECK(e.motherConfirmed && !e.criticalPending && !e.probeMode &&
        !e.forwardPending);
  // A subsequent FIRST_FIX replaces the ALERT anchor and does not erase first
  // coordinates.
  sf8::Mesh swap(sf8::BUOY);
  swap.start(0);
  int old = swap.originate(f, 0);
  auto fix = data(26);
  fix.event = sf8::FIRST_FIX;
  fix.flags = sf8::HAS_FIRST | sf8::HAS_LATEST;
  fix.firstLat = 160000000;
  fix.firstLon = 1080000000;
  int newIndex = swap.originate(fix, 1000);
  CHECK(!swap.entries[old].criticalPending &&
        !swap.entries[old].forwardPending);
  CHECK(swap.entries[newIndex].criticalPending);
  // Without ANY ACK, six fast attempts transition to bounded slow probes.
  sf8::Mesh none(sf8::BUOY);
  none.start(0);
  int z = none.originate(f, 0);
  for (uint32_t now = 0; now < 120000; now += 100)
    if (none.poll(now, false, tx))
      none.txFinished(now + 2140, true);
  CHECK(none.entries[z].probeMode && none.entries[z].criticalPending);
  CHECK(none.stats.tx <= 9);
  // Probe deadlines work across millis overflow.
  sf8::Mesh wrap(sf8::BUOY);
  uint32_t begin = 0xFFFFE000;
  wrap.start(begin);
  int w = wrap.originate(f, begin);
  CHECK(wrap.poll(begin + 500, false, tx));
  wrap.txFinished(begin + 2640, true);
  ack.token = tx.token;
  receive(wrap, ack, begin + 6000);
  CHECK(wrap.poll(wrap.entries[w].probeAt, false, tx));
  CHECK(wrap.activeIsProbe);
  // An expired relay job is rearmed on a new critical retransmission, not every
  // copy.
  sf8::Mesh relay(sf8::R2);
  relay.start(0);
  int r = receive(relay, f, 0);
  relay.poll(300001, true, tx);
  CHECK(!relay.entries[r].forwardPending);
  f.token = 11;
  receive(relay, f, 310000);
  CHECK(relay.entries[r].forwardPending &&
        relay.entries[r].workStartedAt == 310000 &&
        relay.stats.criticalRearms == 1);
  receive(relay, f, 310001);
  CHECK(relay.stats.criticalRearms == 1);
  CHECK(relay.poll(318000, false, tx));
  relay.txFinished(318340, true);
  CHECK(relay.poll(335000, false, tx));
  CHECK(tx.type == sf8::DATA);
  relay.txFinished(335340, true);
  // Renewed work also survives the old cache's 15-minute age.
  relay.entries[r].forwardPending = false;
  f.token = 12;
  receive(relay, f, 910000);
  relay.poll(910100, true, tx);
  CHECK(relay.find(f.key) == r && relay.entries[r].forwardPending);
}
void uiAndDiagnostics() {
  simNow = 6000;
  auto f = data();
  R::displayed = f;
  R::haveDisplay = true;
  R::haveRSSI = true;
  R::lastRSSI = -100;
  R::lastSNR = 5;
  R::displayAt = simNow;
  oledText.clear();
  R::showStatus();
  CHECK(contains("R:-100 S:5"));
  CHECK(contains("WAIT GPS"));

  // Page B (first-fix) must title itself FIRST GPS, must not borrow the
  // current packet ID, and must not show the packet ACK indicator.
  auto shown = f;
  shown.flags = sf8::HAS_FIRST | sf8::HAS_LATEST;
  shown.firstLat = 160000000;
  shown.firstLon = 1080000000;
  R::displayed = shown;
  R::displayAt = simNow;
  oledText.clear();
  R::showStatus();
  CHECK(contains("FIRST GPS"));
  CHECK(contains("FF ID:--"));
  CHECK(contains("LAT 16.000000"));
  CHECK(contains("LON 108.000000"));
  CHECK(!contains("M:YES"));
  CHECK(!contains("FIRST FIX ID:"));
  CHECK(oledText.size() == 6);
  CHECK(oledText[0] == "FIRST GPS");
  CHECK(oledText[1] == "FF ID:--");
  CHECK(oledText[2] == "LAT 16.000000");
  CHECK(oledText[3] == "LON 108.000000");

  // A FIRST_FIX for the same source+session populates the label. The displayed
  // packet keeps ID=25, so showing 26 proves the value came from evidence.
  auto ff = data(26);
  ff.event = sf8::FIRST_FIX;
  ff.flags = sf8::HAS_FIRST | sf8::HAS_LATEST;
  ff.firstLat = 160000000;
  ff.firstLon = 1080000000;
  ff.lat = 160735000;
  ff.lon = 1081370000;
  R::relaySos.enqueue(ff, 1000);
  R::relaySos.service();
  oledText.clear();
  R::showStatus();
  CHECK(contains("FF ID:26"));
  CHECK(!contains("FF ID:--"));
  CHECK(oledText.size() == 6);
  CHECK(oledText[0] == "FIRST GPS");
  CHECK(oledText[1] == "FF ID:26");
  CHECK(oledText[2] == "LAT 16.000000");
  CHECK(oledText[3] == "LON 108.000000");
  CHECK(oledText[4] == "SRC:01 S:5FDE");
  CHECK(oledText[5] == "R:-100 S:5 SF8");

  // A different session must not reuse the FIRST_FIX evidence.
  auto other = shown;
  other.key.session++;
  R::displayed = other;
  oledText.clear();
  R::showStatus();
  CHECK(contains("FF ID:--"));

  R2::displayed = f;
  R2::haveDisplay = true;
  R2::haveRSSI = true;
  R2::lastRSSI = -99;
  R2::lastSNR = -8;
  oledText.clear();
  R2::showStatus();
  CHECK(contains("R:-99 S:-8"));
  M::displayed = f;
  M::haveDisplay = true;
  M::haveRSSI = true;
  M::lastRSSI = -102;
  M::lastSNR = 4;
  oledText.clear();
  M::showStatus();
  CHECK(contains("R:-102 S:4"));
  M::haveDisplay = false;
  oledText.clear();
  M::showStatus();
  CHECK(contains("R:-102 S:4")); // ACK-only metric
  M::haveRSSI = false;
  oledText.clear();
  M::showStatus();
  CHECK(contains("R:-- S:--"));
  simNow = 9000;
  oledText.clear();
  M::showStatus();
  CHECK(contains("SF8 BW62.5 FIXED"));
  CHECK(!contains("READY:SF9"));
  uint32_t rx = B::rxErrors;
  B::onRxError();
  CHECK(B::rxErrors == rx + 1 && B::rxRestartFlag);
  B::onRxTimeout();
  CHECK(B::rxTimeouts == 1);
  uint8_t bad[44] = {};
  B::queueRx(bad, 9, -90, 5);
  CHECK(B::rxBadLength == 1);
  // All three ESP32 nodes use the Heltec callback driver. Validate its error,
  // bad-length and non-negative RSSI handling instead of RadioLib IRQ reads.
  R::onRxError();
  CHECK(R::rxErrors == 1 && R::rxRestartFlag);
  R::onRxDone(bad, 9, -90, 5);
  CHECK(R::rxBadLength == 1);
  uint32_t invalidRssi = R::rssiInvalidCount;
  uint8_t rxSlot = R::rxHead;
  R::onRxDone(bad, 44, 0, 5);
  CHECK(R::rssiInvalidCount == invalidRssi + 1 && R::rxRestartFlag);
  CHECK(R::rxRing[rxSlot].rawRssi == 0 &&
        R::rxRing[rxSlot].rssi == R::RSSI_INVALID &&
        R::rxRing[rxSlot].snr == 5);
  R::armReceive();
  CHECK(R::rxArmed);
  // Failed USB output must return immediately and retain bytes until room
  // exists.
  Serial.connected = false;
  R::logHead = R::logTail = 0;
  R::queueLog("[TEST] S=46F65FDE ID=25 token=7\n");
  uint16_t tail = R::logTail;
  uint32_t t = simNow;
  R::flushLog();
  CHECK(R::logTail == tail && simNow == t);
  Serial.connected = true;
  Serial.capacity = 0;
  R::flushLog();
  CHECK(R::logTail == tail);
  Serial.capacity = 64;
  R::mesh.start(simNow);
  R::flushLog();
  CHECK(Serial.output.find("ID=25 token=7") != std::string::npos);
  for (int k = 0; k < 300; k++)
    R::queueLog("bounded log %u payload payload payload payload payload\n", k);
  CHECK(R::logDropped > 0);
  // Debug congestion must leave room for a complete RX/STATE pair.
  M::logHead = M::logTail = 0;
  uint32_t filtered = M::logFiltered;
  M::queueLog("[ACKDBG] DATA_RX duplicate detail\n");
  CHECK(M::logHead == 0 && M::logFiltered == filtered + 1);
  for (int k = 0; k < 200; k++)
    M::queueLog("[LINK] debug pressure %u payload payload payload\n", k);
  uint32_t telemetryDrops = M::logTelemetryDropped;
  uint16_t beforeRx = M::logHead;
  M::queueLog("[RX] node=F0 from=22 RSSI=NA SNR=12 RSSI_RAW=0\n");
  M::queueLog("[STATE] node=F0 S=B0526CA3 ID=14 MOTHER=1\n");
  CHECK(M::logTelemetryDropped == telemetryDrops && M::logHead != beforeRx);
  for (int k = 0; k < 200; k++)
    M::queueLog("[RX] node=F0 from=22 RSSI=-90 SNR=12\n");
  CHECK(M::logTelemetryDropped > telemetryDrops);
  // Store first fix, then mark CURRENT_FIX false on staleness; retain
  // coordinates.
  B::sourceSession = 123;
  B::gps.location.valid = true;
  B::gps.location.updated = true;
  B::gps.location.at = simNow;
  B::gps.location.latitude = 16.1;
  B::gps.location.longitude = 108.1;
  B::serviceApplication();
  CHECK(B::gotFix && B::currentFix);
  int32_t first = B::firstLat;
  simNow += 6000;
  B::serviceApplication();
  CHECK(B::gotFix && !B::currentFix && B::firstLat == first);
  B::gps.location.updated = true;
  B::gps.location.at = simNow;
  B::gps.location.latitude = 16.2;
  B::serviceApplication();
  CHECK(B::currentFix && B::firstLat == first && B::lastLat != first);
  B::gps.location.valid = false;
  B::serviceApplication();
  CHECK(!B::currentFix && B::gotFix);
  // TX watchdog recovery re-arms RX and exposes the transaction identity.
  B::mesh = sf8::Mesh(sf8::BUOY);
  B::mesh.start(simNow);
  auto d = data(500);
  B::mesh.originate(d, simNow);
  sf8::Frame tx;
  CHECK(B::mesh.poll(simNow + 500, false, tx));
  B::hwTransmitting = true;
  B::hwTxAt = simNow;
  B::txDoneFlag = B::txFailedFlag = false;
  simNow += 10000;
  B::radioPoll();
  CHECK(!B::hwTransmitting && B::rxArmed && B::txWatchdogs == 1 &&
        B::mesh.stats.txErrors == 1);
}
void heltecBuoyDelivery() {
  simNow = 0;
  HB::setup();
#if SF_TEST_HALL_VERIFIED
  // The enabled Hall adapter classifies input in loop() before Stage C init.
  // Wait for that existing bounded startup path; keep all delivery checks below.
  const uint32_t verifyStarted = simNow;
  while (!HB::sfno::stageStarted && uint32_t(simNow - verifyStarted) < 6000U)
    HB::loop();
#endif
  CHECK(HB::sourceSession != 0 && HB::mesh.me == sf8::BUOY);
  sf8::Frame tx;
  CHECK(HB::mesh.poll(simNow + 500, false, tx));
  int index = HB::mesh.find(tx.key);
  CHECK(index >= 0 && tx.key.source == sf8::BUOY);
  CHECK(tx.key.id == 1 && HB::sourceId == 1);
  HB::mesh.txFinished(simNow + 840, true);
  auto echo = tx;
  echo.sender = sf8::R2;
  echo.hop = 1;
  echo.ttl = 2;
  echo.token++;
  receive(HB::mesh, echo, simNow + 2000);
  CHECK(HB::mesh.entries[index].nextHopConfirmed);
  CHECK(!HB::mesh.entries[index].motherConfirmed &&
        HB::mesh.entries[index].criticalPending &&
        HB::mesh.entries[index].probeMode);
  auto receipt = tx;
  receipt.type = sf8::ACK_MOTHER;
  receipt.sender = sf8::MOTHER;
  receipt.hop = 0;
  receipt.ttl = 3;
  receive(HB::mesh, receipt, simNow + 3000);
  CHECK(HB::mesh.entries[index].motherConfirmed &&
        !HB::mesh.entries[index].criticalPending);
  uint8_t bytes[44] = {};
  uint8_t slot = HB::rxHead;
  HB::onRxDone(bytes, 44, 0, 5);
  CHECK(HB::rxRing[slot].rssi == HB::RSSI_INVALID &&
        HB::rxRing[slot].rawRssi == 0);
}
void heltecBuoyDisplaySessionIsolation() {
  HB::sourceSession = 0xAD6B6EC1UL;
  HB::haveDisplay = false;
  HB::retiredCursor = 0;
  memset(HB::retiredSessions, 0, sizeof(HB::retiredSessions));
  auto current = data(1);
  current.key.session = HB::sourceSession;
  HB::updateDisplayFrame(current, 100);
  CHECK(HB::haveDisplay && sf8::same(HB::displayed.key, current.key));
  auto old = current;
  old.sender = sf8::R2;
  old.key.session = 0xC79A00DFUL;
  old.key.id = 3;
  HB::updateDisplayFrame(old, 200);
  CHECK(sf8::same(HB::displayed.key, current.key) && HB::displayAt == 100);
  CHECK(HB::retiredCursor == 0);
  current.key.id = 5;
  HB::updateDisplayFrame(current, 300);
  CHECK(sf8::same(HB::displayed.key, current.key) && HB::displayAt == 300);
  old.type = sf8::ACK_MOTHER;
  old.key.id = 999;
  HB::updateDisplayFrame(old, 400);
  CHECK(sf8::same(HB::displayed.key, current.key));
  auto foreign = current;
  foreign.key.source = sf8::R2;
  foreign.key.id = 999;
  HB::updateDisplayFrame(foreign, 500);
  CHECK(sf8::same(HB::displayed.key, current.key));
  HB::updateDisplayFrame(current, 600);
  CHECK(HB::displayAt == 300); // duplicate does not refresh sample age
  oledText.clear();
  HB::showStatus();
  CHECK(contains("ID:5"));
  // Old data arriving before any current display must also be ignored.
  HB::haveDisplay = false;
  HB::updateDisplayFrame(old, 700);
  CHECK(!HB::haveDisplay);
  HB::updateDisplayFrame(current, 800);
  CHECK(HB::haveDisplay && sf8::same(HB::displayed.key, current.key));
}
void gnssPowerSequence() {
  // Exercise the real GNSS initializer, not a no-op substitute. ESP32 3.x
  // rejects digitalWrite before the pin has been registered as GPIO.
  for (int pin : {34, 40, 42}) {
    pinModes[pin] = INPUT;
    pinLevels[pin] = LOW;
  }
  strictGpioWrites = true;
  rejectedGpioWrites = 0;
  uint32_t started = millis();
  unsigned resetLowMs = 0;
  Serial1.output.clear();
  Serial1.txOnlyFlushes = 0;
  tickHook = [&]() {
    CHECK(pinLevels[34] == LOW && pinLevels[40] == HIGH);
    if (pinLevels[42] == LOW) ++resetLowMs;
  };
  HB::buoyGnssBegin();
  tickHook = nullptr;
  strictGpioWrites = false;
  CHECK(rejectedGpioWrites == 0);
  CHECK(millis() - started == 1900 && resetLowMs == 150);
  CHECK(pinLevels[34] == LOW && pinLevels[40] == HIGH && pinLevels[42] == HIGH);
  CHECK(Serial1.output == "$PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0*02\r\n"
                          "$PCAS06,0*1B\r\n");
  CHECK(Serial1.txOnlyFlushes == 2);
  CHECK(Serial1.uartBaud == 9600 && Serial1.uartRx == 39 && Serial1.uartTx == 38);
}
void buoyReliableParity() {
  B::mesh = sf8::Mesh(sf8::BUOY, 123);
  HB::mesh = sf8::Mesh(sf8::BUOY, 123);
  B::mesh.start(0);
  HB::mesh.start(0);
  auto original = data(1);
  int a = B::mesh.originate(original, 0);
  int b = HB::mesh.originate(original, 0);
  CHECK(a >= 0 && b >= 0);
  // Same seed and no link: fast retries and subsequent critical probes
  // must produce identical wire frames and schedules on both buoy adapters.
  for (uint32_t now = 500; now <= 180000; now += 500) {
    sf8::Frame ra = {}, hb = {};
    bool ar = B::mesh.poll(now, false, ra);
    bool br = HB::mesh.poll(now, false, hb);
    CHECK(ar == br);
    if (ar) {
      uint8_t ab[44], bb[44];
      size_t an = sf8::encode(ra, ab), bn = sf8::encode(hb, bb);
      CHECK(an == bn && !memcmp(ab, bb, an) && ra.type != sf8::ACK_NEXT);
      B::mesh.txFinished(now + 340, true);
      HB::mesh.txFinished(now + 340, true);
    }
  }
  CHECK(B::mesh.entries[a].criticalPending && HB::mesh.entries[b].criticalPending);
  auto echo = original;
  echo.sender = sf8::R2;
  echo.hop = 1;
  echo.ttl = 2;
  receive(B::mesh, echo, 181000);
  receive(HB::mesh, echo, 181000);
  CHECK(B::mesh.entries[a].nextHopConfirmed && HB::mesh.entries[b].nextHopConfirmed);
  CHECK(!B::mesh.entries[a].motherConfirmed && !HB::mesh.entries[b].motherConfirmed);
  auto receipt = original;
  receipt.type = sf8::ACK_MOTHER;
  receipt.sender = sf8::MOTHER;
  receipt.key.session++; // stale/different session must not confirm this SOS.
  receive(B::mesh, receipt, 182000);
  receive(HB::mesh, receipt, 182000);
  CHECK(!B::mesh.entries[a].motherConfirmed && !HB::mesh.entries[b].motherConfirmed);
  receipt.key = original.key;
  receive(B::mesh, receipt, 183000);
  receive(HB::mesh, receipt, 183000);
  CHECK(B::mesh.entries[a].motherConfirmed && HB::mesh.entries[b].motherConfirmed);
  CHECK(!B::mesh.entries[a].criticalPending && !HB::mesh.entries[b].criticalPending);
  CHECK(B::mesh.stats.ackScheduled == 0 && HB::mesh.stats.ackScheduled == 0);
}
void firstFixLabels() {
  simNow = 6000;
  const uint32_t s1 = 0x9A110001UL;
  const uint32_t s2 = 0x9A110002UL;
  auto frame = [](uint32_t id, uint32_t session, uint8_t event) {
    auto f = data(id);
    f.key.session = session;
    f.event = event;
    f.flags = sf8::HAS_FIRST | sf8::HAS_LATEST;
    f.firstLat = 160000000;
    f.firstLon = 1080000000;
    f.lat = 160735000;
    f.lon = 1081370000;
    return f;
  };

  // R2: the first-fix page follows the FIRST_FIX ID, not the later POSITION ID.
  memset(R2::firstFixIds, 0, sizeof(R2::firstFixIds));
  R2::firstFixCursor = 0;
  R2::displayed = frame(25, s1, sf8::POSITION);
  R2::haveDisplay = true;
  R2::displayAt = simNow;
  R2::updateDisplayFrame(frame(26, s1, sf8::FIRST_FIX), simNow);
  R2::updateDisplayFrame(frame(27, s1, sf8::POSITION), simNow);
  oledText.clear();
  R2::showStatus();
  CHECK(contains("FIRST GPS"));
  CHECK(contains("FF ID:26"));
  CHECK(!contains("FF ID:27"));
  CHECK(contains("SRC:01 S:0001"));
  CHECK(!contains("FIRST FIX ID:"));
  R2::displayed = frame(28, s2, sf8::POSITION);
  R2::displayAt = simNow;
  oledText.clear();
  R2::showStatus();
  CHECK(contains("FF ID:--"));
  CHECK(!contains("FF ID:28"));

  // Mother: same display-only rule.
  memset(M::firstFixIds, 0, sizeof(M::firstFixIds));
  M::firstFixCursor = 0;
  M::displayed = frame(25, s1, sf8::POSITION);
  M::haveDisplay = true;
  M::displayAt = simNow;
  M::updateDisplayFrame(frame(26, s1, sf8::FIRST_FIX), simNow);
  M::updateDisplayFrame(frame(27, s1, sf8::POSITION), simNow);
  oledText.clear();
  M::showStatus();
  CHECK(contains("FIRST GPS"));
  CHECK(contains("FF ID:26"));
  CHECK(!contains("FF ID:27"));
  CHECK(contains("SRC:01 S:0001"));
  CHECK(!contains("FIRST FIX ID:"));
  M::displayed = frame(28, s2, sf8::POSITION);
  M::displayAt = simNow;
  oledText.clear();
  M::showStatus();
  CHECK(contains("FF ID:--"));
  CHECK(!contains("FF ID:28"));

  // Buoy: same rule for its local session; foreign sessions stay rejected.
  HB::sourceSession = s1;
  HB::haveDisplay = false;
  HB::retiredCursor = 0;
  memset(HB::retiredSessions, 0, sizeof(HB::retiredSessions));
  memset(HB::firstFixIds, 0, sizeof(HB::firstFixIds));
  HB::firstFixCursor = 0;
  HB::updateDisplayFrame(frame(25, s1, sf8::POSITION), simNow);
  HB::updateDisplayFrame(frame(26, s1, sf8::FIRST_FIX), simNow);
  HB::updateDisplayFrame(frame(27, s1, sf8::POSITION), simNow);
  oledText.clear();
  HB::showStatus();
  CHECK(contains("FIRST GPS"));
  CHECK(contains("FF ID:26"));
  CHECK(!contains("FF ID:27"));
  CHECK(contains("SRC:01 S:0001"));
  CHECK(!contains("FIRST FIX ID:"));
  HB::sourceSession = s2;
  HB::displayed = frame(28, s2, sf8::POSITION);
  HB::haveDisplay = true;
  HB::displayAt = simNow;
  oledText.clear();
  HB::showStatus();
  CHECK(contains("FF ID:--"));
  CHECK(!contains("FF ID:28"));
}

int main() {
  implicitAckForwarding();
  probes();
  uiAndDiagnostics();
  heltecBuoyDelivery();
  heltecBuoyDisplaySessionIsolation();
  gnssPowerSequence();
  buoyReliableParity();
  firstFixLabels();
  std::cout << "V8.1 targeted assertions: " << count << " PASS\n";
}
