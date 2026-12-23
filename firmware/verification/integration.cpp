#include "all.inc"
#include <iostream>
int main() {
  B::Radio.id = 0;
  R::Radio.id = 1;
  R2::Radio.id = 2;
  M::Radio.id = 3;
  // Reverse-only physical route. Mother cannot directly hear the buoy or R2.
  canReach = [](int a, int b, uint8_t, const std::vector<uint8_t> &) {
    return (a == 0 && b == 2) || (a == 2 && b == 0) || (a == 2 && b == 1) ||
           (a == 1 && b == 2) || (a == 1 && b == 3) || (a == 3 && b == 1);
  };
  R::setup();
  M::setup();
  R2::setup();
  B::setup();
  assert(displayInitCount == 3);
  assert(pinModes[Vext] == OUTPUT && pinLevels[Vext] == LOW);
  assert(pinModes[LED] == OUTPUT);
  assert(wireEndTransmissionResult == 0);
  bool fixed = false;
  uint32_t start = simNow;
  for (int tick = 0; simNow - start < 180000; tick++) {
    advanceMedium();
    B::Radio.pump();
    if (!fixed && simNow - start > 10000) {
      fixed = true;
      B::gps.location.valid = true;
      B::gps.location.updated = true;
      B::gps.location.at = simNow;
      B::gps.location.latitude = 16.1234567;
      B::gps.location.longitude = 108.7654321;
    }
    B::loop();
    R::loop();
    R2::loop();
    M::loop();
  }
  assert(B::firstFixPublished);
  assert(B::firstLat == 161234567);
  assert(B::firstLon == 1087654321);
  assert(M::haveDisplay);
  assert(M::displayed.key.session == B::sourceSession);
  assert(M::displayed.flags & sf8::HAS_FIRST);
  assert(M::displayed.firstLat == B::firstLat);
  assert(M::displayed.firstLon == B::firstLon);
  assert(R::haveDisplay && R2::haveDisplay);
  unsigned motherKnown = 0;
  for (auto &e : B::mesh.entries)
    if (e.used && e.motherConfirmed)
      motherKnown++;
  assert(motherKnown > 0);
  assert(!B::rxOverflow && !R::rxOverflow && !R2::rxOverflow && !M::rxOverflow);
  std::cout << "All four full sketches compiled with host hardware "
               "stubs.\nReverse-route integration with GPS first-fix and "
               "periodic updates: PASS\nMother-confirmed entries at buoy: "
            << motherKnown << "\n";
  // Receipt arrives during ACK wait: app dispatcher must retain and act on it.
  sf8::Frame f = sf8::Frame{};
  f.type = sf8::ACK_MOTHER;
  f.sender = sf8::MOTHER;
  f.destination = sf8::BROADCAST;
  f.ttl = 3;
  f.key = {1, B::sourceSession, 999};
  f.event = sf8::ALERT;
  uint8_t buf[sf8::DATA_LEN];
  size_t n = sf8::encode(f, buf);
  R::queueRx(buf, uint16_t(n), -90, 5);
  R::loop();
  int i = R::mesh.find(f.key);
  assert(i >= 0 && R::mesh.entries[i].motherConfirmed);
  // Routine QUALITY_REPORT no longer creates return confirmations. DATA ACK
  // handling above remains the delivery evidence used by the observer.
  // No stale session UI rollback after a new direct SOS.
  sf8::Frame latest = f;
  latest.type = sf8::DATA;
  latest.sender = sf8::BUOY;
  latest.key.session++;
  latest.key.id = 1;
  R::updateDisplayFrame(latest, simNow);
  R::updateDisplayFrame(f, simNow);
  assert(R::displayed.key.session == latest.key.session);
  std::cout
      << "Full-sketch dispatcher receipt and retired-session UI tests: PASS\n";
}
