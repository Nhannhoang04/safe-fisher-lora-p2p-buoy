#include "all.inc"
#include <cstdio>
#include <cstdlib>

// Compile this exact harness with observer enabled AND disabled, compare bytes.
// Fake time does not charge CPU instructions: equality is NOT timing proof on MCU.
int main(int argc, char **argv) {
  const bool usbBlocked = argc > 1 && std::atoi(argv[1]) != 0;
  Serial.connected = !usbBlocked; Serial.capacity = usbBlocked ? 0 : 64;
  B::Radio.id = 0; R::Radio.id = 1; R2::Radio.id = 2; M::Radio.id = 3;
  canReach = [](int a, int b, uint8_t, const std::vector<uint8_t> &) {
    return (a == 0 && b == 1) || (a == 1 && b == 0) ||
           (a == 1 && b == 2) || (a == 2 && b == 1) ||
           (a == 2 && b == 3) || (a == 3 && b == 2);
  };
  R::setup(); R2::setup(); B::setup();
  const uint32_t start = simNow;
  bool fixed = false, mother = false;
  size_t seen[4] = {};
  Endpoint *nodes[] = {&B::Radio, &R::Radio, &R2::Radio, &M::Radio};
  for (; simNow - start < 480000;) {
    advanceMedium(); B::Radio.pump();
    if (!fixed && simNow - start > 10000) {
      fixed = true; B::gps.location.valid = B::gps.location.updated = true;
      B::gps.location.at = simNow;
    }
    if (!mother && simNow - start > 360000) { mother = true; M::setup(); }
    B::loop(); R::loop(); R2::loop(); if (mother) M::loop();
    for (unsigned n = 0; n < 4; ++n)
      while (seen[n] < nodes[n]->sent.size()) {
        const auto &bytes = nodes[n]->sent[seen[n]++];
        std::printf("TX %u %lu ", n, (unsigned long)nodes[n]->txStarted);
        for (uint8_t b : bytes) std::printf("%02X", b);
        std::printf("\n");
      }
  }
  unsigned confirmed = 0;
  for (const auto &entry : B::mesh.entries)
    if (entry.used && entry.motherConfirmed) ++confirmed;
  assert(confirmed > 0);
  assert(!R::txWatchdogs && !R::rxOverflow);
#if SAFE_FISHER_RELAY_SOS_OBSERVER
  assert(R::relaySos.sessions() > 0 && R::relaySos.alarmActive());
#endif
  std::printf("CONFIRMED %u RX %lu TX %lu RETRY %lu RXDROP %lu WDT %lu\n", confirmed,
              (unsigned long)R::mesh.stats.rx, (unsigned long)R::mesh.stats.tx,
              (unsigned long)R::mesh.stats.criticalProbes,
              (unsigned long)R::rxOverflow, (unsigned long)R::txWatchdogs);
}
