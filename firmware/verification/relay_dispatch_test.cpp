#include "all.inc"
#include <cstdio>

int main() {
  R::Radio.id = 1; R::setup();
  Serial.connected = false; Serial.capacity = 0;
  sf8::Frame f = {};
  f.type = sf8::DATA; f.sender = sf8::BUOY; f.destination = sf8::BROADCAST;
  f.key = sf8::Key{sf8::BUOY, 0xBA858A2C, 1};
  f.event = sf8::ALERT; f.ttl = sf8::MAX_HOPS;
  uint8_t bytes[sf8::DATA_LEN];
  const uint16_t n = uint16_t(sf8::encode(f, bytes));
  bytes[1] = 99;
  R::queueRx(bytes, n, -90, 5); R::loop();
  assert(R::relaySos.stats.accepted == 0);
  sf8::encode(f, bytes); R::queueRx(bytes, n, -90, 5); R::loop();
  assert(R::mesh.find(f.key) >= 0 && R::relaySos.stats.accepted == 1);
  for (unsigned t = 0; t < 20; ++t) R::loop();
  assert(R::relaySos.sessions() == 1 && R::relaySos.stats.newSos == 1);
  R::queueRx(bytes, n, -90, 5); R::loop();
  assert(R::relaySos.stats.newSos == 1);
  // Existing decoder accepts self rebroadcast format, core rejects self;
  // observer must also ignore it without relying only on idx >= 0.
  f.sender = sf8::R1; f.hop = 1; f.ttl = 2;
  sf8::encode(f, bytes); R::queueRx(bytes, n, -90, 5); R::loop();
  assert(R::relaySos.stats.accepted == 2);
  // UI overload is confined to observer storage; core must still see receipt.
  f.type = sf8::ACK_MOTHER; f.sender = sf8::MOTHER; f.hop = 0; f.ttl = 3;
  for (uint8_t i = 0; i < sfrelay::CRITICAL_CAPACITY + 2; ++i)
    R::relaySos.enqueue(f, simNow);
  assert(R::relaySos.incomplete());
  sf8::encode(f, bytes); R::queueRx(bytes, n, -90, 5); R::loop();
  const int idx = R::mesh.find(f.key);
  assert(idx >= 0 && R::mesh.entries[idx].motherConfirmed);
  assert(!R::rxOverflow && !R::txWatchdogs);
  std::puts("Relay hook: validated RX/self rejection/duplicate/UI full/USB blocked ACK dispatch PASS (HOST ONLY)");
}
