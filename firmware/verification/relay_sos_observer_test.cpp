#include "../SAFE_FISHER_RELAY1_V82_OBSERVER/RelaySosObserver.h"
#include <cassert>
#include <cstdio>

static sf8::Frame frame(uint8_t event, uint32_t id, uint32_t session = 7) {
  sf8::Frame f = {};
  f.type = sf8::DATA; f.sender = sf8::BUOY; f.destination = sf8::BROADCAST;
  f.key = sf8::Key{sf8::BUOY, session, id}; f.ttl = sf8::MAX_HOPS;
  f.event = event;
  return f;
}
static sfrelay::Result put(sfrelay::Observer &o, sf8::Frame f, uint32_t at = 1000) {
  assert(o.enqueue(f, at)); return o.service();
}
int main() {
  sfrelay::Observer o;
  sf8::Frame a = frame(sf8::ALERT, 1);
  assert(put(o, a).change == sfrelay::NEW_SOS);
  assert(o.alarmActive() && o.sessions() == 1 && !o.get(0).haveLatest);
  assert(put(o, a).change != sfrelay::NEW_SOS && o.stats.newSos == 1);
  sf8::Frame fix = frame(sf8::FIRST_FIX, 2);
  fix.flags = sf8::HAS_LATEST | sf8::HAS_FIRST; // HAS_UTC is NOT required.
  fix.lat = fix.firstLat = 0; fix.lon = fix.firstLon = -123456789;
  fix.age = 7;
  assert(put(o, fix).change != sfrelay::NEW_SOS);
  assert(o.get(0).haveLatest && o.get(0).haveFirst && o.get(0).lat == 0);
  assert(o.gpsAgeSeconds(0, 11000) == 17);
  assert(o.gpsStale(0, 100000));
  put(o, a, 100000); // Late ALERT must not rejuvenate GPS.
  assert(o.gpsAgeSeconds(0, 100000) == 106 && o.gpsStale(0, 100000));
  sf8::Frame ack = fix; ack.type = sf8::ACK_MOTHER; ack.sender = sf8::MOTHER;
  put(o, ack, 100000);
  assert(o.get(0).firstAck && !o.get(0).alertAck && o.alarmActive());
  assert(o.gpsAgeSeconds(0, 100000) == 106);
  ack.key.id = 99; put(o, ack);
  assert(!o.get(0).alertAck);
  ack.key.session = 9; ack.key.id = 1; put(o, ack);
  assert(o.sessions() == 1 && !o.get(0).alertAck);

  for (uint32_t id = 3; id < 650; ++id) {
    sf8::Frame p = fix; p.event = sf8::POSITION; p.key.id = id;
    p.lat = int32_t(id); put(o, p, id * 1000);
  }
  put(o, fix, 700000); // No short-lived seen cache can cause a second alarm.
  assert(o.stats.newSos == 1 && o.get(0).latestId == 649);
  assert(o.get(0).firstLat == 0);
  assert(put(o, frame(sf8::ALERT, 700)).change == sfrelay::NEW_SOS);
  assert(o.get(0).ambiguous && !o.get(0).alertAck && o.stats.newSos == 2);
  assert(o.get(0).latestId == 649); // Old GPS remains session-scoped, not new-incident GPS.

  sfrelay::Observer first;
  assert(put(first, fix).change == sfrelay::NEW_SOS);
  assert(put(first, a).change != sfrelay::NEW_SOS);
  assert(first.stats.newSos == 1 && first.get(0).sawAlert);

  sfrelay::Observer orphan;
  sf8::Frame pos = fix; pos.event = sf8::POSITION; pos.key.id = 3;
  put(orphan, pos);
  assert(!orphan.alarmActive() && orphan.sessions() == 0);
  ack = fix; ack.type = sf8::ACK_MOTHER; ack.sender = sf8::MOTHER;
  put(orphan, ack);
  assert(!orphan.alarmActive() && orphan.sessions() == 0);
  put(orphan, fix);
  assert(orphan.get(0).firstAck && orphan.alarmActive());

  sfrelay::Observer late;
  put(late, a);
  pos = fix; pos.event = sf8::POSITION; pos.key.id = 3;
  pos.flags = sf8::HAS_LATEST; pos.lat = 333;
  put(late, pos, 2000); put(late, fix, 90000);
  assert(late.get(0).latestId == 3 && late.get(0).lat == 333);
  assert(late.get(0).haveFirst && late.get(0).firstLat == 0);
  assert(late.gpsAgeSeconds(0, 92000) == 97);

  sfrelay::Observer wrap;
  fix.age = 65535; put(wrap, fix);
  assert(wrap.gpsAgeSeconds(0, 2000) == UINT32_MAX);
  sfrelay::Observer wrap2;
  fix.age = 1; put(wrap2, fix, 0xfffffff0UL);
  assert(wrap2.gpsAgeSeconds(0, 1984) == 3);

  sfrelay::Observer full;
  for (uint32_t s = 1; s <= sfrelay::SESSION_CAPACITY; ++s)
    put(full, frame(sf8::ALERT, 1, s));
  assert(put(full, frame(sf8::ALERT, 1, 99)).change == sfrelay::OVERLOAD);
  assert(full.stats.sessionFull == 1 && full.incomplete() && full.alarmActive());
  assert(full.sessions() == sfrelay::SESSION_CAPACITY && full.get(0).session == 1);

  sfrelay::Observer queue;
  for (uint8_t n = 0; n < sfrelay::CRITICAL_CAPACITY; ++n) assert(queue.enqueue(a, n));
  assert(!queue.enqueue(a, 99) && queue.stats.criticalDrop == 1);
  assert(queue.incomplete() && queue.alarmActive());
  assert(queue.queuedCritical() == sfrelay::CRITICAL_CAPACITY);
  queue.service(); assert(queue.queuedCritical() == sfrelay::CRITICAL_CAPACITY - 1);

  sfrelay::Observer coalesce;
  put(coalesce, a);
  for (uint32_t id = 3; id < 50; ++id) {
    pos.key.id = id; assert(coalesce.enqueue(pos, id));
  }
  assert(coalesce.stats.coalesced == 46);
  coalesce.service(); assert(coalesce.get(0).latestId == 49);
  sf8::Frame self = a; self.sender = sf8::R1;
  assert(!coalesce.enqueue(self, 1));
  self.sender = sf8::BUOY; self.event = sf8::HEARTBEAT;
  assert(!coalesce.enqueue(self, 1));
  self.type = sf8::ACK_NEXT;
  assert(!coalesce.enqueue(self, 1));

  sfrelay::Observer positionFull;
  for (uint32_t session = 1; session <= sfrelay::POSITION_CAPACITY; ++session) {
    pos.key.session = session; assert(positionFull.enqueue(pos, 1000));
  }
  pos.key.session = 99;
  assert(!positionFull.enqueue(pos, 1000) && positionFull.stats.positionDrop == 1);
  assert(positionFull.enqueue(a, 1001)); // POSITION overload cannot fill critical queue.
  assert(positionFull.service().change == sfrelay::NEW_SOS);
  assert(positionFull.queuedCritical() == 0 && positionFull.incomplete());

  sfrelay::Observer proofFull;
  for (uint32_t id = 10; id < 19; ++id) { ack.key.id = id; put(proofFull, ack); }
  assert(proofFull.stats.proofFull == 1 && proofFull.incomplete());
  sfrelay::Observer routine;
  for (uint32_t id = 1; id < 1000; ++id) {
    ack.event = sf8::POSITION; ack.key.id = id; put(routine, ack);
  }
  assert(!routine.incomplete() && !routine.alarmActive());
  assert(routine.stats.proofFull == 0);
  std::printf("Relay SOS observer: duplicate/order/ACK/GPS/wrap/capacity PASS; SRAM=%u bytes (HOST ONLY)\n",
              unsigned(sizeof(sfrelay::Observer)));
}
