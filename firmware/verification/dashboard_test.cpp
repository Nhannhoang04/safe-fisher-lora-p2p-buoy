#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../future/dashboard/MotherDashboard.h"

int main() {
  sfdashboard::Snapshot s = {};
  s.uptimeMs = 12345;
  s.protocolEpoch = 7;
  s.controlState = 1;
  s.networkQuality = 1;
  s.currentSf = 12;
  s.targetSf = 9;
  s.seenMask = s.goodMask = 15;
  s.sosActive = true;
  s.havePosition = true;
  s.latitudeE7 = 161234567;
  s.longitudeE7 = 1087654321;
  const uint8_t ids[4] = {1, 0x21, 0x22, 0xF0};
  for (int i = 0; i < 4; ++i) {
    s.members[i].id = ids[i];
    s.members[i].seen = true;
    s.members[i].quality = 1;
    s.members[i].currentSf = 12;
    s.members[i].recommendedSf = 9;
    s.members[i].pdrPermille = 1000;
    s.members[i].avgSnr10 = 75;
  }
  char json[2048];
  size_t n = sfdashboard::renderJson(s, json, sizeof(json));
  assert(n > 0 && n < sizeof(json));
  assert(strstr(json, "\"network_quality\":\"GOOD\"") != nullptr);
  assert(strstr(json, "\"lat_e7\":161234567") != nullptr);
  assert(strstr(json, "\"id\":240") != nullptr);
  assert(strstr(sfdashboard::htmlPage(), "/api/status") != nullptr);
  char tooSmall[32];
  assert(sfdashboard::renderJson(s, tooSmall, sizeof(tooSmall)) == 0);
  puts("Dashboard renderer assertions: PASS");
  return 0;
}
