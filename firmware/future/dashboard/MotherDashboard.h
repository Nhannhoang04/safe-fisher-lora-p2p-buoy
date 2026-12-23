#ifndef SAFE_FISHER_MOTHER_DASHBOARD_H
#define SAFE_FISHER_MOTHER_DASHBOARD_H

#include <stddef.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>

namespace sfdashboard {

struct MemberView {
  uint8_t id;
  bool seen;
  uint8_t quality;
  uint8_t currentSf;
  uint8_t recommendedSf;
  uint16_t pdrPermille;
  int16_t avgSnr10;
  int8_t minSnr;
  uint16_t ackPermille;
  uint16_t ageSec;
};

struct Snapshot {
  uint32_t uptimeMs;
  uint32_t protocolEpoch;
  uint8_t controlState;
  uint8_t networkQuality;
  uint8_t currentSf;
  uint8_t targetSf;
  uint8_t seenMask;
  uint8_t goodMask;
  uint8_t lastReason;
  bool switchingEnabled;
  bool sosActive;
  bool havePosition;
  int32_t latitudeE7;
  int32_t longitudeE7;
  uint32_t positionAgeSec;
  uint32_t meshRx;
  uint32_t meshTx;
  uint32_t meshErrors;
  uint32_t controlTx;
  uint32_t controlErrors;
  MemberView members[4];
};

inline const char *qualityName(uint8_t value) {
  return value == 1 ? "GOOD" : value == 2 ? "FAIR" : value == 3 ? "BAD"
                                                                     : "LEARNING";
}

inline const char *stateName(uint8_t value) {
  return value == 1 ? "STABLE"
         : value == 2 ? "VOTING"
         : value == 3 ? "ARMED"
         : value == 4 ? "TRANSITION"
         : value == 5 ? "FALLBACK"
                      : "LEARNING";
}

inline bool append(char *out, size_t capacity, size_t &used,
                   const char *format, ...) {
  if (used >= capacity)
    return false;
  va_list args;
  va_start(args, format);
  int written = vsnprintf(out + used, capacity - used, format, args);
  va_end(args);
  if (written < 0 || size_t(written) >= capacity - used) {
    out[capacity - 1] = 0;
    return false;
  }
  used += size_t(written);
  return true;
}

inline size_t renderJson(const Snapshot &s, char *out, size_t capacity) {
  if (!out || capacity < 2)
    return 0;
  size_t used = 0;
  bool ok = append(
      out, capacity, used,
      "{\"uptime_ms\":%lu,\"epoch\":%lu,\"state\":\"%s\","
      "\"network_quality\":\"%s\",\"current_sf\":%u,\"target_sf\":%u,"
      "\"seen_mask\":%u,\"good_mask\":%u,\"last_reason\":%u,"
      "\"switching_enabled\":%s,\"sos_active\":%s,"
      "\"position\":{\"valid\":%s,\"lat_e7\":%ld,\"lon_e7\":%ld,"
      "\"age_s\":%lu},\"mesh\":{\"rx\":%lu,\"tx\":%lu,"
      "\"errors\":%lu},\"control\":{\"tx\":%lu,\"errors\":%lu},"
      "\"members\":[",
      (unsigned long)s.uptimeMs, (unsigned long)s.protocolEpoch,
      stateName(s.controlState), qualityName(s.networkQuality), s.currentSf,
      s.targetSf, s.seenMask, s.goodMask, s.lastReason,
      s.switchingEnabled ? "true" : "false", s.sosActive ? "true" : "false",
      s.havePosition ? "true" : "false", (long)s.latitudeE7,
      (long)s.longitudeE7, (unsigned long)s.positionAgeSec,
      (unsigned long)s.meshRx, (unsigned long)s.meshTx,
      (unsigned long)s.meshErrors, (unsigned long)s.controlTx,
      (unsigned long)s.controlErrors);
  for (uint8_t i = 0; ok && i < 4; ++i) {
    const MemberView &m = s.members[i];
    ok = append(out, capacity, used,
                "%s{\"id\":%u,\"seen\":%s,\"quality\":\"%s\","
                "\"current_sf\":%u,\"recommended_sf\":%u,"
                "\"pdr_permille\":%u,\"avg_snr10\":%d,\"min_snr\":%d,"
                "\"ack_permille\":%u,\"age_s\":%u}",
                i ? "," : "", m.id, m.seen ? "true" : "false",
                qualityName(m.quality), m.currentSf, m.recommendedSf,
                m.pdrPermille, m.avgSnr10, m.minSnr, m.ackPermille, m.ageSec);
  }
  if (ok)
    ok = append(out, capacity, used, "]}");
  return ok ? used : 0;
}

// Served from Mother when the Wi-Fi transport is enabled. All operational
// controls are intentionally absent from this page.
inline const char *htmlPage() {
  return "<!doctype html><html><head><meta charset=utf-8>"
         "<meta name=viewport content='width=device-width,initial-scale=1'>"
         "<title>Safe Fisher</title><style>body{font:16px system-ui;"
         "max-width:900px;margin:24px auto;padding:0 16px;background:#07131d;"
         "color:#eaf6ff}h1{color:#53d8fb}.card{background:#102433;"
         "border:1px solid #24506a;border-radius:12px;padding:14px;"
         "margin:10px 0}table{width:100%;border-collapse:collapse}"
         "td,th{padding:8px;border-bottom:1px solid #24506a;text-align:left}"
         ".GOOD{color:#62e68b}.FAIR{color:#ffd166}.BAD{color:#ff6470}"
         "</style></head><body><h1>Safe Fisher Mother</h1>"
         "<div id=summary class=card>Connecting...</div>"
         "<div class=card><table><thead><tr><th>Node</th><th>Quality</th>"
         "<th>SF</th><th>PDR</th><th>SNR</th><th>Age</th></tr></thead>"
         "<tbody id=nodes></tbody></table></div><script>"
         "async function refresh(){try{let d=await(await fetch('/api/status',"
         "{cache:'no-store'})).json();summary.innerHTML=`State <b>${d.state}"
         "</b> | Network <b class=${d.network_quality}>${d.network_quality}"
         "</b> | SF${d.current_sf} | Epoch ${d.epoch} | SOS ${d.sos_active}"
         "`;nodes.innerHTML=d.members.map(n=>`<tr><td>${n.id}</td><td class="
         "${n.quality}>${n.quality}</td><td>${n.current_sf} / ${n."
         "recommended_sf}</td><td>${(n.pdr_permille/10).toFixed(1)}%</td>"
         "<td>${(n.avg_snr10/10).toFixed(1)}</td><td>${n.age_s}s</td></tr>`)."
         "join('')}catch(e){summary.textContent='Mother unavailable'};}"
         "setInterval(refresh,2000);refresh();</script></body></html>";
}

} // namespace sfdashboard
#endif
