// Read-only behavioral audit of the current firmware logging and JC parser.
#include "all.inc"
#include "../JC_DASHBOARD/SAFE_FISHER_JC/Telemetry.h"
#include <iostream>
struct OldRxItem {
  uint8_t bytes[48];
  uint16_t len;
  int16_t rssi;
  int8_t snr;
  uint32_t at;
};
int main() {
  std::cout << "RxItem old=" << sizeof(OldRxItem)
            << " current=" << sizeof(M::RxItem)
            << " ring=" << sizeof(M::rxRing) << "\n";
  assert(sizeof(B::RxItem)==sizeof(M::RxItem));
  assert(sizeof(R::RxItem)==sizeof(M::RxItem));
  assert(sizeof(R2::RxItem)==sizeof(M::RxItem));
  jc::Model model;
  model.ingest("[RX] t=1 node=F0 type=3 from=22 to=FF S=B0526CA3 ID=14 token=27 RSSI=-80 SNR=10",100);
  model.ingest("[RX] t=2 node=F0 type=3 from=22 to=FF S=B0526CA3 ID=14 token=28 RSSI=NA SNR=12 RSSI_RAW=0 RSSI_STATUS=NONNEGATIVE",400100);
  assert(model.nodes[2].at==400100 && model.nodes[2].signalAt==100);
  assert(model.nodes[2].rssi==-80 && model.nodes[2].snr==10);
  assert(jc::signalAgeSeconds(model.nodes[2],400100)==400);
  model.ingest("[RX] node=F0 from=22 RSSI=-85 SNR=11",401100);
  assert(model.nodes[2].signalAt==401100 && model.nodes[2].rssi==-85);
  M::logHead=M::logTail=0;
  M::logTelemetryDropped=M::logDropped=0;
  for(int i=0;i<200;i++) M::queueLog("[LINK] diagnostic pressure payload payload %d\n",i);
  assert(M::logDropped>0 && M::logTelemetryDropped==0);
  M::queueLog("[RX] node=F0 from=22 RSSI=-85 SNR=11\n");
  assert(M::logTelemetryDropped==0);
  std::cout << "JC new RX fields and telemetry reservation: PASS\n";
}
