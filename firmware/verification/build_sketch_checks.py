from pathlib import Path


VERIFY_DIR = Path(__file__).resolve().parent
ROOT = VERIFY_DIR.parent
SKETCHES = (
    ("SAFE_FISHER_RAK_V82_OBSERVER", "B"),
    ("SAFE_FISHER_RELAY1_V82_OBSERVER", "R"),
    ("SAFE_FISHER_RELAY2_V31_V82_OBSERVER", "R2"),
    ("SAFE_FISHER_MOTHER_V4_V82_OBSERVER", "M"),
    ("SAFE_FISHER_HELTEC_V4_BUOY", "HB"),
)

for name, _ in SKETCHES:
    assert (ROOT/name/'DockReportV1.h').read_bytes() == (ROOT/SKETCHES[0][0]/'DockReportV1.h').read_bytes()
core = (VERIFY_DIR / "mesh_core.h").read_bytes()
observer = (ROOT / SKETCHES[0][0] / "AdaptiveSfManager.h").read_bytes()
control = (ROOT / SKETCHES[0][0] / "AdaptiveControlPlane.h").read_bytes()
button = (ROOT / SKETCHES[0][0] / "SosButton.h").read_bytes()
heltec_ui = (ROOT / SKETCHES[0][0] / "HeltecBoardUi.h").read_bytes()
config = (ROOT / SKETCHES[0][0] / "SafeFisherConfig.h").read_bytes()
version = (ROOT / SKETCHES[0][0] / "SafeFisherVersion.h").read_bytes()
output = (
    '#define SAFE_FISHER_HOST_TEST 1\n'
    '#include "host.hpp"\n'
    '#include "mesh_core.h"\n'
    '#include "../SAFE_FISHER_RAK_V82_OBSERVER/AdaptiveSfManager.h"\n'
    '#include "../SAFE_FISHER_RAK_V82_OBSERVER/AdaptiveControlPlane.h"\n'
    '#include "../SAFE_FISHER_RAK_V82_OBSERVER/SosButton.h"\n'
    '#include "../SAFE_FISHER_RAK_V82_OBSERVER/HeltecBoardUi.h"\n'
    '#include "../SAFE_FISHER_RAK_V82_OBSERVER/SafeFisherConfig.h"\n'
    '#include "../SAFE_FISHER_RAK_V82_OBSERVER/SafeFisherVersion.h"\n'
)

output += '#include "../SAFE_FISHER_RELAY1_V82_OBSERVER/RelaySosObserver.h"\n'
output += '#include "../SAFE_FISHER_HELTEC_V4_BUOY/HallLedNoSleepConfig.h"\n'
output += '#include "../SAFE_FISHER_RAK_V82_OBSERVER/DockReportV1.h"\n'
output += '#include "../SAFE_FISHER_HELTEC_V4_BUOY/SafeFisherDockManager.h"\n'
output += '#include "../SAFE_FISHER_HELTEC_V4_BUOY/DockStatusTransport.h"\n'

for name, namespace in SKETCHES:
    sketch_dir = ROOT / name
    if namespace == "HB":
        for header in ("SafeFisherMeshV8.h", "AdaptiveSfManager.h",
                       "AdaptiveControlPlane.h", "SosButton.h", "HeltecBoardUi.h",
                       "SafeFisherConfig.h", "SafeFisherVersion.h"):
            assert f'#include "../{SKETCHES[0][0]}/{header}"' in (
                sketch_dir / header).read_text(encoding="utf-8")
        # The replacement buoy forwards directly to canonical SF8 headers.
        sketch_dir_for_headers = ROOT / SKETCHES[0][0]
    else:
        sketch_dir_for_headers = sketch_dir
    firmware_dir = sketch_dir
    sketch_dir = sketch_dir_for_headers
    assert (sketch_dir / "SafeFisherMeshV8.h").read_bytes() == core, (
        f"Core mismatch: {name}"
    )
    assert (sketch_dir / "AdaptiveSfManager.h").read_bytes() == observer, (
        f"Observer mismatch: {name}"
    )
    assert (sketch_dir / "AdaptiveControlPlane.h").read_bytes() == control, (
        f"Control-plane mismatch: {name}"
    )
    assert (sketch_dir / "SosButton.h").read_bytes() == button, (
        f"SOS button mismatch: {name}"
    )
    assert (sketch_dir / "HeltecBoardUi.h").read_bytes() == heltec_ui, (
        f"Heltec board UI mismatch: {name}"
    )
    assert (sketch_dir / "SafeFisherConfig.h").read_bytes() == config, (
        f"Configuration mismatch: {name}"
    )
    assert (sketch_dir / "SafeFisherVersion.h").read_bytes() == version, (
        f"Version mismatch: {name}"
    )

    sketch = (firmware_dir / f"{name}.ino").read_text(encoding="utf-8")
    sketch = "\n".join(
        '#include "../SAFE_FISHER_HELTEC_V4_BUOY/HallLedNoSleep.h"'
        if namespace == "HB" and line == '#include "HallLedNoSleep.h"' else line
        for line in sketch.splitlines()
        if not line.startswith("#include") or
        (namespace == "HB" and line == '#include "HallLedNoSleep.h"')
    )
    output += f"\nnamespace {namespace} {{\n"
    if namespace in ("B", "R", "R2", "M", "HB"):
        output += "FakeRadio Radio;\n"
        if namespace == "HB":
            output += "unsigned statusReadCalls=0,irqReadCalls=0;\n"
            output += "uint16_t SX126xGetIrqStatus(){++irqReadCalls;return uint16_t(Radio.irq);}\n"
        else:
            output += "uint16_t SX126xGetIrqStatus(){return uint16_t(Radio.irq);}\n"
    if namespace == "HB":
        output += (
            'void SX126xClearIrqStatus(uint16_t bits){Radio.irq &= ~bits;}\n'
            'static const int STDBY_XOSC=1;\n'
            'void SX126xSetStandby(int){++Radio.xoscExercises;Radio.startupXoscActive=true;Radio.evidenceErrors|=Radio.xoscExerciseErrors;}\n'
            'void SX126xClearDeviceErrors(){++Radio.clearDeviceErrorCalls;if(!Radio.clearDeviceErrorFails)Radio.evidenceErrors=Radio.clearReadbackErrors;if(Radio.afterClearDeviceErrors)Radio.afterClearDeviceErrors();}\n'
            'RadioStatus_t SX126xGetStatus(){++statusReadCalls;RadioStatus_t s={};s.Fields.ChipMode=uint8_t(Radio.forcedStatus?Radio.forcedStatus:(Radio.mode==Endpoint::RX?5:2));s.Fields.CmdStatus=Radio.statusTrailingCommand;return s;}\n'
            'struct FakeDockStatusIO { uint32_t elapsed=0,afterAt=0;unsigned position=0;uint8_t opcode=0;bool selected=false;\n'
            ' bool modeReadable()const{return Radio.statusReadable && !Radio.actualSleeping;}\n'
            ' bool busy()const{return position<2?elapsed<Radio.statusBusyBeforeUs:uint32_t(elapsed-afterAt)<Radio.statusBusyAfterUs;}\n'
            ' bool dio1()const{return Radio.statusDioOverride>=0?Radio.statusDioOverride!=0:Radio.irq!=0;}\n'
            ' uint32_t clockUs()const{return micros()+elapsed;} void pause(){++elapsed;}\n'
            ' void select(bool low){selected=low;if(low){position=0;++statusReadCalls;++Radio.statusSelects;}}\n'
            ' uint8_t transfer(uint8_t value){assert(selected);++Radio.statusTransfers;\n'
            '  const unsigned p=position++;if(p==0){opcode=value;return 0;}afterAt=elapsed;\n'
            '  if(opcode==0x1D){if(p<4)return 0;return uint8_t(p==4?Radio.evidenceSync>>8:Radio.evidenceSync);}\n'
            '  if(opcode==0x17){if(p==1)return 0;return uint8_t(p==2?Radio.evidenceErrors>>8:Radio.evidenceErrors);}\n'
            '  assert(opcode==0xC0 && p==1 && value==0);++Radio.statusFrames;\n'
            '  const int chip=Radio.statusSecondMode>=0 && Radio.statusFrames%2==0?Radio.statusSecondMode:(Radio.forcedStatus?Radio.forcedStatus:(Radio.startupXoscActive?3:(Radio.mode==Endpoint::RX?5:2)));\n'
            '  const uint8_t raw=Radio.forcedRawStatus>=0?uint8_t(Radio.forcedRawStatus):uint8_t((chip<<4)|(Radio.statusCommand<<1));\n'
            '  if(Radio.statusTransferHook)Radio.statusTransferHook();return raw;}\n'
            '};\n'
            'void SX126xGetRxBufferStatus(uint8_t* n,uint8_t* offset){*n=Radio.fifoBytes;*offset=0;}\n'
            'void SX126xCalibrateImage(uint32_t){++Radio.imageCalibrations;}\n'
            'void SX126xReadRegisters(uint16_t addr,uint8_t* p,uint16_t n){for(uint16_t i=0;i<n;i++)p[i]=Radio.badReadback?0:uint8_t(addr+i==REG_LR_SYNCWORD?LORA_MAC_PRIVATE_SYNCWORD>>8:LORA_MAC_PRIVATE_SYNCWORD);}\n'
            '#include "../SAFE_FISHER_HELTEC_V4_BUOY/BuoyHardware.h"\n'
            "int esp_reset_reason(){return fakeResetReason;}\n"
            "static const int ESP_RST_TASK_WDT=1;\n"
            "static const int ESP_RST_DEEPSLEEP=2;\n"
        )
    output += sketch + "\n}\n#undef SF8_ROLE\n"

with (VERIFY_DIR / "all.inc").open("w", encoding="utf-8", newline="\n") as bundle:
    bundle.write(output)
print("All distributed firmware headers match: PASS")
