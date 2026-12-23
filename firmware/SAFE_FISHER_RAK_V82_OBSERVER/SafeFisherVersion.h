#ifndef SAFE_FISHER_VERSION_H
#define SAFE_FISHER_VERSION_H

#define SAFE_FISHER_FIRMWARE_VERSION "9.0.1-sf8-reack-exp"
#define SAFE_FISHER_DATA_PROTOCOL_VERSION 8
#define SAFE_FISHER_CONTROL_PROTOCOL_VERSION 5

// Set through the build environment after the actual PCB/enclosure revision
// is known. Release builds must not retain this default.
#ifndef SAFE_FISHER_HARDWARE_REVISION
#define SAFE_FISHER_HARDWARE_REVISION "UNVALIDATED"
#endif

#endif
