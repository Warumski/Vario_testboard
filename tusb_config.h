#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

// For TCP_MSS, used below to size the NCM transfer blocks — same pattern
// TinyUSB's own net_lwip_webserver example uses.
#include "lwipopts.h"

#define CFG_TUSB_MCU                OPT_MCU_RP2040
#define CFG_TUSB_RHPORT0_MODE       OPT_MODE_DEVICE
#define CFG_TUD_ENDPOINT0_SIZE      64

/* Class Drivers */
#define CFG_TUD_CDC                 0
#define CFG_TUD_MSC                 0
#define CFG_TUD_HID                 0
#define CFG_TUD_MIDI                0
#define CFG_TUD_VENDOR              0
#define CFG_TUD_NET                 1

// Network class has 2 drivers, ECM/RNDIS and NCM — only one may be
// enabled at once (TinyUSB's net_device.h #errors otherwise). Switched
// from RNDIS to NCM for cross-platform support: Windows 10 1703+, macOS,
// Linux, Android, and iOS all have inbox NCM drivers, whereas RNDIS only
// ever worked on Windows.
#define CFG_TUD_ECM_RNDIS           0
#define CFG_TUD_NCM                 1

/* Buffer & Endpoint Configuration */
// CFG_TUD_NET_ENDPOINT_SIZE is defined by tinyusb's net_device.h itself
#define CFG_TUD_NET_MTU             1500

//--------------------------------------------------------------------
// NCM CLASS CONFIGURATION — see TinyUSB's class/net/ncm.h for tuning
//--------------------------------------------------------------------
// Must be >> MTU (fits one full datagram + NTB/NDP overhead). Deliberately
// the NCM1.0 spec's own minimum (2048), not TinyUSB's own net_lwip_webserver
// example value (2*TCP_MSS+100 = 3020) — kept small/conservative as a safety
// margin for the NTB divisor/alignment fields (see the Pico SDK's
// class/net/ncm_device.c, patched locally — that's where the actual fix
// for the KB5124008 Code 10 regression lives: wNdbIn/OutDivisor changed
// from 1 to 4. A feature-flag-gated NTB-parameter validation added to
// usbncm.sys checks those fields, among others, against an upper bound
// derived from this max size). Costs some batching efficiency (fewer
// datagrams per NTB) but nothing here needs the throughput 3020 bought.
#define CFG_TUD_NCM_IN_NTB_MAX_SIZE  2048
#define CFG_TUD_NCM_OUT_NTB_MAX_SIZE 2048
#define CFG_TUD_NCM_OUT_NTB_N        1
#define CFG_TUD_NCM_IN_NTB_N         1

#endif