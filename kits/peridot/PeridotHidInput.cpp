// SPDX-License-Identifier: BSD-2-Clause-Patent
// 24A446 arm64e IOHIDDevice bridge for peridot:
//  - Split Touch-only IOHIDDevice (Digitizer 0x0D/0x04, Report ID 1, 10 fingers)
//  - Split Consumer Buttons-only IOHIDDevice (Consumer 0x0C/0x01, Report ID 2, SM8635 SPMI PON/GPIO6)
//  - f107: Zero-flicker persistent on-screen diagnostic HUD (boot-arg hid-hud=1)
#include "OriginalHidDeviceABI.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSOrderedSet.h>
#include <libkern/c++/OSSerialize.h>
#include <libkern/c++/OSString.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <mach/kmod.h>
#include <libkern/libkern.h>
#include <libkern/OSKextLib.h>
#include <pexpert/pexpert.h>
#if __has_feature(ptrauth_calls)
#include <ptrauth.h>
#endif
#include "TouchBoard.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void native_hid_input_static_init(void) __asm__("__GLOBAL__sub_I_PeridotHidInput.cpp");
extern "C" void native_touch_set_sink(void (*sink)(void *), void *context) __attribute__((weak_import));
/* PERIDOT_F350_SENSOR_HID: ADSP QSH accel/gyro sample sink bridge */
typedef void (*peridot_sensor_hid_sink_t)(uint32_t kind, int32_t x, int32_t y, int32_t z, void *ctx);
extern "C" void peridot_sensor_set_hid_sink(peridot_sensor_hid_sink_t sink, void *ctx) __attribute__((weak_import));
extern "C" volatile uint32_t native_touch_seq, native_touch_count, native_touch_stage_req, native_touch_stage_done, native_touch_frames, native_touch_valid;
extern "C" volatile int native_touch_error;
extern "C" volatile int native_touch_last_x, native_touch_last_y;
extern "C" char native_touch_id_str[96];
extern "C" volatile int native_touch_xs[TB_TOUCH_SLOTS], native_touch_ys[TB_TOUCH_SLOTS], native_touch_ids[TB_TOUCH_SLOTS];

extern "C" void native_hid_hud_set_line(unsigned idx, const char *text, uint32_t bgraColor);
extern "C" void native_hid_hud_paint(int mustDraw);
extern "C" volatile uint32_t native_legacy_transfer_calls;
extern "C" {
struct srf90_err_entry {
    int pid;
    uint32_t sel;
    int32_t rc;
    char cls[28];
};
extern struct srf90_err_entry srf90_uc_errs[16];
extern volatile uint32_t srf90_uc_err_cnt;
extern volatile uint32_t srf90_mfb_total;
}

extern "C" int hid100_printf(const char *) __asm("_printf");
extern "C" int hid100_snprintf(char *, size_t, const char *, ...) __asm("_snprintf");

extern "C" {
volatile uint32_t native_hid_stage = 0;
volatile int32_t  native_hid_load_status = -1;
volatile int32_t  native_hid_matching_load_status = -1;
volatile int32_t  native_hid_event_load_status = -1;
volatile uint32_t native_hid_touch_reports = 0;
volatile uint32_t native_hid_btn_reports = 0;
volatile uint32_t native_hid_spmi_ok = 0;
volatile uint32_t native_hid_desc_calls = 0;
volatile int32_t  native_hid_last_hr = 0x7fffffff;
volatile int32_t  native_hid_last_thr = 0x7fffffff;
volatile int32_t  native_hid_last_bhr = 0x7fffffff;
volatile uint32_t native_hid_spmi_err = 0;
volatile uint32_t native_hid_spmi_ver = 0;
volatile uint32_t native_hid_spmi_apids = 0;
volatile int32_t  native_hid_spmi_pon_apid = -1;
volatile int32_t  native_hid_spmi_vol_apid = -1;
volatile uint32_t native_hid_spmi_pon_base = 0;
volatile uint32_t native_hid_spmi_vol_base = 0;
volatile uint32_t native_hid_spmi_pon_rt = 0;
volatile uint32_t native_hid_spmi_vol_rt = 0;
volatile uint32_t native_hid_spmi_last_st = 0;
volatile uint32_t native_hid_seen_mask = 0;
volatile uint32_t native_hid_cur_mask = 0;
volatile uint32_t native_hid_parent_is_res = 0;
volatile uint32_t native_hid_ts_ok = 0;
volatile uint32_t native_hid_bs_ok = 0;
volatile uint32_t native_hid_pers_ok = 0;
volatile uint32_t native_hid_as_ok = 0;
volatile uint32_t native_hid_gs_ok = 0;
volatile uint32_t native_hid_as_evdrv = 0;
volatile uint32_t native_hid_gs_evdrv = 0;
volatile uint32_t native_hid_accel_reports = 0;
volatile uint32_t native_hid_gyro_reports = 0;
volatile int32_t  native_hid_last_ahr = 0;
volatile int32_t  native_hid_last_ghr = 0;
volatile int32_t  native_hid_last_ax = 0;
volatile int32_t  native_hid_last_ay = 0;
volatile int32_t  native_hid_last_az = 0;
volatile int32_t  native_hid_last_gx = 0;
volatile int32_t  native_hid_last_gy = 0;
volatile int32_t  native_hid_last_gz = 0;
volatile uint32_t native_hid_os_ok = 0;
volatile uint32_t native_hid_os_evdrv = 0;
volatile uint32_t native_hid_as_open = 0;
volatile uint32_t native_hid_gs_open = 0;
volatile uint32_t native_hid_os_open = 0;
volatile uint32_t native_hid_orient_reports = 0;
volatile int32_t  native_hid_last_ohr = 0;
volatile uint32_t native_hid_cur_orient = 0;
volatile uint32_t native_hid_orient_ts_lo = 0;
extern void peridot_power_note_orient_change(void) __attribute__((weak_import));
volatile uint32_t native_hid_orient_changes = 0;
volatile uint32_t native_hid_dm_ok = 0;
volatile uint32_t native_hid_dm_evdrv = 0;
volatile uint32_t native_hid_dm_open = 0;
volatile uint32_t native_hid_dm_reports = 0;
volatile int32_t  native_hid_last_dmhr = 0;
volatile int32_t  native_hid_dm_qx_m = 0;
volatile int32_t  native_hid_dm_qy_m = 0;
volatile int32_t  native_hid_dm_qz_m = 0;
volatile int32_t  native_hid_dm_qw_m = 0;
volatile uint32_t native_hid_os_ri = 0;
volatile uint32_t native_hid_os_bi = 0;
/* PERIDOT_F528_ALS_PROX_HID: zero-init BSS telemetry (keeps PeridotHidInput.late.o __DATA,__data == 32 B) */
volatile uint32_t native_hid_als_ok = 0;
volatile uint32_t native_hid_als_evdrv = 0;
volatile uint32_t native_hid_als_open = 0;
volatile uint32_t native_hid_als_reports = 0;
volatile uint32_t native_hid_als_ev_dispatched = 0;
volatile int32_t  native_hid_last_alshr = 0;
volatile uint32_t native_hid_cur_lux = 0;
volatile uint32_t native_hid_als_ch0 = 0;
volatile uint32_t native_hid_als_ch1 = 0;
volatile uint32_t native_hid_prx_ok = 0;
volatile uint32_t native_hid_prx_evdrv = 0;
volatile uint32_t native_hid_prx_open = 0;
volatile uint32_t native_hid_prx_mode = 0;
volatile uint32_t native_hid_prx_sp_cnt = 0;
volatile uint32_t native_hid_prx_reports = 0;
volatile uint32_t native_hid_prx_ev_dispatched = 0;
volatile int32_t  native_hid_last_prxhr = 0;
volatile uint32_t native_hid_cur_prox = 0;
volatile uint32_t native_hid_prx_reason = 0;
extern volatile uint32_t peridot_display_off __attribute__((weak_import));
/* PERIDOT_F353_ORIENT_STABLE + PERIDOT_F354_ORIENT_INSTANT + PERIDOT_F373_SENSOR_RELEASE:
 * Lightweight release-mode DM6 + orientation summary (0 B __DATA,__data). */
extern "C" uint32_t peridot_hid_orient_hist_text(char *dst, uint32_t cap) {
    if (!dst || cap < 64u) return 0u;
    int n = hid100_snprintf(dst, cap,
                            "DM6-f361: ok=%u(ev=%u,op=%u) rep=%u(hr=0x%x) q=(%d,%d,%d,%d)m ori=%u chg=%u ri=%u bi=%u",
                            native_hid_dm_ok, native_hid_dm_evdrv, native_hid_dm_open,
                            native_hid_dm_reports, (unsigned)native_hid_last_dmhr,
                            native_hid_dm_qx_m, native_hid_dm_qy_m, native_hid_dm_qz_m, native_hid_dm_qw_m,
                            native_hid_cur_orient, native_hid_orient_changes,
                            native_hid_os_ri, native_hid_os_bi);
    if (n < 0) return 0u;
    uint32_t pos = ((uint32_t)n < cap) ? (uint32_t)n : (cap - 1u);
    dst[pos] = '\0';
    return pos;
}
}

namespace {

static uint8_t gTouchDesc[2048];
enum : uint16_t {
    kTouchLogMaxX = 12200u,  // 1220 px * 10 (<= 32767 to avoid IOHIDEventDriver <<16 signed overflow)
    kTouchLogMaxY = 27120u,  // 2712 px * 10 (<= 32767)
    kTouchPhysMaxX = 695u,   // 69.5 mm in 0.1 mm units (SI cm, exp -2)
    kTouchPhysMaxY = 1545u,  // 154.5 mm in 0.1 mm units (SI cm, exp -2)
    kTouchFingerDiam = 80u,  // 8.0 mm finger diameter -> 4.0 mm Major/MinorRadius
    kTouchReportBytes = 104u // 1 ID + 10*(1 flags + 1 id + 2 X + 2 Y + 2 W + 2 H) + 2 ScanTime + 1 Count
};
static size_t  gTouchDescLen = 0;

static const uint8_t gConsumerDesc[] = {
    0x05, 0x0C,             // Usage Page (Consumer)
    0x09, 0x01,             // Usage (Consumer Control)
    0xA1, 0x01,             // Collection (Application)
    0x85, 0x02,             //   Report ID (2)
    0x15, 0x00,             //   Logical Min (0)
    0x25, 0x01,             //   Logical Max (1)
    0x75, 0x01,             //   Report Size (1)
    0x95, 0x05,             //   Report Count (5)
    0x09, 0x30,             //   Usage (Power)
    0x09, 0xE9,             //   Usage (Volume Increment)
    0x09, 0xEA,             //   Usage (Volume Decrement)
    0x0A, 0x23, 0x02,       //   Usage (AC Home)
    0x09, 0x40,             //   Usage (Menu)
    0x81, 0x02,             //   Input (Data,Var,Abs)
    0x95, 0x03,             //   Report Count (3) pad
    0x81, 0x03,             //   Input (Const,Var,Abs)
    0xC0,                   // End Collection (Consumer)
};

// PERIDOT_F351_SENSOR_MOTION: iOS 27 locationd CLAccelerometer matches PrimaryUsagePage=0xFF00, PrimaryUsage=0x03
// while IOHIDEventDriver::parseAccelElement accepts 0x20/0x0453..0x0455 under any parent collection and
// dispatches standard kIOHIDEventTypeAccelerometer (0x0D) with X/Y/Z in g (Q16.16).
// Report layout (7 bytes): [id=3, int16_t ax_le, int16_t ay_le, int16_t az_le] in milli-g.
static const uint8_t gAccelDesc[] = {
    0x06, 0x00, 0xFF,       // Usage Page (0xFF00, AppleVendor)
    0x09, 0x03,             // Usage (0x03, Apple SPU Accelerometer)
    0xA1, 0x01,             // Collection (Application)
    0x85, 0x03,             //   Report ID (3)
    0x05, 0x20,             //   Usage Page (Sensor)
    0x16, 0x80, 0xC1,       //   Logical Min (-16000)
    0x26, 0x80, 0x3E,       //   Logical Max (+16000)
    0x36, 0x80, 0xC1,       //   Physical Min (-16000)
    0x46, 0x80, 0x3E,       //   Physical Max (+16000)
    0x55, 0x0D,             //   Unit Exponent (-3 => 10^-3 g)
    0x65, 0x00,             //   Unit (None => HUTRR39b default g)
    0x75, 0x10,             //   Report Size (16)
    0x95, 0x03,             //   Report Count (3)
    0x0A, 0x53, 0x04,       //   Usage (Acceleration Axis X)
    0x0A, 0x54, 0x04,       //   Usage (Acceleration Axis Y)
    0x0A, 0x55, 0x04,       //   Usage (Acceleration Axis Z)
    0x81, 0x02,             //   Input (Data,Var,Abs)
    0xC0,                   // End Collection
};

// PERIDOT_F351_SENSOR_MOTION: iOS 27 locationd CLGyro matches PrimaryUsagePage=0xFF00, PrimaryUsage=0x09
// while IOHIDEventDriver::parseGyroElement accepts 0x20/0x0457..0x0459 under any parent collection and
// dispatches standard kIOHIDEventTypeGyro (0x14) with X/Y/Z in deg/s (Q16.16).
// Report layout (13 bytes): [id=4, int32_t gx_le, int32_t gy_le, int32_t gz_le] in milli-deg/s.
static const uint8_t gGyroDesc[] = {
    0x06, 0x00, 0xFF,       // Usage Page (0xFF00, AppleVendor)
    0x09, 0x09,             // Usage (0x09, Apple SPU Gyroscope)
    0xA1, 0x01,             // Collection (Application)
    0x85, 0x04,             //   Report ID (4)
    0x05, 0x20,             //   Usage Page (Sensor)
    0x17, 0x80, 0x7B, 0xE1, 0xFF, //   Logical Min (-2000000)
    0x27, 0x80, 0x84, 0x1E, 0x00, //   Logical Max (+2000000)
    0x37, 0x80, 0x7B, 0xE1, 0xFF, //   Physical Min (-2000000)
    0x47, 0x80, 0x84, 0x1E, 0x00, //   Physical Max (+2000000)
    0x55, 0x0D,             //   Unit Exponent (-3 => 10^-3 deg/s)
    0x65, 0x00,             //   Unit (None => HUTRR39b default deg/s)
    0x75, 0x20,             //   Report Size (32)
    0x95, 0x03,             //   Report Count (3)
    0x0A, 0x57, 0x04,       //   Usage (Angular Velocity Axis X)
    0x0A, 0x58, 0x04,       //   Usage (Angular Velocity Axis Y)
    0x0A, 0x59, 0x04,       //   Usage (Angular Velocity Axis Z)
    0x81, 0x02,             //   Input (Data,Var,Abs)
    0xC0,                   // End Collection
};

// PERIDOT_F351_SENSOR_MOTION: iOS 27 locationd CLOrientationNotifier matches PrimaryUsagePage=0x20,
// PrimaryUsage=0x8A (Device Orientation) and expects kIOHIDEventTypeOrientation (0x0A) with field
// kIOHIDEventFieldOrientationDeviceOrientationUsage (0x000A0004) in [0x64..0x6A] (0=Unknown..6=FaceDown).
// Verified against 24A446 kernel IOHIDEventDriver::parseOrientationElement & dispatchOrientationEvent:
//   elements with UsagePage=0xFF0C, Usage=0x64..0x6A trigger rising-edge (0->1) orientation events!
// PERIDOT_F352_SENSOR_ORIENT_TS: iOS 27 locationd CLOrientationNotifier (0x1013e08bc)
// requires a child kIOHIDEventTypeVendorDefined event (UsagePage=0xFF15, Usage=0x0002,
// 8-byte monotonic uint64 timestamp); without it, 0x1013e08bc returns 0 and 100% of events
// are dropped as "Skipping stale orientation". 24A446 IOHIDEventDriver::parseVendorMessageElement
// natively turns any element under a Physical Collection (0xFF00/0x0023, AppleVendor/Message)
// into _vendorMessage.childElements and auto-appends it onto the Orientation event on Report ID 5.
// Report layout (10 bytes): [id=5, uint8_t bitmask (bit i => usage 0x64+i), le64 mono_ts].
static const uint8_t gOrientDesc[] = {
    0x05, 0x20,             // Usage Page (Sensor)
    0x09, 0x8A,             // Usage (Orientation: Device Orientation)
    0xA1, 0x01,             // Collection (Application)
    0x85, 0x05,             //   Report ID (5)
    0x06, 0x0C, 0xFF,       //   Usage Page (0xFF0C, AppleVendorSensor)
    0x19, 0x64,             //   Usage Minimum (0x64 = Unknown)
    0x29, 0x6A,             //   Usage Maximum (0x6A = FaceDown)
    0x15, 0x00,             //   Logical Min (0)
    0x25, 0x01,             //   Logical Max (1)
    0x75, 0x01,             //   Report Size (1)
    0x95, 0x07,             //   Report Count (7)
    0x81, 0x02,             //   Input (Data,Var,Abs)
    0x95, 0x01,             //   Report Count (1) padding
    0x81, 0x03,             //   Input (Const,Var,Abs)
    0x06, 0x00, 0xFF,       //   Usage Page (0xFF00, kHIDPage_AppleVendor)
    0x09, 0x23,             //   Usage (0x0023, kHIDUsage_AppleVendor_Message)
    0xA1, 0x00,             //   Collection (Physical)
    0x06, 0x15, 0xFF,       //     Usage Page (0xFF15, AppleVendorSensorTimestamp)
    0x09, 0x02,             //     Usage (0x0002, AOO Timestamp)
    0x15, 0x00,             //     Logical Min (0)
    0x26, 0xFF, 0x00,       //     Logical Max (255)
    0x75, 0x08,             //     Report Size (8)
    0x95, 0x08,             //     Report Count (8 -> 64-bit / 8-byte OSData)
    0x81, 0x02,             //     Input (Data,Var,Abs)
    0xC0,                   //   End Collection
    0xC0,                   // End Collection
};

// PERIDOT_F359_SPU_DEVMOTION6:
// iOS 27 locationd CLDeviceMotion::startFusion(mode=3, 6-Axis) on D17AP instantiates
// CLSensorFusionService6AxisSPU, which matches PrimaryUsagePage=0xFF0C, PrimaryUsage=0x05
// and decodes a 60-byte version=4 VendorDefined HID payload in populateDeviceMotion():
//   [0x00] uint8_t  version = 4
//   [0x0C] float[4] quaternion (qx, qy, qz, qw)   -> Sample+0x08
//   [0x1C] float[3] rotationRate (gx, gy, gz) rad/s -> Sample+0x28
//   [0x28] float[3] userAccel (ax, ay, az) g      -> Sample+0x18
// Without this device, RelDMService receives 0 Source IMU frames (latest_src_ts=0),
// causing 100% rejection of AirPods head-tracking Aux IMU packets.
// Placing the 60-byte Input Data element under Physical Collection (0xFF00/0x0023)
// causes IOHIDEventDriver::handleVendorMessageReport to dispatch a top-level
// kIOHIDEventTypeVendorDefined event carrying the exact 60-byte payload.
static const uint8_t gDevMotionDesc[] = {
    0x06, 0x0C, 0xFF,       // Usage Page (0xFF0C, AppleVendorSensor)
    0x09, 0x05,             // Usage (0x05, Apple SPU 6-Axis DeviceMotion)
    0xA1, 0x01,             // Collection (Application)
    0x85, 0x06,             //   Report ID (6)
    0x06, 0x00, 0xFF,       //   Usage Page (0xFF00, kHIDPage_AppleVendor)
    0x09, 0x23,             //   Usage (0x0023, kHIDUsage_AppleVendor_Message)
    0xA1, 0x00,             //   Collection (Physical)
    0x06, 0x0C, 0xFF,       //     Usage Page (0xFF0C, AppleVendorSensor)
    0x09, 0x05,             //     Usage (0x05, 6-Axis DeviceMotion payload)
    0x15, 0x00,             //     Logical Min (0)
    0x26, 0xFF, 0x00,       //     Logical Max (255)
    0x75, 0x08,             //     Report Size (8)
    0x95, 0x3C,             //     Report Count (60 bytes = version 4 struct)
    0x81, 0x02,             //     Input (Data,Var,Abs)
    0xC0,                   //   End Collection
    0xC0,                   // End Collection
};

// PERIDOT_F528_ALS_PROX_HID (Rev-4):
// 1) Proximity (PrimaryUsagePage=0xFF00, PrimaryUsage=0x0008, Placement=1):
//    Matched by 24A446 backboardd BKHIDUISensorController discrete prox matcher
//    (0x10003901c..0x1000395d0: DeviceUsagePage=0xFF00, DeviceUsage=0x0008, Placement=1).
//    IOHIDRootElementProcessor wraps IOHIDProximityElementProcessor output inside
//    kIOHIDEventTypeCollection (37), so Rev-4 uses the exact same proven 0xFF00/0x0023
//    VendorMessage pattern as gAlsDesc (32-byte payload => IOHIDEvent _capacity >= 64 B >= 24 B).
//    edge::dispatch rewrites it in-place into a top-level kIOHIDEventTypeProximity (14)
//    matching IOHIDEvent::proximityEvent (0xfffffff0099ea6a8..0xfffffff0099ea754) with
//    detectionMask=0x0040 (bit 6, ObjectWithinProximity) for BKHIDProximityEventProcessor.
static const uint8_t gProxDesc[] = {
    0x06, 0x00, 0xFF,       // Usage Page (0xFF00, AppleVendor)
    0x09, 0x08,             // Usage (0x08, AppleVendor Proximity — D17AP /arm-io/aop/iop-aop-nub/prox)
    0xA1, 0x01,             // Collection (Application)
    0x85, 0x07,             //   Report ID (7)
    0x06, 0x00, 0xFF,       //   Usage Page (0xFF00, kHIDPage_AppleVendor)
    0x09, 0x23,             //   Usage (0x0023, kHIDUsage_AppleVendor_Message)
    0xA1, 0x00,             //   Collection (Physical)
    0x06, 0x00, 0xFF,       //     Usage Page (0xFF00, AppleVendor)
    0x09, 0x08,             //     Usage (0x08, Proximity Event Payload)
    0x15, 0x00,             //     Logical Min (0)
    0x26, 0xFF, 0x00,       //     Logical Max (255)
    0x75, 0x08,             //     Report Size (8)
    0x95, 0x20,             //     Report Count (32 bytes => IOHIDEvent _capacity >= 64 B >= 24 B)
    0x81, 0x02,             //     Input (Data,Var,Abs)
    0xC0,                   //   End Collection
    0xC0,                   // End Collection (Application)
};

// 2) Ambient Light Sensor (PrimaryUsagePage=0xFF00, PrimaryUsage=0x0004):
//    24A446 IOHIDEventDriver has no ALS element processor; placing a 64-byte payload under
//    Physical Collection (0xFF00/0x0023) allocates an IOHIDEvent with _capacity >= 96 B (>= 80 B)
//    and invokes slot 198 (dispatchEvent), where edge::dispatch rewrites it in-place into an
//    exact Apple kIOHIDEventTypeAmbientLightSensor (12) event for CoreBrightness CBALSNode/CBALSEvent.
static const uint8_t gAlsDesc[] = {
    0x06, 0x00, 0xFF,       // Usage Page (0xFF00, AppleVendor)
    0x09, 0x04,             // Usage (0x04, AppleVendor AmbientLightSensor)
    0xA1, 0x01,             // Collection (Application)
    0x85, 0x08,             //   Report ID (8)
    0x06, 0x00, 0xFF,       //   Usage Page (0xFF00, kHIDPage_AppleVendor)
    0x09, 0x23,             //   Usage (0x0023, kHIDUsage_AppleVendor_Message)
    0xA1, 0x00,             //   Collection (Physical)
    0x06, 0x00, 0xFF,       //     Usage Page (0xFF00, AppleVendor)
    0x09, 0x04,             //     Usage (0x04, ALS Event Payload)
    0x15, 0x00,             //     Logical Min (0)
    0x26, 0xFF, 0x00,       //     Logical Max (255)
    0x75, 0x08,             //     Report Size (8)
    0x95, 0x40,             //     Report Count (64 bytes => IOHIDEvent _capacity >= 96 B)
    0x81, 0x02,             //     Input (Data,Var,Abs)
    0xC0,                   //   End Collection
    0xC0,                   // End Collection
};

enum : uint32_t {
    kAccelReportBytes     = 7u,
    kGyroReportBytes      = 13u,
    kOrientReportBytes    = 10u,
    kDevMotionPayloadLen  = 60u,
    kDevMotionReportBytes = 61u,
    kProxPayloadLen       = 32u,
    kProxReportBytes      = 33u,
    kAlsPayloadLen        = 64u,
    kAlsReportBytes       = 65u,
    kMaxSnsReportBytes    = 65u,
};

// Pure-integer IEEE-754 double bit encoder (zero FP/NEON registers in XNU kernel).
static inline uint64_t peridotU32ToF64Bits(uint32_t v) {
    if (v == 0u) return 0ULL;
    const int msb = 31 - __builtin_clz(v);
    const uint64_t exp = (uint64_t)(msb + 1023);
    const uint64_t frac = ((uint64_t)v ^ (1ULL << msb)) << (52 - msb);
    return (exp << 52) | frac;
}

// Pure-integer (zero FP/NEON register) Q24 fixed-point math for 6-Axis Mahony attitude fusion.
static inline uint64_t peridotIsqrt64(uint64_t n) {
    if (n == 0u) return 0u;
    uint64_t x = 1ULL << ((63 - __builtin_clzll(n)) / 2 + 1);
    for (int i = 0; i < 8; ++i) {
        uint64_t nx = (x + n / x) >> 1;
        if (nx >= x) break;
        x = nx;
    }
    return x;
}

static inline uint32_t peridotQ24ToF32Bits(int64_t val) {
    if (val == 0) return 0u;
    uint32_t sign = 0u;
    uint64_t u = (val < 0) ? (uint64_t)(-val) : (uint64_t)val;
    if (val < 0) sign = 0x80000000u;
    int msb = 63 - __builtin_clzll(u);
    int exp = (msb - 24) + 127;
    if (exp <= 0) return 0u;
    if (exp >= 255) return sign | 0x7f800000u;
    uint32_t mant = 0u;
    if (msb >= 23) {
        mant = (uint32_t)((u >> (msb - 23)) & 0x7fffffULL);
    } else {
        mant = (uint32_t)((u << (23 - msb)) & 0x7fffffULL);
    }
    return sign | ((uint32_t)exp << 23) | mant;
}

static inline void peridotPutLe32(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v & 0xffu);
    dst[1] = (uint8_t)((v >> 8) & 0xffu);
    dst[2] = (uint8_t)((v >> 16) & 0xffu);
    dst[3] = (uint8_t)((v >> 24) & 0xffu);
}

struct SensorSeqSlot {
    volatile uint32_t seq;
    volatile int32_t  x;
    volatile int32_t  y;
    volatile int32_t  z;
};

static SensorSeqSlot gSnsLatestAccel = { 0, 0, 0, 0 };
static SensorSeqSlot gSnsLatestGyro  = { 0, 0, 0, 0 };
static SensorSeqSlot gSnsLatestAls   = { 0, 0, 0, 0 };
static SensorSeqSlot gSnsLatestProx  = { 0, 0, 0, 0 };
static uint32_t      gSnsWakeToken   = 0;

static void buildTouchDescriptor() {
    if (gTouchDescLen) return;
    size_t n = 0;
    auto put = [&](const uint8_t *b, size_t l) {
        for (size_t i = 0; i < l && n < sizeof(gTouchDesc); ++i) gTouchDesc[n++] = b[i];
    };
    static const uint8_t hdr[] = {
        0x05, 0x0D,             // Usage Page (Digitizers)
        0x09, 0x04,             // Usage (Touch Screen)
        0xA1, 0x01,             // Collection (Application)
        0x85, 0x01,             //   Report ID (1)
    };
    static const uint8_t finger[] = {
        0x05, 0x0D,             //   Usage Page (Digitizers)
        0x09, 0x22,             //   Usage (Finger)
        0xA1, 0x02,             //   Collection (Logical)
        0x09, 0x42,             //     Usage (Tip Switch)
        0x09, 0x32,             //     Usage (In Range)
        0x09, 0x47,             //     Usage (Touch Valid / Confidence)
        0x15, 0x00,             //     Logical Min (0)
        0x25, 0x01,             //     Logical Max (1)
        0x35, 0x00,             //     Physical Min (0)
        0x45, 0x00,             //     Physical Max (0)
        0x55, 0x00,             //     Unit Exponent (0)
        0x65, 0x00,             //     Unit (None)
        0x75, 0x01,             //     Report Size (1)
        0x95, 0x03,             //     Report Count (3)
        0x81, 0x02,             //     Input (Data,Var,Abs)
        0x95, 0x05,             //     Report Count (5) pad
        0x81, 0x03,             //     Input (Const,Var,Abs)
        0x09, 0x51,             //     Usage (Contact Identifier)
        0x75, 0x08,             //     Report Size (8)
        0x95, 0x01,             //     Report Count (1)
        0x26, 0xFF, 0x00,       //     Logical Max (255)
        0x81, 0x02,             //     Input (Data,Var,Abs)
        0x05, 0x01,             //     Usage Page (Generic Desktop)
        0x55, 0x0E,             //     Unit Exponent (-2 => 0.01 cm = 0.1 mm)
        0x65, 0x11,             //     Unit (SI Linear: cm)
        0x09, 0x30,             //     Usage (X)
        0x15, 0x00,             //     Logical Min (0)
        0x26, 0xA8, 0x2F,       //     Logical Max (12200)
        0x35, 0x00,             //     Physical Min (0)
        0x46, 0xB7, 0x02,       //     Physical Max (695 => 69.5 mm)
        0x75, 0x10,             //     Report Size (16)
        0x95, 0x01,             //     Report Count (1)
        0x81, 0x02,             //     Input (Data,Var,Abs)
        0x09, 0x31,             //     Usage (Y)
        0x26, 0xF0, 0x69,       //     Logical Max (27120)
        0x46, 0x09, 0x06,       //     Physical Max (1545 => 154.5 mm)
        0x81, 0x02,             //     Input (Data,Var,Abs)
        0x05, 0x0D,             //     Usage Page (Digitizers)
        0x09, 0x48,             //     Usage (Width -> MajorRadius/MinorRadius)
        0x09, 0x49,             //     Usage (Height -> MajorRadius/MinorRadius)
        0x26, 0x09, 0x06,       //     Logical Max (1545 => 154.5 mm)
        0x46, 0x09, 0x06,       //     Physical Max (1545 => 154.5 mm)
        0x75, 0x10,             //     Report Size (16)
        0x95, 0x02,             //     Report Count (2)
        0x81, 0x02,             //     Input (Data,Var,Abs)
        0x35, 0x00,             //     Reset Physical Min (0)
        0x45, 0x00,             //     Reset Physical Max (0)
        0x55, 0x00,             //     Reset Unit Exponent (0)
        0x65, 0x00,             //     Reset Unit (None)
        0xC0,                   //   End Collection (Logical)
    };
    static const uint8_t touchTail[] = {
        0x05, 0x0D,             //   Usage Page (Digitizers)
        0x09, 0x56,             //   Usage (Scan Time, 100 us ticks)
        0x55, 0x0C,             //   Unit Exponent (-4 => 100 us)
        0x66, 0x01, 0x10,       //   Unit (SI Time: seconds)
        0x15, 0x00,             //   Logical Min (0)
        0x26, 0xFF, 0x7F,       //   Logical Max (32767, non-negative signed)
        0x35, 0x00,             //   Physical Min (0)
        0x46, 0xFF, 0x7F,       //   Physical Max (32767)
        0x75, 0x10,             //   Report Size (16)
        0x95, 0x01,             //   Report Count (1)
        0x81, 0x02,             //   Input (Data,Var,Abs)
        0x35, 0x00,             //   Reset Physical Min (0)
        0x45, 0x00,             //   Reset Physical Max (0)
        0x55, 0x00,             //   Reset Unit Exponent (0)
        0x65, 0x00,             //   Reset Unit (None)
        0x09, 0x54,             //   Usage (Contact Count)
        0x15, 0x00,             //   Logical Min (0)
        0x25, 0x0A,             //   Logical Max (10)
        0x75, 0x08,             //   Report Size (8)
        0x95, 0x01,             //   Report Count (1)
        0x81, 0x02,             //   Input (Data,Var,Abs)
        0xC0,                   // End Collection (Touch Screen)
    };
    put(hdr, sizeof(hdr));
    for (unsigned i = 0; i < TB_TOUCH_SLOTS; ++i) put(finger, sizeof(finger));
    put(touchTail, sizeof(touchTail));
    gTouchDescLen = n;
}

// ---- Minimal read-only SPMI PMIC Arbiter v7 observer (same layout as BootResetCore.h) ----
enum : uint32_t {
    kSpmiCoreBase = 0x0c400000u, kSpmiCoreSize = 0x3000u,
    kSpmiCnfgBase = 0x0c42d000u, kSpmiCnfgSize = 0x4000u,
    kSpmiObsBase  = 0x0c440000u, kSpmiObsSize  = 0x40000u,
    kSpmiFeatures = 0x0004u,
    kSpmiApidMap  = 0x2000u,
    kSpmiCmd      = 0x00u,
    kSpmiStatus   = 0x08u,
    kSpmiRdata0   = 0x18u,
};

struct SpmiObserver {
    IOMemoryMap *mCore = nullptr, *mObs = nullptr;
    volatile uint32_t *core = nullptr, *obs = nullptr;
    int ponApid = -1;
    int volUpApid = -1;
    uint8_t ponBase = 0;
    uint8_t volUpBase = 0;
    uint8_t ponPwrBit = 0x80;
    uint8_t ponResinBit = 0x40;

    static IOMemoryMap *mapMMIO(uint64_t phys, uint64_t len) {
        IODeviceMemory *m = IODeviceMemory::withRange(phys, len);
        if (!m) return nullptr;
        IOMemoryMap *mp = m->map(kIOMapAnywhere | kIOMapInhibitCache);
        m->release();
        return mp;
    }

    int findApid(uint32_t ppid, uint32_t apids) {
        for (uint32_t i = 0; i < apids; ++i) {
            uint32_t map = core[(kSpmiApidMap + 4 * i) / 4];
            if (map && ((map >> 8) & 0xfffu) == ppid) return (int)i;
        }
        return -1;
    }

    bool read8(int apid, uint8_t reg, uint8_t *out) {
        if (apid < 0 || !obs) return false;
        volatile uint32_t *ch = obs + (0x20u * (uint32_t)apid) / 4; // EE 0
        ch[kSpmiCmd / 4] = (1u << 27) | ((uint32_t)reg << 4);
        for (unsigned n = 0; n < 50000; ++n) {
            uint32_t st = ch[kSpmiStatus / 4];
            if (st & 1u) {
                native_hid_spmi_last_st = st;
                if (st & 0xeu) return false;
                *out = (uint8_t)ch[kSpmiRdata0 / 4];
                return true;
            }
        }
        native_hid_spmi_last_st = 0xdead0000u;
        return false;
    }

    bool init() {
        mCore = mapMMIO(kSpmiCoreBase, kSpmiCoreSize);
        mObs  = mapMMIO(kSpmiObsBase, kSpmiObsSize);
        if (!mCore || !mObs) { native_hid_spmi_err = 1; return false; }
        core = reinterpret_cast<volatile uint32_t *>(mCore->getVirtualAddress());
        obs  = reinterpret_cast<volatile uint32_t *>(mObs->getVirtualAddress());
        uint32_t ver = core[0];
        uint32_t apids = core[kSpmiFeatures / 4] & 0x7ffu;
        native_hid_spmi_ver = ver;
        native_hid_spmi_apids = apids;
        if (ver < 0x70000000u || ver >= 0x80000000u) { native_hid_spmi_err = 2; return false; }
        if (!apids || apids > 1024) { native_hid_spmi_err = 3; return false; }
        ponApid = findApid(0x013u, apids); // PON_HLOS on PM8550/PMK8550
        if (ponApid < 0) {
            ponApid = findApid(0x008u, apids); // legacy PON fallback
            ponPwrBit = 0x01;
            ponResinBit = 0x02;
        }
        volUpApid = findApid(0x18du, apids); // PMXR2230/PM8550 GPIO6
        native_hid_spmi_pon_apid = ponApid;
        native_hid_spmi_vol_apid = volUpApid;
        if (ponApid < 0 && volUpApid < 0) { native_hid_spmi_err = 4; return false; }
        if (ponApid >= 0) {
            if (!read8(ponApid, 0x10, &ponBase)) { native_hid_spmi_err = 5; ponApid = -1; }
            else native_hid_spmi_pon_base = ponBase;
        }
        if (volUpApid >= 0) {
            if (!read8(volUpApid, 0x10, &volUpBase)) { native_hid_spmi_err = 6; volUpApid = -1; }
            else native_hid_spmi_vol_base = volUpBase;
        }
        return (ponApid >= 0 || volUpApid >= 0);
    }

    void poll(bool &pwr, bool &volDown, bool &volUp) {
        pwr = volDown = volUp = false;
        if (ponApid >= 0) {
            uint8_t rt = 0;
            if (read8(ponApid, 0x10, &rt)) {
                native_hid_spmi_pon_rt = rt;
                uint8_t diff = (uint8_t)(rt ^ ponBase);
                pwr = (diff & ponPwrBit) != 0;
                volDown = (diff & ponResinBit) != 0;
            }
        }
        if (volUpApid >= 0) {
            uint8_t rt = 0;
            if (read8(volUpApid, 0x10, &rt)) {
                native_hid_spmi_vol_rt = rt;
                volUp = ((rt ^ volUpBase) & 0x01u) != 0;
            }
        }
    }
};

static uint32_t countMatchingClass(const char *clsName) {
    uint32_t cnt = 0;
    OSDictionary *m = IOService::serviceMatching(clsName);
    if (!m) return 0;
    OSIterator *it = IOService::getMatchingServices(m);
    if (it) {
        while (it->getNextObject()) ++cnt;
        it->release();
    }
    m->release();
    return cnt;
}

static void inspectHidDevice(IOService *dev, const char *tag,
                             char *treeOut, size_t treeCap,
                             char *infoOut, size_t infoCap,
                             char *catOut, size_t catCap) {
    if (!dev) {
        hid100_snprintf(treeOut, treeCap, "%s-TREE: <null device>", tag);
        hid100_snprintf(infoOut, infoCap, "%s-INFO: <not started>", tag);
        hid100_snprintf(catOut, catCap, "%s=none", tag);
        return;
    }
    char tree[128] = "";
    size_t pos = 0;
    auto app = [&](const char *s) {
        if (!s) return;
        while (*s && pos + 1 < sizeof(tree)) tree[pos++] = *s++;
        tree[pos] = 0;
    };
    IOService *iface = nullptr;
    IOService *evDrv = nullptr;
    OSIterator *it1 = dev->getChildIterator(gIOServicePlane);
    if (it1) {
        OSObject *o1 = nullptr;
        int c1 = 0;
        while ((o1 = it1->getNextObject()) && c1 < 2) {
            IOService *s1 = OSDynamicCast(IOService, o1);
            if (!s1) continue;
            if (!iface) iface = s1;
            if (c1++) app(",");
            app(s1->getMetaClass()->getClassName());
            OSIterator *it2 = s1->getChildIterator(gIOServicePlane);
            if (it2) {
                OSObject *o2 = nullptr;
                int c2 = 0;
                while ((o2 = it2->getNextObject()) && c2 < 2) {
                    IOService *s2 = OSDynamicCast(IOService, o2);
                    if (!s2) continue;
                    if (!evDrv) evDrv = s2;
                    app(c2++ ? "+" : ">");
                    app(s2->getMetaClass()->getClassName());
                    OSIterator *it3 = s2->getChildIterator(gIOServicePlane);
                    if (it3) {
                        OSObject *o3 = nullptr;
                        int c3 = 0;
                        while ((o3 = it3->getNextObject()) && c3 < 2) {
                            IOService *s3 = OSDynamicCast(IOService, o3);
                            if (!s3) continue;
                            app(c3++ ? "&" : "/");
                            app(s3->getMetaClass()->getClassName());
                        }
                        it3->release();
                    }
                }
                it2->release();
            }
        }
        it1->release();
    }
    if (!pos) app("no-children");
    hid100_snprintf(treeOut, treeCap, "%s-TREE: %s", tag, tree);

    unsigned ifo = iface ? (iface->isOpen() ? 1u : 0u) : 9u;
    unsigned evo = evDrv ? (evDrv->isOpen() ? 1u : 0u) : 9u;
    unsigned busy = iface ? (unsigned)iface->getBusyState() : 9u;
    unsigned pg = 0, us = 0, bi = 0, di = 0, hss = 0;
    const char *euc = "none";
    IOService *propSrc = evDrv ? evDrv : (iface ? iface : dev);
    if (OSNumber *np = OSDynamicCast(OSNumber, propSrc->getProperty("PrimaryUsagePage"))) pg = np->unsigned32BitValue();
    if (OSNumber *nu = OSDynamicCast(OSNumber, propSrc->getProperty("PrimaryUsage"))) us = nu->unsigned32BitValue();
    if (propSrc->getProperty("Built-In") == kOSBooleanTrue) bi = 1;
    if (propSrc->getProperty("DisplayIntegrated") == kOSBooleanTrue) di = 1;
    if (evDrv) {
        if (OSString *uc = OSDynamicCast(OSString, evDrv->getProperty("IOUserClientClass"))) euc = uc->getCStringNoCopy();
        if (evDrv->getProperty("HIDServiceSupport") == kOSBooleanTrue) hss = 1;
    }
    hid100_snprintf(infoOut, infoCap,
        "%s-INFO: ifo=%u evo=%u busy=%u p=%u/%u bi=%u di=%u hss=%u uc=%s",
        tag, ifo, evo, busy, pg, us, bi, di, hss, euc);

    // Query catalog matches for iface
    unsigned catCnt = 0;
    const char *topCls = "none";
    unsigned topScore = 0;
    if (iface && gIOCatalogue) {
        SInt32 gen = 0;
        OSOrderedSet *set = gIOCatalogue->findDrivers(iface, &gen);
        if (set) {
            catCnt = set->getCount();
            OSDictionary *d0 = OSDynamicCast(OSDictionary, set->getFirstObject());
            if (d0) {
                if (OSString *cs = OSDynamicCast(OSString, d0->getObject("IOClass"))) topCls = cs->getCStringNoCopy();
                if (OSNumber *ns = OSDynamicCast(OSNumber, d0->getObject("IOProbeScore"))) topScore = ns->unsigned32BitValue();
            }
            set->release();
        }
    }
    hid100_snprintf(catOut, catCap, "%s=%u(%s@%u)", tag, catCnt, topCls, topScore);
}

} // namespace


// Edge contacts (kIOHIDDigitizerEventFromEdgeTip = 0x800):
// UIKit derives UITouch's edge type exclusively from bit 0x800 in the IOHIDEvent digitizer event mask.
// Standard IOHIDEventDriver (IOHIDFamily-2238.120.5) never sets 0x800, causing Home / App Switcher /
// Control Center edge gestures to fail immediately (0 -> 5). We wrap IOHIDEventDriver::dispatchEvent
// (slot 198) in a PAC-re-signed 220-slot vtable copy (all 220 discriminators verified 0-diff against
// peridot 24A446 kernel.macho) and OR 0x800 onto edge-starting contacts and their parent collection.
namespace edge {
enum { kSlots = 256, kDispatch = 198, kGetType = 18, kGetInteger = 23, kSetInteger = 24, kGetFixed = 25, kContacts = 256 };
enum : uint32_t { kDigitizer = 11, kX = 0xB0000, kY = 0xB0001, kIndex = 0xB0005, kMask = 0xB0007, kTouch = 0xB0009, kMaskTouch = 2, kFromEdgeTip = 0x800 };
// Peridot 1220x2712 (69.5 x 154.5 mm, 446 PPI): ~3.6 mm left/right (64 px), ~4.5 mm top/bottom (80 px).
static constexpr int32_t kEdgeX = 64 * 65536 / 1220;
static constexpr int32_t kEdgeY = 80 * 65536 / 2712;

using DispatchFn = void (*)(IOService *, OSObject *, IOOptionBits);
using SetPropertiesFn = IOReturn (*)(IOService *, OSObject *);
enum : unsigned { kSlotSetProperties = 44u };
enum : uint16_t { kDivSetProperties = 0x7c85 };
static DispatchFn originalDispatch = nullptr;
static SetPropertiesFn originalSetProperties = nullptr;
static void **gWrappedTable = nullptr;
static void **gOrigTable = nullptr;
static IOService *gAlsEventDriver = nullptr;
static IOService *gProxEventDriver = nullptr;
static bool fromEdge[kContacts]{};

extern "C" {
volatile uint32_t native_touch_edge_stats[4]{};    // [0] installed, [1] contacts begun, [2] at edge, [3] skipped
volatile uint32_t native_touch_edge_install[3]{};  // [0] outcome (1 class, 2 mismatch, 3 ok), [1] copied, [2] bad slot
}

#if __has_feature(ptrauth_calls)
enum : uint16_t {
    kDivDispatch = 0x1134,
    kDivGetType = 0x8758,
    kDivGetInteger = 0x02c5,
    kDivSetInteger = 0x130e,
    kDivGetFixed = 0xf637,
    kVptrDiscriminator = 0xcda1
};

static void **vtableOf(void *object) {
    return reinterpret_cast<void **>(
        ptrauth_auth_data(*reinterpret_cast<void **>(object),
                          ptrauth_key_process_independent_data,
                          ptrauth_blend_discriminator(object, kVptrDiscriminator)));
}

template <typename R, typename... A>
static R call(void *object, unsigned slot, uint16_t diversity, A... args) {
    using Fn = R (*)(void *, A...);
    void **entry = vtableOf(object) + slot;
    void *fn = ptrauth_auth_and_resign(
        *entry,
        ptrauth_key_function_pointer,
        ptrauth_blend_discriminator(entry, diversity),
        ptrauth_key_function_pointer,
        0);
    return reinterpret_cast<Fn>(fn)(object, args...);
}

static const uint16_t kSlotDiversity[] = {
    0x3771,0x56b7,0xbaa2,0x3607,0x2e4a,0x3a87,0x89a9,0xfffc,0xfc74,0x5635,0xbe60,0x32e5,
    0x9209,0x4a6a,0xedc5,0x5c68,0x6a10,0x7a2a,0xaf75,0x137e,0x0655,0x43aa,0x12e9,0x4578,
    0x4275,0xff53,0x1814,0x122e,0x13f6,0x1d35,0xacb1,0x7eb0,0x1262,0x82eb,0x164e,0x37a5,
    0xb659,0x6c51,0xa20f,0xb3b6,0x6bcb,0x5a20,0x5062,0x00d7,0x7c85,0x8a26,0x3539,0x688b,
    0x1e60,0x1955,0x0689,0xc256,0xa383,0xf021,0x1f0a,0xb4bb,0x8ffc,0xb5b9,0x8764,0x5d96,
    0x80d9,0x0c9c,0x5d0a,0xcbcc,0x617d,0x848a,0x2312,0x3540,0xc257,0x3025,0x9fc2,0x5038,
    0xc666,0x6cc3,0x550c,0xa19a,0xa51b,0x4577,0x573c,0x1a4e,0x6c3d,0xb049,0xc4b2,0xc90d,
    0x7d59,0x4897,0x3c68,0xb085,0x4529,0x639f,0xccfb,0x55eb,0xe933,0xaec3,0x5ec5,0x5219,
    0xc6b2,0x8a43,0x4a20,0xd9f2,0x981a,0xa27f,0xc4f9,0x6b87,0x60a1,0x7e78,0x36aa,0x86ef,
    0x9be9,0x7318,0x93b7,0x638e,0x61a6,0x9175,0x136b,0xdb58,0x4a31,0x0988,0x5393,0xabe0,
    0x0ad9,0x6c99,0xd52d,0xe213,0x308f,0xd78d,0x3a1d,0xa390,0x240b,0x1b89,0x8d3c,0x2652,
    0x7f14,0x0759,0x63c4,0x800f,0x9cc2,0x02ac,0x785f,0xcc6b,0x82cd,0x808e,0x37ce,0xa4c7,
    0xe8de,0xa343,0x4bc0,0xf8a6,0xac7f,0x7974,0xea1b,0x4b35,0x9eb4,0x595a,0x5b2b,0x699e,
    0x2b52,0xf40e,0x0ddb,0x0f88,0x8700,0x36c3,0x058e,0xf16e,0x3a71,0xda1e,0x10b6,0x8654,
    0x96c3,0x4cb5,0x19b8,0x6518,0x5717,0xd2bf,0x09fa,0xad91,0xd335,0x4902,0xae57,0xaad9,
    0x5299,0xe604,0x8660,0x0189,0xc3de,0x41f6,0x5c1e,0xb54e,0xef25,0x4bdd,0xefa8,0x9835,
    0xae71,0x67cf,0xa85e,0x7b4f,0x4abb,0xc0d0,0x1134,0x7eca,0xf128,0xc748,0xa49a,0xde1d,
    0x90ba,0xea29,0xce88,0xc62d,0x0078,0x0dce,0x454b,0xc58b,0xe23b,0x2684,0xcca1,0xfe11,
    0x69fc,0xaaca,0x6518,0x7547,
};
static constexpr unsigned kDriverSlots = sizeof(kSlotDiversity) / sizeof(kSlotDiversity[0]);
static_assert(kDriverSlots == 220 && kDriverSlots > kDispatch && kDriverSlots <= kSlots, "IOHIDEventDriver slot table mismatch");
#else
enum : uint16_t { kDivDispatch = 0, kDivGetType = 0, kDivGetInteger = 0, kDivSetInteger = 0, kDivGetFixed = 0 };
template <typename R, typename... A>
static R call(void *object, unsigned slot, uint16_t, A... args) {
    return reinterpret_cast<R (*)(void *, A...)>((*reinterpret_cast<uintptr_t **>(object))[slot])(object, args...);
}
#endif

static bool mark(void *child) {
    if (call<uint32_t, IOOptionBits>(child, kGetType, kDivGetType, 0) != kDigitizer) return false;
    const uint32_t index = static_cast<uint32_t>(call<int32_t, uint32_t, IOOptionBits>(child, kGetInteger, kDivGetInteger, kIndex, 0));
    if (index >= kContacts) {
        native_touch_edge_stats[3] = native_touch_edge_stats[3] + 1;
        return false;
    }
    const uint32_t mask = static_cast<uint32_t>(call<int32_t, uint32_t, IOOptionBits>(child, kGetInteger, kDivGetInteger, kMask, 0));
    const bool touch = call<int32_t, uint32_t, IOOptionBits>(child, kGetInteger, kDivGetInteger, kTouch, 0) != 0;
    if ((mask & kMaskTouch) && touch) {
        const int32_t x = call<int32_t, uint32_t, IOOptionBits>(child, kGetFixed, kDivGetFixed, kX, 0);
        const int32_t y = call<int32_t, uint32_t, IOOptionBits>(child, kGetFixed, kDivGetFixed, kY, 0);
        fromEdge[index] = (x < kEdgeX || x > 65536 - kEdgeX || y < kEdgeY || y > 65536 - kEdgeY);
        native_touch_edge_stats[1] = native_touch_edge_stats[1] + 1;
        if (fromEdge[index]) {
            native_touch_edge_stats[2] = native_touch_edge_stats[2] + 1;
        }
    }
    const bool edged = fromEdge[index];
    if (edged) {
        call<void, uint32_t, int32_t, IOOptionBits>(child, kSetInteger, kDivSetInteger, kMask, static_cast<int32_t>(mask | kFromEdgeTip), 0);
    }
    if (!touch && (mask & kMaskTouch)) {
        fromEdge[index] = false;
    }
    return edged;
}

static void dispatch(IOService *self, OSObject *event, IOOptionBits options) {
    if (event && self == __atomic_load_n(&gAlsEventDriver, __ATOMIC_ACQUIRE) &&
        call<uint32_t, IOOptionBits>(event, kGetType, kDivGetType, 0) == 1u) {
        /* PERIDOT_F528_ALS_PROX_HID: transform VendorMessage IOHIDEvent (_capacity >= 96 B >= 80 B)
         * in-place into kIOHIDEventTypeAmbientLightSensor (12), matching 0xfffffff0099ea494 &
         * 0xfffffff0099ea59c while preserving [event+40] _capacity for IOFreeData in IOHIDEvent::free. */
        uint8_t *evBytes = reinterpret_cast<uint8_t *>(event);
        uint8_t *dataPtr = *reinterpret_cast<uint8_t **>(evBytes + 16u);
        const size_t cap = *reinterpret_cast<size_t *>(evBytes + 40u);
        if (dataPtr && cap >= 80u) {
            const uint32_t lux = __atomic_load_n(&native_hid_cur_lux, __ATOMIC_RELAXED);
            const uint32_t ch0 = __atomic_load_n(&native_hid_als_ch0, __ATOMIC_RELAXED);
            const uint32_t ch1 = __atomic_load_n(&native_hid_als_ch1, __ATOMIC_RELAXED);
            const uint64_t f64 = peridotU32ToF64Bits(lux);
            *reinterpret_cast<uint64_t *>(evBytes + 64u) = 0x1000ULL; // (1ULL << 12)
            *reinterpret_cast<uint32_t *>(evBytes + 72u) = 0u;
            bzero(dataPtr, 80u);
            *reinterpret_cast<uint32_t *>(dataPtr + 0u)  = 80u;  // AmbientLightSensorEventData size
            *reinterpret_cast<uint32_t *>(dataPtr + 4u)  = 12u;  // kIOHIDEventTypeAmbientLightSensor
            *reinterpret_cast<uint32_t *>(dataPtr + 16u) = lux;  // 0xC0000 Level (int & Q16.16)
            *reinterpret_cast<uint32_t *>(dataPtr + 20u) = ch0;  // 0xC0001 RawChannel0 (photopic)
            *reinterpret_cast<uint32_t *>(dataPtr + 24u) = ch1;  // 0xC0002 RawChannel1 (IR)
            *reinterpret_cast<uint64_t *>(dataPtr + 64u) = f64;  // 0xC000A RawLux (double)
            *reinterpret_cast<uint64_t *>(dataPtr + 72u) = f64;  // 0xC000B Illuminance (double)
            __atomic_fetch_add(&native_hid_als_ev_dispatched, 1u, __ATOMIC_RELAXED);
        }
        originalDispatch(self, event, options);
        return;
    }
    if (event && self == __atomic_load_n(&gProxEventDriver, __ATOMIC_ACQUIRE) &&
        call<uint32_t, IOOptionBits>(event, kGetType, kDivGetType, 0) == 1u) {
        /* PERIDOT_F528_ALS_PROX_HID Rev-4: transform VendorMessage IOHIDEvent (_capacity >= 64 B >= 24 B)
         * in-place into top-level kIOHIDEventTypeProximity (14), matching IOHIDEvent::proximityEvent
         * (0xfffffff0099ea6a8..0xfffffff0099ea754) and 24A446 backboardd BKHIDProximityEventProcessor
         * (0x100007c30..0x100007cb4: mask bit 6 = 0x0040 ObjectWithinProximity). */
        uint8_t *evBytes = reinterpret_cast<uint8_t *>(event);
        uint8_t *dataPtr = *reinterpret_cast<uint8_t **>(evBytes + 16u);
        const size_t cap = *reinterpret_cast<size_t *>(evBytes + 40u);
        if (dataPtr && cap >= 24u) {
            const bool near = (__atomic_load_n(&native_hid_cur_prox, __ATOMIC_ACQUIRE) != 0u);
            *reinterpret_cast<uint64_t *>(evBytes + 64u) = 0x4000ULL; // (1ULL << 14)
            *reinterpret_cast<uint32_t *>(evBytes + 72u) = 0u;
            bzero(dataPtr, 24u);
            *reinterpret_cast<uint32_t *>(dataPtr + 0u)  = 24u;
            *reinterpret_cast<uint32_t *>(dataPtr + 4u)  = 14u; // kIOHIDEventTypeProximity
            *reinterpret_cast<uint16_t *>(dataPtr + 16u) = near ? 0x0040u : 0x0000u; // 0xE0000 detectionMask
            *reinterpret_cast<uint32_t *>(dataPtr + 20u) = near ? 100u : 1000u;      // 0xE0001 level
            __atomic_fetch_add(&native_hid_prx_ev_dispatched, 1u, __ATOMIC_RELAXED);
        }
        originalDispatch(self, event, options);
        return;
    }
    if (event && call<uint32_t, IOOptionBits>(event, kGetType, kDivGetType, 0) == kDigitizer) {
        OSArray *children = *reinterpret_cast<OSArray **>(reinterpret_cast<uint8_t *>(event) + 24);
        if (children && OSDynamicCast(OSArray, children) && children->getCount()) {
            bool any = false;
            for (unsigned i = 0; i < children->getCount(); ++i) {
                OSObject *child = children->getObject(i);
                if (child && child->metaCast("IOHIDEvent")) {
                    any |= mark(child);
                } else {
                    native_touch_edge_stats[3] = native_touch_edge_stats[3] + 1;
                }
            }
            if (any) {
                const uint32_t mask = static_cast<uint32_t>(call<int32_t, uint32_t, IOOptionBits>(event, kGetInteger, kDivGetInteger, kMask, 0));
                call<void, uint32_t, int32_t, IOOptionBits>(event, kSetInteger, kDivSetInteger, kMask, static_cast<int32_t>(mask | kFromEdgeTip), 0);
            }
        } else if (!children) {
            mark(event);
        }
    }
    originalDispatch(self, event, options);
}

static IOReturn setProperties(IOService *self, OSObject *properties) {
    if (self && self == __atomic_load_n(&gProxEventDriver, __ATOMIC_ACQUIRE)) {
        __atomic_fetch_add(&native_hid_prx_sp_cnt, 1u, __ATOMIC_RELAXED);
        if (OSDictionary *dict = OSDynamicCast(OSDictionary, properties)) {
            OSObject *dmObj = dict->getObject("DetectionMode");
            if (!dmObj) dmObj = dict->getObject("ProxDetectionMode");
            if (!dmObj) dmObj = dict->getObject("ProximityDetectionMode");
            if (OSNumber *n = OSDynamicCast(OSNumber, dmObj)) {
                const uint32_t mode = n->unsigned32BitValue();
                __atomic_store_n(&native_hid_prx_mode, mode, __ATOMIC_RELEASE);
                self->setProperty("DetectionMode", n);
                if (originalSetProperties) {
                    (void)originalSetProperties(self, properties);
                }
                return kIOReturnSuccess;
            }
        }
    }
    return originalSetProperties ? originalSetProperties(self, properties) : kIOReturnUnsupported;
}

static void installOnDriver(IOService *driver, uint32_t roleTag) {
    if (!driver) return;
    static volatile int lockFlag = 0;
    while (__atomic_exchange_n(&lockFlag, 1, __ATOMIC_ACQ_REL)) { IOSleep(1); }
#if __has_feature(ptrauth_calls)
    const OSMetaClass *meta = driver->getMetaClass();
    const char *name = meta ? meta->getClassName() : nullptr;
    if (!name || (strcmp(name, "IOHIDEventDriver") && strcmp(name, "AppleUserHIDEventService"))) {
        if (roleTag == 0u) native_touch_edge_install[0] = 1;
        __atomic_store_n(&lockFlag, 0, __ATOMIC_RELEASE);
        return;
    }
    void **table = vtableOf(driver);
    if (table == gWrappedTable && gWrappedTable != nullptr) {
        if (roleTag == 1u) __atomic_store_n(&gAlsEventDriver, driver, __ATOMIC_RELEASE);
        else if (roleTag == 2u) __atomic_store_n(&gProxEventDriver, driver, __ATOMIC_RELEASE);
        __atomic_store_n(&lockFlag, 0, __ATOMIC_RELEASE);
        return;
    }
    if (!gWrappedTable) {
        if (kSlotDiversity[kDispatch] != kDivDispatch ||
            kSlotDiversity[kSlotSetProperties] != kDivSetProperties) {
            __atomic_store_n(&lockFlag, 0, __ATOMIC_RELEASE);
            return;
        }
        void **copy = static_cast<void **>(IOMalloc(kDriverSlots * sizeof(void *)));
        if (!copy) { __atomic_store_n(&lockFlag, 0, __ATOMIC_RELEASE); return; }
        unsigned copied = 0;
        native_touch_edge_install[2] = kSlots;
        for (unsigned i = 0; i < kDriverSlots; ++i) {
            void *entry = table[i];
            void *function = entry ? ptrauth_strip(entry, ptrauth_key_function_pointer) : nullptr;
            if (!entry || ptrauth_sign_unauthenticated(
                    function, ptrauth_key_function_pointer,
                    ptrauth_blend_discriminator(&table[i], kSlotDiversity[i])) != entry) {
                native_touch_edge_install[2] = i;
                copied = 0;
                break;
            }
            if (i == kDispatch) {
                originalDispatch = reinterpret_cast<DispatchFn>(
                    ptrauth_sign_unauthenticated(function, ptrauth_key_function_pointer, 0));
                function = ptrauth_strip(reinterpret_cast<void *>(&dispatch), ptrauth_key_function_pointer);
            } else if (i == kSlotSetProperties) {
                originalSetProperties = reinterpret_cast<SetPropertiesFn>(
                    ptrauth_sign_unauthenticated(function, ptrauth_key_function_pointer, 0));
                function = ptrauth_strip(reinterpret_cast<void *>(&setProperties), ptrauth_key_function_pointer);
            }
            copy[i] = ptrauth_sign_unauthenticated(
                function, ptrauth_key_function_pointer,
                ptrauth_blend_discriminator(&copy[i], kSlotDiversity[i]));
            copied = i + 1;
        }
        native_touch_edge_install[1] = copied;
        if (copied != kDriverSlots || !originalDispatch || !originalSetProperties) {
            native_touch_edge_install[0] = 2;
            originalDispatch = nullptr;
            originalSetProperties = nullptr;
            IOFree(copy, kDriverSlots * sizeof(void *));
            __atomic_store_n(&lockFlag, 0, __ATOMIC_RELEASE);
            return;
        }
        gOrigTable = table;
        gWrappedTable = copy;
        native_touch_edge_install[0] = 3;
    } else if (table != gOrigTable) {
        __atomic_store_n(&lockFlag, 0, __ATOMIC_RELEASE);
        return;
    }
    if (roleTag == 1u) __atomic_store_n(&gAlsEventDriver, driver, __ATOMIC_RELEASE);
    else if (roleTag == 2u) __atomic_store_n(&gProxEventDriver, driver, __ATOMIC_RELEASE);
    __asm__ volatile("dmb ish" ::: "memory");
    *reinterpret_cast<void **>(driver) = ptrauth_sign_unauthenticated(
        gWrappedTable, ptrauth_key_process_independent_data,
        ptrauth_blend_discriminator(driver, kVptrDiscriminator));
    native_touch_edge_stats[0] = 1;
#else
    if (!gWrappedTable) {
        uintptr_t *table = *reinterpret_cast<uintptr_t **>(driver);
        uintptr_t *copy = static_cast<uintptr_t *>(IOMalloc(kSlots * sizeof(uintptr_t)));
        if (!copy) { __atomic_store_n(&lockFlag, 0, __ATOMIC_RELEASE); return; }
        memcpy(copy, table, kSlots * sizeof(uintptr_t));
        originalDispatch = reinterpret_cast<DispatchFn>(copy[kDispatch]);
        originalSetProperties = reinterpret_cast<SetPropertiesFn>(copy[kSlotSetProperties]);
        copy[kDispatch] = reinterpret_cast<uintptr_t>(&dispatch);
        copy[kSlotSetProperties] = reinterpret_cast<uintptr_t>(&setProperties);
        gWrappedTable = reinterpret_cast<void **>(copy);
    }
    if (roleTag == 1u) __atomic_store_n(&gAlsEventDriver, driver, __ATOMIC_RELEASE);
    else if (roleTag == 2u) __atomic_store_n(&gProxEventDriver, driver, __ATOMIC_RELEASE);
    __asm__ volatile("dmb ish" ::: "memory");
    *reinterpret_cast<void ***>(driver) = gWrappedTable;
    native_touch_edge_stats[0] = 1;
#endif
    __atomic_store_n(&lockFlag, 0, __ATOMIC_RELEASE);
}

static void install(IOService *driver) { installOnDriver(driver, 0u); }
static void installAls(IOService *driver) { installOnDriver(driver, 1u); }
static void installProx(IOService *driver) { installOnDriver(driver, 2u); }
} // namespace edge

class PeridotHidInput final : public IOHIDDevice {
    OSDeclareDefaultStructors(PeridotHidInput)
public:
    enum Role : uint8_t {
        kRoleTouch        = 0,
        kRoleButtons      = 1,
        kRoleAccel        = 2,
        kRoleGyro         = 3,
        kRoleOrientation  = 4,
        kRoleDeviceMotion = 5,
        kRoleProximity    = 6,
        kRoleAls          = 7,
    };
private:
    IOWorkLoop *workLoop = nullptr;
    IOCommandGate *gate = nullptr;
    IOBufferMemoryDescriptor *touchBuf = nullptr;
    IOBufferMemoryDescriptor *btnBuf = nullptr;
    IOBufferMemoryDescriptor *snsBuf = nullptr;
    PeridotHidInput *peerTouch = nullptr;
    volatile bool running = false;
    Role role = kRoleTouch;
    bool propsPublished = false;
    uint8_t lastBtnMask = 0;

    static IOReturn gatedReportAction(OSObject *owner, void *arg0, void *arg1, void *, void *) {
        PeridotHidInput *self = static_cast<PeridotHidInput *>(owner);
        IOMemoryDescriptor *desc = static_cast<IOMemoryDescriptor *>(arg0);
        if (!self || !desc || !self->running) return kIOReturnNotReady;
        if (!self->propsPublished) self->ensureBackboardProperties();
        IOReturn r = self->handleReport(desc, kIOHIDReportTypeInput, 0);
        native_hid_last_hr = (int32_t)r;
        const uintptr_t kind = reinterpret_cast<uintptr_t>(arg1);
        if (kind == 1u) {
            native_hid_last_bhr = (int32_t)r;
            __atomic_fetch_add(&native_hid_btn_reports, 1, __ATOMIC_RELAXED);
        } else if (kind == 2u) {
            native_hid_last_ahr = (int32_t)r;
            __atomic_fetch_add(&native_hid_accel_reports, 1, __ATOMIC_RELAXED);
        } else if (kind == 3u) {
            native_hid_last_ghr = (int32_t)r;
            __atomic_fetch_add(&native_hid_gyro_reports, 1, __ATOMIC_RELAXED);
        } else if (kind == 4u) {
            native_hid_last_ohr = (int32_t)r;
            __atomic_fetch_add(&native_hid_orient_reports, 1, __ATOMIC_RELAXED);
        } else if (kind == 5u) {
            native_hid_last_dmhr = (int32_t)r;
            __atomic_fetch_add(&native_hid_dm_reports, 1, __ATOMIC_RELAXED);
        } else if (kind == 6u) {
            native_hid_last_prxhr = (int32_t)r;
            __atomic_fetch_add(&native_hid_prx_reports, 1, __ATOMIC_RELAXED);
        } else if (kind == 7u) {
            native_hid_last_alshr = (int32_t)r;
            __atomic_fetch_add(&native_hid_als_reports, 1, __ATOMIC_RELAXED);
        } else {
            native_hid_last_thr = (int32_t)r;
            __atomic_fetch_add(&native_hid_touch_reports, 1, __ATOMIC_RELAXED);
        }
        return r;
    }

public:
    void configureRole(Role r, PeridotHidInput *touchPeer) {
        role = r;
        peerTouch = touchPeer;
    }

    void free() override {
        if (workLoop && gate) {
            workLoop->removeEventSource(gate);
        }
        OSSafeReleaseNULL(gate);
        OSSafeReleaseNULL(touchBuf);
        OSSafeReleaseNULL(btnBuf);
        OSSafeReleaseNULL(snsBuf);
        OSSafeReleaseNULL(workLoop);
        IOHIDDevice::free();
    }

    IOWorkLoop *getWorkLoop() const override {
        return workLoop;
    }

    bool start(IOService *provider) override {
        buildTouchDescriptor();
        workLoop = IOWorkLoop::workLoop();
        gate = IOCommandGate::commandGate(this);
        if (!workLoop || !gate) return false;
        if (role == kRoleTouch) {
            touchBuf = IOBufferMemoryDescriptor::withCapacity(kTouchReportBytes, kIODirectionIn);
            if (!touchBuf) return false;
        } else if (role == kRoleButtons) {
            btnBuf = IOBufferMemoryDescriptor::withCapacity(2, kIODirectionIn);
            if (!btnBuf) return false;
        } else {
            snsBuf = IOBufferMemoryDescriptor::withCapacity(kMaxSnsReportBytes, kIODirectionIn);
            if (!snsBuf) return false;
        }
        if (workLoop->addEventSource(gate) != kIOReturnSuccess) return false;

        setProperty("HIDDefaultBehavior", kOSBooleanTrue);
        setProperty("Built-In", kOSBooleanTrue);
        if (role == kRoleTouch) {
            setProperty("DisplayIntegrated", kOSBooleanTrue);
            setProperty("DigitizerCollectionDispatch", kOSBooleanTrue);
            setProperty("PrimaryUsagePage", 0x0Du, 32);
            setProperty("PrimaryUsage", 0x04u, 32);
        } else if (role == kRoleButtons) {
            setProperty("PrimaryUsagePage", 0x0Cu, 32);
            setProperty("PrimaryUsage", 0x01u, 32);
        } else if (role == kRoleAccel) {
            setProperty("PrimaryUsagePage", 0xFF00u, 32);
            setProperty("PrimaryUsage", 0x0003u, 32);
            setProperty("ReportInterval", 5000u, 32);
        } else if (role == kRoleGyro) {
            setProperty("PrimaryUsagePage", 0xFF00u, 32);
            setProperty("PrimaryUsage", 0x0009u, 32);
            setProperty("ReportInterval", 5000u, 32);
        } else if (role == kRoleDeviceMotion) {
            setProperty("PrimaryUsagePage", 0xFF0Cu, 32);
            setProperty("PrimaryUsage", 0x0005u, 32);
            setProperty("ReportInterval", 10000u, 32);
            setProperty("BatchInterval", (uint64_t)0u, 32u);
            OSArray *pve = OSArray::withCapacity(1);
            OSNumber *pvn = OSNumber::withNumber((uint32_t)((0xFF0Cu << 16) | 0x0005u), 32);
            if (pve && pvn) {
                pve->setObject(pvn);
                setProperty("PrimaryVendorEvents", pve);
            }
            OSSafeReleaseNULL(pvn);
            OSSafeReleaseNULL(pve);
        } else if (role == kRoleProximity) {
            setProperty("PrimaryUsagePage", 0xFF00u, 32);
            setProperty("PrimaryUsage", 0x0008u, 32);
            setProperty("Placement", 1u, 32);
            setProperty("SupportsProximityEvents", kOSBooleanTrue);
            setProperty("ReportInterval", (uint64_t)0u, 32u);
            setProperty("BatchInterval", (uint64_t)0u, 32u);
        } else if (role == kRoleAls) {
            setProperty("PrimaryUsagePage", 0xFF00u, 32);
            setProperty("PrimaryUsage", 0x0004u, 32);
            setProperty("ReportInterval", 200000u, 32);
            setProperty("BatchInterval", (uint64_t)0u, 32u);
        } else {
            setProperty("PrimaryUsagePage", 0x0020u, 32);
            setProperty("PrimaryUsage", 0x008Au, 32);
            setProperty("ReportInterval", (uint64_t)0u, 32u);
            setProperty("BatchInterval", (uint64_t)0u, 32u);
        }
        if (!IOHIDDevice::start(provider)) return false;
        running = true;

        if (role == kRoleTouch) {
            if (&native_touch_set_sink) {
                native_touch_set_sink(&PeridotHidInput::touchSinkThunk, this);
            }
        } else if (role == kRoleButtons) {
            thread_t th = THREAD_NULL;
            if (kernel_thread_start(&PeridotHidInput::buttonThreadThunk, this, &th) == KERN_SUCCESS) {
                thread_deallocate(th);
            }
        }
        return true;
    }

    void stop(IOService *provider) override {
        running = false;
        if (role == kRoleTouch && &native_touch_set_sink) {
            native_touch_set_sink(nullptr, nullptr);
        }
        IOHIDDevice::stop(provider);
    }

    OSString *newTransportString() const override {
        return OSString::withCString("SPI");
    }

    OSString *newProductString() const override {
        switch (role) {
            case kRoleButtons:     return OSString::withCString("Peridot Buttons");
            case kRoleAccel:       return OSString::withCString("Peridot Accelerometer");
            case kRoleGyro:        return OSString::withCString("Peridot Gyroscope");
            case kRoleOrientation:  return OSString::withCString("Peridot Orientation");
            case kRoleDeviceMotion: return OSString::withCString("Peridot DeviceMotion 6Axis");
            case kRoleProximity:    return OSString::withCString("Peridot Proximity Sensor");
            case kRoleAls:          return OSString::withCString("Peridot Ambient Light Sensor");
            default:                return OSString::withCString("Peridot Touch Screen");
        }
    }

    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const override {
        __atomic_fetch_add(&native_hid_desc_calls, 1, __ATOMIC_RELAXED);
        if (!descriptor) return kIOReturnBadArgument;
        buildTouchDescriptor();
        const void *bytes = nullptr;
        size_t len = 0;
        switch (role) {
            case kRoleButtons:     bytes = gConsumerDesc; len = sizeof(gConsumerDesc); break;
            case kRoleAccel:       bytes = gAccelDesc;    len = sizeof(gAccelDesc);    break;
            case kRoleGyro:        bytes = gGyroDesc;     len = sizeof(gGyroDesc);     break;
            case kRoleOrientation:  bytes = gOrientDesc;    len = sizeof(gOrientDesc);    break;
            case kRoleDeviceMotion: bytes = gDevMotionDesc; len = sizeof(gDevMotionDesc); break;
            case kRoleProximity:    bytes = gProxDesc;      len = sizeof(gProxDesc);      break;
            case kRoleAls:          bytes = gAlsDesc;       len = sizeof(gAlsDesc);       break;
            default:                bytes = gTouchDesc;     len = gTouchDescLen;          break;
        }
        IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(bytes, len, kIODirectionIn);
        if (!buf) return kIOReturnNoMemory;
        *descriptor = buf;
        return kIOReturnSuccess;
    }

    void ensureBackboardProperties() {
        if (propsPublished) return;
        OSIterator *it1 = getChildIterator(gIOServicePlane);
        if (!it1) return;
        bool sawEventDriver = false;
        OSObject *o1 = nullptr;
        while ((o1 = it1->getNextObject())) {
            IOService *iface = OSDynamicCast(IOService, o1);
            if (!iface) continue;
            iface->setProperty("Built-In", kOSBooleanTrue);
            if (role == kRoleTouch) {
                iface->setProperty("DisplayIntegrated", kOSBooleanTrue);
                iface->setProperty("PrimaryUsagePage", 0x0Du, 32);
                iface->setProperty("PrimaryUsage", 0x04u, 32);
            } else if (role == kRoleButtons) {
                iface->setProperty("PrimaryUsagePage", 0x0Cu, 32);
                iface->setProperty("PrimaryUsage", 0x01u, 32);
            } else if (role == kRoleAccel) {
                iface->setProperty("PrimaryUsagePage", 0xFF00u, 32);
                iface->setProperty("PrimaryUsage", 0x0003u, 32);
                iface->setProperty("ReportInterval", 5000u, 32);
            } else if (role == kRoleGyro) {
                iface->setProperty("PrimaryUsagePage", 0xFF00u, 32);
                iface->setProperty("PrimaryUsage", 0x0009u, 32);
                iface->setProperty("ReportInterval", 5000u, 32);
            } else if (role == kRoleDeviceMotion) {
                iface->setProperty("PrimaryUsagePage", 0xFF0Cu, 32);
                iface->setProperty("PrimaryUsage", 0x0005u, 32);
                iface->setProperty("ReportInterval", 10000u, 32);
                iface->setProperty("BatchInterval", (uint64_t)0u, 32u);
            } else if (role == kRoleProximity) {
                iface->setProperty("PrimaryUsagePage", 0xFF00u, 32);
                iface->setProperty("PrimaryUsage", 0x0008u, 32);
                iface->setProperty("Placement", 1u, 32);
                iface->setProperty("SupportsProximityEvents", kOSBooleanTrue);
                iface->setProperty("ReportInterval", (uint64_t)0u, 32u);
                iface->setProperty("BatchInterval", (uint64_t)0u, 32u);
            } else if (role == kRoleAls) {
                iface->setProperty("PrimaryUsagePage", 0xFF00u, 32);
                iface->setProperty("PrimaryUsage", 0x0004u, 32);
                iface->setProperty("ReportInterval", 200000u, 32);
                iface->setProperty("BatchInterval", (uint64_t)0u, 32u);
            } else {
                iface->setProperty("PrimaryUsagePage", 0x0020u, 32);
                iface->setProperty("PrimaryUsage", 0x008Au, 32);
                iface->setProperty("ReportInterval", (uint64_t)0u, 32u);
                iface->setProperty("BatchInterval", (uint64_t)0u, 32u);
            }
            OSIterator *it2 = iface->getChildIterator(gIOServicePlane);
            if (it2) {
                OSObject *o2 = nullptr;
                while ((o2 = it2->getNextObject())) {
                    IOService *ev = OSDynamicCast(IOService, o2);
                    if (!ev) continue;
                    ev->setProperty("Built-In", kOSBooleanTrue);
                    if (role == kRoleTouch) {
                        ev->setProperty("DisplayIntegrated", kOSBooleanTrue);
                        ev->setProperty("PrimaryUsagePage", 0x0Du, 32);
                        ev->setProperty("PrimaryUsage", 0x04u, 32);
                        edge::install(ev);
                    } else if (role == kRoleButtons) {
                        ev->setProperty("PrimaryUsagePage", 0x0Cu, 32);
                        ev->setProperty("PrimaryUsage", 0x01u, 32);
                    } else if (role == kRoleAccel) {
                        ev->setProperty("PrimaryUsagePage", 0xFF00u, 32);
                        ev->setProperty("PrimaryUsage", 0x0003u, 32);
                        ev->setProperty("ReportInterval", 5000u, 32);
                        native_hid_as_evdrv = 1;
                    } else if (role == kRoleGyro) {
                        ev->setProperty("PrimaryUsagePage", 0xFF00u, 32);
                        ev->setProperty("PrimaryUsage", 0x0009u, 32);
                        ev->setProperty("ReportInterval", 5000u, 32);
                        native_hid_gs_evdrv = 1;
                    } else if (role == kRoleDeviceMotion) {
                        ev->setProperty("PrimaryUsagePage", 0xFF0Cu, 32);
                        ev->setProperty("PrimaryUsage", 0x0005u, 32);
                        ev->setProperty("ReportInterval", 10000u, 32);
                        ev->setProperty("BatchInterval", (uint64_t)0u, 32u);
                        native_hid_dm_evdrv = 1;
                    } else if (role == kRoleProximity) {
                        ev->setProperty("PrimaryUsagePage", 0xFF00u, 32);
                        ev->setProperty("PrimaryUsage", 0x0008u, 32);
                        ev->setProperty("Placement", 1u, 32);
                        ev->setProperty("SupportsProximityEvents", kOSBooleanTrue);
                        ev->setProperty("ReportInterval", (uint64_t)0u, 32u);
                        ev->setProperty("BatchInterval", (uint64_t)0u, 32u);
                        edge::installProx(ev);
                        native_hid_prx_evdrv = 1;
                    } else if (role == kRoleAls) {
                        ev->setProperty("PrimaryUsagePage", 0xFF00u, 32);
                        ev->setProperty("PrimaryUsage", 0x0004u, 32);
                        ev->setProperty("ReportInterval", 200000u, 32);
                        ev->setProperty("BatchInterval", (uint64_t)0u, 32u);
                        edge::installAls(ev);
                        native_hid_als_evdrv = 1;
                    } else {
                        ev->setProperty("PrimaryUsagePage", 0x0020u, 32);
                        ev->setProperty("PrimaryUsage", 0x008Au, 32);
                        ev->setProperty("ReportInterval", (uint64_t)0u, 32u);
                        ev->setProperty("BatchInterval", (uint64_t)0u, 32u);
                        native_hid_os_evdrv = 1;
                    }
                    sawEventDriver = true;
                }
                it2->release();
            }
        }
        it1->release();
        if (sawEventDriver) propsPublished = true;
    }

    void sendAccelMilliG(int16_t ax, int16_t ay, int16_t az) {
        if (!running || !snsBuf || !gate || role != kRoleAccel) return;
        uint8_t *p = reinterpret_cast<uint8_t *>(snsBuf->getBytesNoCopy());
        p[0] = 3; // Report ID 3
        p[1] = (uint8_t)((uint16_t)ax & 0xffu);
        p[2] = (uint8_t)((uint16_t)ax >> 8);
        p[3] = (uint8_t)((uint16_t)ay & 0xffu);
        p[4] = (uint8_t)((uint16_t)ay >> 8);
        p[5] = (uint8_t)((uint16_t)az & 0xffu);
        p[6] = (uint8_t)((uint16_t)az >> 8);
        snsBuf->setLength(kAccelReportBytes);
        native_hid_last_ax = ax;
        native_hid_last_ay = ay;
        native_hid_last_az = az;
        gate->runAction(&PeridotHidInput::gatedReportAction, snsBuf, (void *)2, nullptr, nullptr);
    }

    void sendGyroMilliDps(int32_t gx, int32_t gy, int32_t gz) {
        if (!running || !snsBuf || !gate || role != kRoleGyro) return;
        uint8_t *p = reinterpret_cast<uint8_t *>(snsBuf->getBytesNoCopy());
        p[0] = 4; // Report ID 4
        const uint32_t ux = (uint32_t)gx, uy = (uint32_t)gy, uz = (uint32_t)gz;
        p[1]  = (uint8_t)(ux & 0xffu); p[2]  = (uint8_t)((ux >> 8) & 0xffu);
        p[3]  = (uint8_t)((ux >> 16) & 0xffu); p[4]  = (uint8_t)((ux >> 24) & 0xffu);
        p[5]  = (uint8_t)(uy & 0xffu); p[6]  = (uint8_t)((uy >> 8) & 0xffu);
        p[7]  = (uint8_t)((uy >> 16) & 0xffu); p[8]  = (uint8_t)((uy >> 24) & 0xffu);
        p[9]  = (uint8_t)(uz & 0xffu); p[10] = (uint8_t)((uz >> 8) & 0xffu);
        p[11] = (uint8_t)((uz >> 16) & 0xffu); p[12] = (uint8_t)((uz >> 24) & 0xffu);
        snsBuf->setLength(kGyroReportBytes);
        native_hid_last_gx = gx;
        native_hid_last_gy = gy;
        native_hid_last_gz = gz;
        gate->runAction(&PeridotHidInput::gatedReportAction, snsBuf, (void *)3, nullptr, nullptr);
    }

    void sendDeviceMotionV4(int64_t qx, int64_t qy, int64_t qz, int64_t qw,
                            int64_t gx, int64_t gy, int64_t gz,
                            int64_t uax, int64_t uay, int64_t uaz) {
        if (!running || !snsBuf || !gate || role != kRoleDeviceMotion) return;
        uint8_t *p = reinterpret_cast<uint8_t *>(snsBuf->getBytesNoCopy());
        bzero(p, kDevMotionReportBytes);
        p[0] = 6u; // Report ID 6
        uint8_t *pl = p + 1;
        // PERIDOT_F361_SPU_DM_V3_INIT:
        // CoreMotion -[CMMediaSession _feedSourceDeviceIMU:] (0x1a84e9548) checks
        // CLDeviceMotion::Sample+0x82 bit 8 (0x0100 = initialized). locationd
        // populateDeviceMotion() skips Sample+0x62 for version=4, whereas version=3
        // (same 60-byte struct) copies pl[1..2] -> Sample+0x62 -> CLDeviceMotion+0x82!
        pl[0] = 3u;     // Apple SPU DeviceMotion payload version 3 (60 bytes)
        pl[1] = 0x00u;  // status low byte
        pl[2] = 0x01u;  // status high byte: bit 8 (0x0100) = initialized!
        // [0x0C..0x1B] quaternion (qx, qy, qz, qw)
        peridotPutLe32(pl + 0x0Cu, peridotQ24ToF32Bits(qx));
        peridotPutLe32(pl + 0x10u, peridotQ24ToF32Bits(qy));
        peridotPutLe32(pl + 0x14u, peridotQ24ToF32Bits(qz));
        peridotPutLe32(pl + 0x18u, peridotQ24ToF32Bits(qw));
        // [0x1C..0x27] rotationRate (rad/s)
        peridotPutLe32(pl + 0x1Cu, peridotQ24ToF32Bits(gx));
        peridotPutLe32(pl + 0x20u, peridotQ24ToF32Bits(gy));
        peridotPutLe32(pl + 0x24u, peridotQ24ToF32Bits(gz));
        // [0x28..0x33] userAccel (g)
        peridotPutLe32(pl + 0x28u, peridotQ24ToF32Bits(uax));
        peridotPutLe32(pl + 0x2Cu, peridotQ24ToF32Bits(uay));
        peridotPutLe32(pl + 0x30u, peridotQ24ToF32Bits(uaz));
        snsBuf->setLength(kDevMotionReportBytes);
        native_hid_dm_qx_m = (int32_t)((qx * 1000LL) >> 24);
        native_hid_dm_qy_m = (int32_t)((qy * 1000LL) >> 24);
        native_hid_dm_qz_m = (int32_t)((qz * 1000LL) >> 24);
        native_hid_dm_qw_m = (int32_t)((qw * 1000LL) >> 24);
        gate->runAction(&PeridotHidInput::gatedReportAction, snsBuf, (void *)5, nullptr, nullptr);
    }

    void sendOrientationMask(uint8_t mask) {
        if (!running || !snsBuf || !gate || role != kRoleOrientation) return;
        uint8_t *p = reinterpret_cast<uint8_t *>(snsBuf->getBytesNoCopy());
        p[0] = 5; // Report ID 5
        p[1] = (uint8_t)(mask & 0x7fu);
        static uint64_t sLastOrientTs = 0;
        uint64_t ts = mach_absolute_time();
        if (ts == 0u) ts = 1u;
        if (ts <= sLastOrientTs) ts = sLastOrientTs + 1u;
        sLastOrientTs = ts;
        for (unsigned i = 0; i < 8u; ++i) {
            p[2u + i] = (uint8_t)((ts >> (i * 8u)) & 0xffu);
        }
        native_hid_orient_ts_lo = (uint32_t)(ts & 0xffffffffu);
        snsBuf->setLength(kOrientReportBytes);
        gate->runAction(&PeridotHidInput::gatedReportAction, snsBuf, (void *)4, nullptr, nullptr);
    }

    // PERIDOT_F355_200HZ_XRAY:
    // Zero-sleep orientation emission (never stalls 200Hz accel/gyro IMU stream) and avoids
    // spurious trailing 0-mask VendorDefined events when switching between distinct orientations.
    void emitOrientationEdge(uint8_t oldOri, uint8_t newOri) {
        if (newOri == 0u || newOri > 6u) return;
        const uint8_t bit = (uint8_t)(1u << newOri);
        if (oldOri == 0u || oldOri == newOri) {
            sendOrientationMask(0u);
        }
        sendOrientationMask(bit);
    }

    void sendProximityState(bool near, uint16_t level, uint32_t reason) {
        if (!running || !snsBuf || !gate || role != kRoleProximity) return;
        static uint32_t sPrxSeq = 0;
        const uint32_t seq = ++sPrxSeq;
        (void)level;
        __atomic_store_n(&native_hid_cur_prox, near ? 1u : 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&native_hid_prx_reason, reason, __ATOMIC_RELEASE);
        uint8_t *p = reinterpret_cast<uint8_t *>(snsBuf->getBytesNoCopy());
        bzero(p, kProxReportBytes);
        p[0] = 7u; // Report ID 7
        p[1] = near ? 1u : 0u;
        peridotPutLe32(p + 5u, seq); // Monotonic seq guarantees VendorMessage report is never dedup-skipped
        peridotPutLe32(p + 9u, reason);
        snsBuf->setLength(kProxReportBytes);
        gate->runAction(&PeridotHidInput::gatedReportAction, snsBuf, (void *)6, nullptr, nullptr);
    }

    void sendAlsSample(uint32_t lux, uint32_t rawPho, uint32_t rawIr) {
        if (!running || !snsBuf || !gate || role != kRoleAls) return;
        static uint32_t sAlsSeq = 0;
        const uint32_t seq = ++sAlsSeq;
        __atomic_store_n(&native_hid_cur_lux, lux, __ATOMIC_RELAXED);
        __atomic_store_n(&native_hid_als_ch0, rawPho, __ATOMIC_RELAXED);
        __atomic_store_n(&native_hid_als_ch1, rawIr, __ATOMIC_RELAXED);
        uint8_t *p = reinterpret_cast<uint8_t *>(snsBuf->getBytesNoCopy());
        bzero(p, kAlsReportBytes);
        p[0] = 8u; // Report ID 8
        peridotPutLe32(p + 1u, lux);
        peridotPutLe32(p + 5u, rawPho);
        peridotPutLe32(p + 9u, rawIr);
        peridotPutLe32(p + 13u, seq); // Monotonic seq guarantees VendorMessage report is never dedup-skipped
        snsBuf->setLength(kAlsReportBytes);
        gate->runAction(&PeridotHidInput::gatedReportAction, snsBuf, (void *)7, nullptr, nullptr);
    }


    uint32_t queryEventDriverOpen() {
        uint32_t open = 0;
        OSIterator *it1 = getChildIterator(gIOServicePlane);
        if (!it1) return 0;
        OSObject *o1 = nullptr;
        while ((o1 = it1->getNextObject()) && !open) {
            IOService *iface = OSDynamicCast(IOService, o1);
            if (!iface) continue;
            OSIterator *it2 = iface->getChildIterator(gIOServicePlane);
            if (it2) {
                OSObject *o2 = nullptr;
                while ((o2 = it2->getNextObject()) && !open) {
                    IOService *ev = OSDynamicCast(IOService, o2);
                    if (ev) {
                        if (role == kRoleOrientation) {
                            OSObject *oriObj = ev->copyProperty("ReportInterval");
                            if (OSNumber *n = OSDynamicCast(OSNumber, oriObj)) {
                                native_hid_os_ri = n->unsigned32BitValue();
                            }
                            OSSafeReleaseNULL(oriObj);
                            OSObject *obiObj = ev->copyProperty("BatchInterval");
                            if (OSNumber *n = OSDynamicCast(OSNumber, obiObj)) {
                                native_hid_os_bi = n->unsigned32BitValue();
                            }
                            OSSafeReleaseNULL(obiObj);
                        } else if (role == kRoleProximity) {
                            OSObject *dmObj = ev->copyProperty("DetectionMode");
                            if (OSNumber *n = OSDynamicCast(OSNumber, dmObj)) {
                                __atomic_store_n(&native_hid_prx_mode, n->unsigned32BitValue(), __ATOMIC_RELAXED);
                            }
                            OSSafeReleaseNULL(dmObj);
                        }
                        if (ev->isOpen()) open = 1;
                    }
                }
                it2->release();
            }
        }
        it1->release();
        return open;
    }

    void sendTouchFrame(uint32_t count, const int *xs, const int *ys, const int *ids) {
        if (!running || !touchBuf || !gate) return;
        static bool prevDown[TB_TOUCH_SLOTS]{};
        static uint16_t prevX[TB_TOUCH_SLOTS]{}, prevY[TB_TOUCH_SLOTS]{};

        bool curDown[TB_TOUCH_SLOTS]{};
        uint16_t curX[TB_TOUCH_SLOTS]{}, curY[TB_TOUCH_SLOTS]{};
        /* PERIDOT_F528_ALS_PROX_HID Rev-8: suppress touch contacts only in active receiver calls (md>=2), never passive baseline (md=1). */
        if (__atomic_load_n(&native_hid_prx_mode, __ATOMIC_RELAXED) >= 2u &&
            __atomic_load_n(&native_hid_cur_prox, __ATOMIC_RELAXED) != 0u) {
            count = 0u;
        }
        if (count > TB_TOUCH_SLOTS) count = TB_TOUCH_SLOTS;
        for (uint32_t i = 0; i < count; ++i) {
            unsigned k = (ids[i] >= 0 && ids[i] < (int)TB_TOUCH_SLOTS)
                ? (unsigned)ids[i]
                : ((unsigned)ids[i] % TB_TOUCH_SLOTS);
            uint32_t rx = (uint32_t)(xs[i] < 0 ? 0 : (xs[i] > 65535 ? 65535 : xs[i]));
            uint32_t ry = (uint32_t)(ys[i] < 0 ? 0 : (ys[i] > 65535 ? 65535 : ys[i]));
            uint16_t x = (uint16_t)((rx * kTouchLogMaxX + 32767u) / 65535u);
            uint16_t y = (uint16_t)((ry * kTouchLogMaxY + 32767u) / 65535u);
            curDown[k] = true;
            curX[k] = x;
            curY[k] = y;
        }

        uint8_t *p = reinterpret_cast<uint8_t *>(touchBuf->getBytesNoCopy());
        bzero(p, kTouchReportBytes);
        p[0] = 1; // Report ID 1

        uint32_t activeOrLifted = 0;
        for (unsigned k = 0; k < TB_TOUCH_SLOTS; ++k) {
            uint8_t *slot = p + 1 + k * 10;
            slot[1] = (uint8_t)(k + 1u); // Stable non-zero Contact Identifier per slot (1..10)
            if (curDown[k]) {
                slot[0] = 0x07; // TipSwitch | InRange | TouchValid(Finger)
                slot[2] = (uint8_t)(curX[k] & 0xff);
                slot[3] = (uint8_t)(curX[k] >> 8);
                slot[4] = (uint8_t)(curY[k] & 0xff);
                slot[5] = (uint8_t)(curY[k] >> 8);
                slot[6] = (uint8_t)(kTouchFingerDiam & 0xff);
                slot[7] = (uint8_t)(kTouchFingerDiam >> 8);
                slot[8] = (uint8_t)(kTouchFingerDiam & 0xff);
                slot[9] = (uint8_t)(kTouchFingerDiam >> 8);
                prevX[k] = curX[k];
                prevY[k] = curY[k];
                ++activeOrLifted;
            } else {
                // Keep TouchValid=1 & last (X, Y) so lift-off keeps Finger type & position,
                // and steady idle slots stay byte-identical so IOHIDEventDriver skips them.
                slot[0] = 0x04; // TouchValid=1, TipSwitch=0, InRange=0
                slot[2] = (uint8_t)(prevX[k] & 0xff);
                slot[3] = (uint8_t)(prevX[k] >> 8);
                slot[4] = (uint8_t)(prevY[k] & 0xff);
                slot[5] = (uint8_t)(prevY[k] >> 8);
                slot[6] = 0;
                slot[7] = 0;
                slot[8] = 0;
                slot[9] = 0;
                if (prevDown[k]) {
                    ++activeOrLifted;
                }
            }
            prevDown[k] = curDown[k];
        }
        if (activeOrLifted == 0) return;
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        uint16_t scanTime = (uint16_t)((ns / 100000ULL) & 0x7fffu);
        p[101] = (uint8_t)(scanTime & 0xff);
        p[102] = (uint8_t)(scanTime >> 8);
        p[103] = (uint8_t)activeOrLifted;
        touchBuf->setLength(kTouchReportBytes);
        gate->runAction(&PeridotHidInput::gatedReportAction, touchBuf, nullptr, nullptr, nullptr);
    }

    void sendButtons(uint8_t mask) {
        if (!running || !btnBuf || !gate) return;
        uint8_t *p = reinterpret_cast<uint8_t *>(btnBuf->getBytesNoCopy());
        p[0] = 2; // Report ID 2
        p[1] = mask;
        btnBuf->setLength(2);
        gate->runAction(&PeridotHidInput::gatedReportAction, btnBuf, (void *)1, nullptr, nullptr);
    }

    void sendSwipeUpUnlock() {
        int x = 32768, id = 1;
        for (int step = 0; step < 12; ++step) {
            int y = 63500 - step * 4400;
            sendTouchFrame(1, &x, &y, &id);
            IOSleep(15);
        }
        sendTouchFrame(0, nullptr, nullptr, nullptr);
    }

    static void touchSinkThunk(void *ctx) {
        PeridotHidInput *self = static_cast<PeridotHidInput *>(ctx);
        if (!self || !self->running) return;
        uint32_t s1, s2, count = 0;
        int xs[TB_TOUCH_SLOTS], ys[TB_TOUCH_SLOTS], ids[TB_TOUCH_SLOTS];
        for (int tries = 0; tries < 4; ++tries) {
            s1 = native_touch_seq;
            __asm__ volatile("dmb ish" ::: "memory");
            if (s1 & 1u) continue;
            count = native_touch_count;
            if (count > TB_TOUCH_SLOTS) count = TB_TOUCH_SLOTS;
            for (uint32_t i = 0; i < count; ++i) {
                xs[i] = native_touch_xs[i];
                ys[i] = native_touch_ys[i];
                ids[i] = native_touch_ids[i];
            }
            __asm__ volatile("dmb ish" ::: "memory");
            s2 = native_touch_seq;
            if (s1 == s2) {
                self->sendTouchFrame(count, xs, ys, ids);
                return;
            }
        }
    }

    static void updateHudSnapshot(IOService *tdev, IOService *bdev) {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        uint32_t sec = (uint32_t)(ns / 1000000000ULL);
        char l[80];
        const uint32_t cCyan  = 0xFF00E5FFu;
        const uint32_t cWhite = 0xFFFFFFFFu;
        const uint32_t cGreen = 0xFF66FF66u;
        const uint32_t cYel   = 0xFFFFFF44u;
        const uint32_t cWarn  = 0xFFFF9966u;

        // L0: Header
        hid100_snprintf(l, sizeof(l), "PERIDOT HID HUD f108  t=%us  swaps=%u  dk=0x%llx",
            sec, native_legacy_transfer_calls, (unsigned long long)gIODKDebug);
        native_hid_hud_set_line(0, l, cCyan);

        // L1: Probe status
        hid100_snprintf(l, sizeof(l), "PROBE stg=%u ld=%d mld=%d/%d par=%s ts=%u bs=%u nd=%u pers=%u",
            native_hid_stage, native_hid_load_status,
            native_hid_matching_load_status, native_hid_event_load_status,
            native_hid_parent_is_res ? "HIDRes" : "IORes",
            native_hid_ts_ok, native_hid_bs_ok, native_hid_desc_calls, native_hid_pers_ok);
        native_hid_hud_set_line(1, l, cWhite);

        // L2-L5: Touch & Buttons device trees + info + catalog
        char tTree[80], tInfo[80], tCat[40];
        char bTree[80], bInfo[80], bCat[40];
        inspectHidDevice(tdev, "T", tTree, sizeof(tTree), tInfo, sizeof(tInfo), tCat, sizeof(tCat));
        inspectHidDevice(bdev, "B", bTree, sizeof(bTree), bInfo, sizeof(bInfo), bCat, sizeof(bCat));
        native_hid_hud_set_line(2, tTree, cGreen);
        native_hid_hud_set_line(3, tInfo, cWhite);
        native_hid_hud_set_line(4, bTree, cGreen);
        native_hid_hud_set_line(5, bInfo, cWhite);

        // L6: Catalog match summary
        hid100_snprintf(l, sizeof(l), "CAT: %s  %s", tCat, bCat);
        native_hid_hud_set_line(6, l, cYel);

        // L7: Global IOHIDEventService list
        unsigned evCnt = 0, evOpen = 0;
        char evList[64] = "";
        size_t ep = 0;
        OSDictionary *match = IOService::serviceMatching("IOHIDEventService");
        if (match) {
            OSIterator *evIt = IOService::getMatchingServices(match);
            if (evIt) {
                OSObject *eo = nullptr;
                while ((eo = evIt->getNextObject())) {
                    ++evCnt;
                    IOService *es = OSDynamicCast(IOService, eo);
                    if (es) {
                        bool op = es->isOpen();
                        if (op) ++evOpen;
                        if (evCnt <= 4 && ep + 16 < sizeof(evList)) {
                            const char *cn = es->getMetaClass()->getClassName();
                            // Shorten common prefix "IOHID" or "AppleUserHID"
                            if (strncmp(cn, "IOHID", 5) == 0) cn += 5;
                            else if (strncmp(cn, "AppleUserHID", 12) == 0) cn += 9;
                            int w = hid100_snprintf(evList + ep, sizeof(evList) - ep, "%s%.10s:%u",
                                ep ? " " : "", cn, op ? 1u : 0u);
                            if (w > 0) ep += (size_t)w;
                        }
                    }
                }
                evIt->release();
            }
            match->release();
        }
        hid100_snprintf(l, sizeof(l), "EVSVC: %u/%u [%s]", evOpen, evCnt, evList[0] ? evList : "none");
        native_hid_hud_set_line(7, l, evOpen ? cGreen : cYel);

        // L8: System HID services
        uint32_t cSys = countMatchingClass("IOHIDSystem");
        uint32_t cRes = countMatchingClass("IOHIDResource");
        uint32_t cIf  = countMatchingClass("IOHIDInterface");
        uint32_t cDrv = countMatchingClass("IOHIDEventDriver");
        hid100_snprintf(l, sizeof(l), "SYS: HIDRes=%u HIDIf=%u EvDrv=%u HIDSys=%u mfb=%u",
            cRes, cIf, cDrv, cSys, srf90_mfb_total);
        native_hid_hud_set_line(8, l, cWhite);

        // L9: Report counters & return codes
        hid100_snprintf(l, sizeof(l), "RPT: brep=%u bhr=0x%x  trep=%u thr=0x%x",
            native_hid_btn_reports, (unsigned)native_hid_last_bhr,
            native_hid_touch_reports, (unsigned)native_hid_last_thr);
        native_hid_hud_set_line(9, l, cCyan);

        // L10: SPMI buttons real-time
        hid100_snprintf(l, sizeof(l), "BTN: spmi=%u err=%u now=0x%x seen=0x%x pon=%02x/%02x vol=%02x/%02x",
            native_hid_spmi_ok, native_hid_spmi_err, native_hid_cur_mask, native_hid_seen_mask,
            native_hid_spmi_pon_rt, native_hid_spmi_pon_base,
            native_hid_spmi_vol_rt, native_hid_spmi_vol_base);
        native_hid_hud_set_line(10, l, native_hid_cur_mask ? cGreen : cWhite);

        // L11: TouchProbe real-time
        hid100_snprintf(l, sizeof(l), "TCH: done=%u err=%d fr=%u/%u c=%u xy=(%d,%d) %.22s",
            native_touch_stage_done, native_touch_error,
            native_touch_valid, native_touch_frames,
            native_touch_count, native_touch_last_x, native_touch_last_y,
            native_touch_id_str);
        native_hid_hud_set_line(11, l, native_touch_count ? cGreen : cWhite);

        // L12-L15: backboardd / SpringBoard IOUserClient errors (srf90_uc_errs)
        uint32_t ucnt = __atomic_load_n(&srf90_uc_err_cnt, __ATOMIC_RELAXED);
        uint32_t show = ucnt < 16 ? ucnt : 16;
        hid100_snprintf(l, sizeof(l), "UC-ERR (backboard/SB total=%u):", ucnt);
        native_hid_hud_set_line(12, l, ucnt ? cWarn : cWhite);
        for (unsigned i = 0; i < 3; ++i) {
            if (i < show) {
                // Show most recent 3 entries
                uint32_t idx = (show > 3) ? (show - 3 + i) : i;
                hid100_snprintf(l, sizeof(l), "  #%u pid=%d %.22s sel=%u rc=0x%x",
                    idx, srf90_uc_errs[idx].pid, srf90_uc_errs[idx].cls,
                    srf90_uc_errs[idx].sel, (unsigned)srf90_uc_errs[idx].rc);
                native_hid_hud_set_line(13 + i, l, cWarn);
            } else {
                native_hid_hud_set_line(13 + i, "", cWhite);
            }
        }
    }

    static void buttonThreadThunk(void *arg, wait_result_t) {
        PeridotHidInput *self = static_cast<PeridotHidInput *>(arg);
        thread_set_thread_name(current_thread(), "peridot-buttons");
        IOSleep(200);
        SpmiObserver spmi;
        bool spmiOk = spmi.init();
        if (spmiOk) native_hid_spmi_ok = 1;
        unsigned holdTicks = 0;
        while (self->running) {
            self->ensureBackboardProperties();
            if (self->peerTouch) self->peerTouch->ensureBackboardProperties();

            if (spmiOk) {
                bool pwr = false, vd = false, vu = false;
                spmi.poll(pwr, vd, vu);
                uint8_t mask = (pwr ? 0x01u : 0u) | (vu ? 0x02u : 0u) | (vd ? 0x04u : 0u);
                native_hid_cur_mask = mask;
                if (mask) native_hid_seen_mask |= mask;
                if (mask != self->lastBtnMask) {
                    if (mask == 0 && holdTicks < 4) {
                        ++holdTicks;
                    } else {
                        self->lastBtnMask = mask;
                        holdTicks = (mask != 0) ? 1 : 0;
                        self->sendButtons(mask);
                    }
                } else if (mask != 0 && holdTicks < 100) {
                    ++holdTicks;
                }
            }
            IOSleep(25);
        }
    }
};

OSDefineMetaClassAndStructors(PeridotHidInput, IOHIDDevice)

static IOService *activeTouchDevice = nullptr;
static IOService *activeBtnDevice = nullptr;
static PeridotHidInput *activeAccelDevice = nullptr;
static PeridotHidInput *activeGyroDevice = nullptr;
static PeridotHidInput *activeOrientDevice = nullptr;
static PeridotHidInput *activeDevMotionDevice = nullptr;
static PeridotHidInput *activeProxDevice = nullptr;
static PeridotHidInput *activeAlsDevice = nullptr;

// Lock-free O(1) sink invoked from ADSP GLINK RX callback; never blocks or acquires IOWorkLoop.
static void sensorSinkThunk(uint32_t kind, int32_t x, int32_t y, int32_t z, void *) {
    SensorSeqSlot *slot = (kind == 0u) ? &gSnsLatestAccel
                        : (kind == 1u) ? &gSnsLatestGyro
                        : (kind == 2u) ? &gSnsLatestAls
                        : &gSnsLatestProx;
    uint32_t s = __atomic_load_n(&slot->seq, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->seq, s + 1u, __ATOMIC_RELAXED);
    __asm__ volatile("dmb ish" ::: "memory");
    slot->x = x;
    slot->y = y;
    slot->z = z;
    __asm__ volatile("dmb ish" ::: "memory");
    __atomic_store_n(&slot->seq, s + 2u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gSnsWakeToken);
}

static bool readSeqSlot(const SensorSeqSlot *slot, uint32_t &lastSeq, int32_t &ox, int32_t &oy, int32_t &oz) {
    for (int tries = 0; tries < 4; ++tries) {
        uint32_t s1 = __atomic_load_n(&slot->seq, __ATOMIC_ACQUIRE);
        if ((s1 & 1u) != 0u || s1 == lastSeq) return false;
        __asm__ volatile("dmb ish" ::: "memory");
        int32_t x = slot->x;
        int32_t y = slot->y;
        int32_t z = slot->z;
        __asm__ volatile("dmb ish" ::: "memory");
        uint32_t s2 = __atomic_load_n(&slot->seq, __ATOMIC_ACQUIRE);
        if (s1 == s2) {
            lastSeq = s1;
            ox = x; oy = y; oz = z;
            return true;
        }
    }
    return false;
}

static inline int16_t clampAccelMg(int64_t v) {
    if (v > 16000) return 16000;
    if (v < -16000) return -16000;
    return (int16_t)v;
}

static inline int32_t clampGyroMdps(int64_t v) {
    if (v > 2000000) return 2000000;
    if (v < -2000000) return -2000000;
    return (int32_t)v;
}

// PERIDOT_F353_ORIENT_STABLE: wide-tilt hysteresis classifier matching iOS AOP / WindowOrientationListener.
// Avoids swallowing handheld angled holds (25..55 deg) into FaceUp and tolerates normal wrist-turn inertia.
static uint8_t classifyOrientationMg(int32_t ax, int32_t ay, int32_t az, uint8_t cur) {
    // Reject only extreme free-fall (< 0.35g) or hard shocks (> 2.2g)
    int64_t mag2 = (int64_t)ax * ax + (int64_t)ay * ay + (int64_t)az * az;
    if (mag2 < 122500LL || mag2 > 4840000LL) return cur;
    int32_t aax = ax < 0 ? -ax : ax;
    int32_t aay = ay < 0 ? -ay : ay;
    int32_t aaz = az < 0 ? -az : az;

    // Hysteretic flat zone: once upright/landscape (1..4), require near-flat (< ~22 deg) to drop to FaceUp/Down;
    // when currently flat/unknown (0,5,6), exit flat as soon as tilted > ~20 deg (aax or aay > 340mg).
    if (cur >= 1u && cur <= 4u) {
        if (aaz > 920 && aax < 300 && aay < 300) {
            return (az < 0) ? 5u : 6u; // 5=FaceUp, 6=FaceDown
        }
    } else {
        if (aaz > 860 && aax < 340 && aay < 340) {
            return (az < 0) ? 5u : 6u;
        }
    }

    // Upright / landscape: dominant axis > 340mg (works even at 68 deg reclined hold)
    // with 1.35x orthogonal ratio (~36.5 deg / 53.5 deg hysteresis around 45 deg diagonal).
    if (aay > 340 && aay * 20 > aax * 27) {
        return (ay < 0) ? 1u : 2u; // 1=Portrait, 2=PortraitUpsideDown
    }
    if (aax > 340 && aax * 20 > aay * 27) {
        return (ax < 0) ? 3u : 4u; // 3=LandscapeLeft, 4=LandscapeRight
    }
    return cur;
}

static void sensorHidThreadThunk(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "peridot-hid-sns");
    uint32_t lastASeq = 0, lastGSeq = 0, lastAlsSeq = 0, lastProxSeq = 0;
    uint32_t prevAlsOpen = 0, prevPrxOpen = 0, prevPrxMode = 0, prevDispOff = 0;
    int32_t filtX = 0, filtY = 0, filtZ = 0;
    bool filtInit = false;
    uint8_t curOrient = 0;
    uint8_t pendOrient = 0;
    uint32_t pendScore = 0;
    uint32_t frameTick = 0;
    uint32_t syncCountdown = 6000u; // 30s @ 200Hz idle-only resync
    uint32_t sinceChange = 0;
    uint32_t prevOsOpen = 0;
    // PERIDOT_F359_SPU_DEVMOTION6: Pure-integer Q24 6-Axis Mahony fusion state
    constexpr int64_t kQ24 = (1LL << 24);
    int64_t dmQx = 0, dmQy = 0, dmQz = 0, dmQw = kQ24;
    int64_t dmAccX = 0, dmAccY = 0, dmAccZ = -kQ24;
    int64_t dmGyrX = 0, dmGyrY = 0, dmGyrZ = 0;
    uint64_t dmLastNs = 0;
    uint32_t dmDiv = 0;
    bool dmHasAcc = false;
    for (;;) {
        PeridotHidInput *adev = activeAccelDevice;
        PeridotHidInput *gdev = activeGyroDevice;
        PeridotHidInput *odev = activeOrientDevice;
        PeridotHidInput *dmdev = activeDevMotionDevice;
        PeridotHidInput *pdev = activeProxDevice;
        PeridotHidInput *ldev = activeAlsDevice;
        if (adev) adev->ensureBackboardProperties();
        if (gdev) gdev->ensureBackboardProperties();
        if (odev) odev->ensureBackboardProperties();
        if (dmdev) dmdev->ensureBackboardProperties();
        if (pdev) pdev->ensureBackboardProperties();
        if (ldev) ldev->ensureBackboardProperties();

        bool did = false;
        int32_t rx = 0, ry = 0, rz = 0;
        if (adev && readSeqSlot(&gSnsLatestAccel, lastASeq, rx, ry, rz)) {
            // Android/QSH proper acceleration (milli-m/s^2, face-up = (0,0,+9807))
            // -> iOS CoreMotion gravity vector (milli-g, face-up = (0,0,-1000)): negate all 3 axes.
            int16_t ax = clampAccelMg(-((int64_t)rx * 1000LL) / 9807LL);
            int16_t ay = clampAccelMg(-((int64_t)ry * 1000LL) / 9807LL);
            int16_t az = clampAccelMg(-((int64_t)rz * 1000LL) / 9807LL);
            adev->sendAccelMilliG(ax, ay, az);
            // Update Q24 accel in g (iOS gravity convention: face-up = (0, 0, -1g))
            dmAccX = (-((int64_t)rx) * kQ24) / 9807LL;
            dmAccY = (-((int64_t)ry) * kQ24) / 9807LL;
            dmAccZ = (-((int64_t)rz) * kQ24) / 9807LL;
            dmHasAcc = true;
            did = true;

            // Fast EMA (alpha = 1/8 @ 200Hz => ~40ms)
            if (!filtInit) {
                filtX = ax; filtY = ay; filtZ = az; filtInit = true;
            } else {
                filtX = (filtX * 7 + ax) / 8;
                filtY = (filtY * 7 + ay) / 8;
                filtZ = (filtZ * 7 + az) / 8;
            }

            if (odev) {
                uint8_t cand = classifyOrientationMg(filtX, filtY, filtZ, curOrient);
                if (cand != 0u && cand != curOrient) {
                    if (cand == pendOrient) {
                        pendScore += 2u;
                    } else {
                        pendOrient = cand;
                        pendScore = 2u;
                    }
                    if (pendScore >= 24u) { // 12 consistent frames @ 200Hz (~60ms)
                        uint8_t oldOri = curOrient;
                        curOrient = cand;
                        pendScore = 0u;
                        sinceChange = 0u;
                        native_hid_cur_orient = curOrient;
                        __atomic_fetch_add(&native_hid_orient_changes, 1u, __ATOMIC_RELAXED);
                        if (peridot_power_note_orient_change) peridot_power_note_orient_change();
                        odev->emitOrientationEdge(oldOri, curOrient);
                        syncCountdown = 6000u; // 30s
                    }
                } else if (pendScore > 0u) {
                    pendScore -= 1u;
                    if (pendScore == 0u) pendOrient = curOrient;
                }
            }
            if (sinceChange < 1000000u) ++sinceChange;

            // Refresh ev->isOpen() once per second (every 200 frames)
            if ((++frameTick % 200u) == 0u) {
                native_hid_as_open = adev->queryEventDriverOpen();
                if (gdev) native_hid_gs_open = gdev->queryEventDriverOpen();
                if (dmdev) native_hid_dm_open = dmdev->queryEventDriverOpen();
                if (pdev) {
                    uint32_t po = pdev->queryEventDriverOpen();
                    native_hid_prx_open = po;
                    const uint32_t curMode = __atomic_load_n(&native_hid_prx_mode, __ATOMIC_RELAXED);
                    if ((po && !prevPrxOpen) || (curMode != prevPrxMode && curMode != 0u)) {
                        const bool near = (__atomic_load_n(&native_hid_cur_prox, __ATOMIC_RELAXED) != 0u);
                        pdev->sendProximityState(near, near ? 100u : 998u,
                                                 __atomic_load_n(&native_hid_prx_reason, __ATOMIC_RELAXED));
                    }
                    prevPrxOpen = po;
                    prevPrxMode = curMode;
                }
                if (ldev) {
                    uint32_t lo = ldev->queryEventDriverOpen();
                    native_hid_als_open = lo;
                    const uint32_t curOff = (&peridot_display_off) ? __atomic_load_n(&peridot_display_off, __ATOMIC_RELAXED) : 0u;
                    if ((lo && !prevAlsOpen) || (prevDispOff != 0u && curOff == 0u)) {
                        ldev->sendAlsSample(__atomic_load_n(&native_hid_cur_lux, __ATOMIC_RELAXED),
                                            __atomic_load_n(&native_hid_als_ch0, __ATOMIC_RELAXED),
                                            __atomic_load_n(&native_hid_als_ch1, __ATOMIC_RELAXED));
                    }
                    prevAlsOpen = lo;
                    prevDispOff = curOff;
                }
                if (odev) {
                    uint32_t oo = odev->queryEventDriverOpen();
                    native_hid_os_open = oo;
                    if (oo && !prevOsOpen && curOrient != 0u) {
                        odev->emitOrientationEdge(curOrient, curOrient);
                        syncCountdown = 6000u;
                    }
                    prevOsOpen = oo;
                }
            }
            // Low-frequency 30s idle-only resync (never fires during active rotation)
            if (odev && curOrient != 0u) {
                if (syncCountdown == 0u) {
                    if (sinceChange >= 600u) { // >= 3s steady
                        odev->emitOrientationEdge(curOrient, curOrient);
                        syncCountdown = 6000u;
                    }
                } else {
                    --syncCountdown;
                }
            }
        }
        if (gdev && readSeqSlot(&gSnsLatestGyro, lastGSeq, rx, ry, rz)) {
            uint64_t nowNs = 0;
            absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);

            // QSH gyro (milli-rad/s) -> HID HUTRR39b / Apple SPU (milli-deg/s): * 180/pi (57.29578).
            int32_t gx = clampGyroMdps(((int64_t)rx * 57296LL) / 1000LL);
            int32_t gy = clampGyroMdps(((int64_t)ry * 57296LL) / 1000LL);
            int32_t gz = clampGyroMdps(((int64_t)rz * 57296LL) / 1000LL);
            gdev->sendGyroMilliDps(gx, gy, gz);
            // Update Q24 gyro in rad/s (rx,ry,rz are milli-rad/s) & step 6-Axis Mahony filter
            dmGyrX = ((int64_t)rx * kQ24) / 1000LL;
            dmGyrY = ((int64_t)ry * kQ24) / 1000LL;
            dmGyrZ = ((int64_t)rz * kQ24) / 1000LL;
            uint64_t dtUs = 5000ULL;
            if (dmLastNs != 0u && nowNs > dmLastNs) {
                uint64_t d = (nowNs - dmLastNs) / 1000ULL;
                if (d >= 500ULL && d <= 50000ULL) dtUs = d;
            }
            dmLastNs = nowNs;
            // Estimated body gravity from q: (2*(qy*qw - qx*qz), -2*(qx*qw + qy*qz), 2*(qx*qx + qy*qy) - 1)
            int64_t gxEst = (dmQy * dmQw - dmQx * dmQz) >> 23;
            int64_t gyEst = -((dmQx * dmQw + dmQy * dmQz) >> 23);
            int64_t gzEst = ((dmQx * dmQx + dmQy * dmQy) >> 23) - kQ24;
            int64_t wx = dmGyrX, wy = dmGyrY, wz = dmGyrZ;
            if (dmHasAcc) {
                // Downshift to Q20 for overflow-proof norm^2
                int64_t ax20 = dmAccX >> 4, ay20 = dmAccY >> 4, az20 = dmAccZ >> 4;
                uint64_t n2 = (uint64_t)(ax20 * ax20 + ay20 * ay20 + az20 * az20);
                // Only apply gravity feedback when |a| is within ~[0.5g, 1.5g]
                if (n2 > (1ULL << 38) && n2 < (3ULL << 40)) {
                    uint64_t an = peridotIsqrt64(n2);
                    if (an > 0u) {
                        int64_t ahx = (ax20 * kQ24) / (int64_t)an;
                        int64_t ahy = (ay20 * kQ24) / (int64_t)an;
                        int64_t ahz = (az20 * kQ24) / (int64_t)an;
                        // Error e = a_hat x g_est (Q24)
                        int64_t ex = (ahy * gzEst - ahz * gyEst) >> 24;
                        int64_t ey = (ahz * gxEst - ahx * gzEst) >> 24;
                        int64_t ez = (ahx * gyEst - ahy * gxEst) >> 24;
                        // Kp = 1.0 rad/s per unit cross-product error (smooth, no jitter)
                        wx += ex;
                        wy += ey;
                        wz += ez;
                    }
                }
            }
            // dq = 0.5 * dt * q * (0, wx, wy, wz); dt_us / 2_000_000
            int64_t dqx = ((dmQw * wx + dmQy * wz - dmQz * wy) >> 24);
            int64_t dqy = ((dmQw * wy - dmQx * wz + dmQz * wx) >> 24);
            int64_t dqz = ((dmQw * wz + dmQx * wy - dmQy * wx) >> 24);
            int64_t dqw = ((-dmQx * wx - dmQy * wy - dmQz * wz) >> 24);
            dmQx += (dqx * (int64_t)dtUs) / 2000000LL;
            dmQy += (dqy * (int64_t)dtUs) / 2000000LL;
            dmQz += (dqz * (int64_t)dtUs) / 2000000LL;
            dmQw += (dqw * (int64_t)dtUs) / 2000000LL;
            uint64_t qn2 = (uint64_t)(dmQx * dmQx + dmQy * dmQy + dmQz * dmQz + dmQw * dmQw);
            uint64_t qn = peridotIsqrt64(qn2);
            if (qn > 1024u) {
                dmQx = (dmQx * kQ24) / (int64_t)qn;
                dmQy = (dmQy * kQ24) / (int64_t)qn;
                dmQz = (dmQz * kQ24) / (int64_t)qn;
                dmQw = (dmQw * kQ24) / (int64_t)qn;
            } else {
                dmQx = 0; dmQy = 0; dmQz = 0; dmQw = kQ24;
            }
            // Emit SPU 6-Axis DeviceMotion at 100 Hz (every 2nd 200Hz gyro sample)
            if (dmdev && ((++dmDiv & 1u) == 0u)) {
                int64_t uax = dmHasAcc ? (dmAccX - gxEst) : 0;
                int64_t uay = dmHasAcc ? (dmAccY - gyEst) : 0;
                int64_t uaz = dmHasAcc ? (dmAccZ - gzEst) : 0;
                dmdev->sendDeviceMotionV4(dmQx, dmQy, dmQz, dmQw,
                                          dmGyrX, dmGyrY, dmGyrZ,
                                          uax, uay, uaz);
            }
            did = true;
        }
        if (ldev && readSeqSlot(&gSnsLatestAls, lastAlsSeq, rx, ry, rz)) {
            const uint32_t lux = (rx > 0) ? (uint32_t)rx : 0u;
            const uint32_t pho = (ry > 0) ? (uint32_t)ry : 0u;
            const uint32_t ir  = (rz > 0) ? (uint32_t)rz : 0u;
            ldev->sendAlsSample(lux, pho, ir);
            did = true;
        }
        if (pdev && readSeqSlot(&gSnsLatestProx, lastProxSeq, rx, ry, rz)) {
            const bool near = (rx != 0);
            const uint16_t lvl = (ry >= 0 && ry <= 1000) ? (uint16_t)ry : (near ? 0u : 1000u);
            pdev->sendProximityState(near, lvl, (uint32_t)rz);
            did = true;
        }
        if (!did) {
            assert_wait_timeout((event_t)&gSnsWakeToken, THREAD_UNINT, 200u, 1000u * NSEC_PER_USEC);
            thread_block(THREAD_CONTINUE_NULL);
        }
    }
}

static void hudThreadThunk(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "peridot-hid-hud");
    for (;;) {
        PeridotHidInput::updateHudSnapshot(activeTouchDevice, activeBtnDevice);
        native_hid_hud_paint(0);
        IOSleep(250);
    }
}

static bool registerPeridotInKernelHidPersonality() {
    if (!gIOCatalogue) return false;
    OSDictionary *pers = OSDictionary::withCapacity(8);
    OSArray *pairs = OSArray::withCapacity(8);
    OSDictionary *pTouch  = OSDictionary::withCapacity(2);
    OSDictionary *pCons   = OSDictionary::withCapacity(2);
    OSDictionary *pAccel  = OSDictionary::withCapacity(2);
    OSDictionary *pGyro   = OSDictionary::withCapacity(2);
    OSDictionary *pOrient = OSDictionary::withCapacity(2);
    OSDictionary *pDevMot = OSDictionary::withCapacity(2);
    OSDictionary *pProx   = OSDictionary::withCapacity(2);
    OSDictionary *pAls    = OSDictionary::withCapacity(2);
    OSArray *arr = OSArray::withCapacity(1);
    OSString *sBundle = OSString::withCString("com.apple.iokit.IOHIDFamily");
    OSString *sClass = OSString::withCString("IOHIDEventDriver");
    OSString *sProv = OSString::withCString("IOHIDInterface");
    OSString *sTrans = OSString::withCString("SPI");
    OSNumber *nScore  = OSNumber::withNumber((uint32_t)100000u, 32);
    OSNumber *nPg13   = OSNumber::withNumber((uint32_t)13u, 32);
    OSNumber *nUs4    = OSNumber::withNumber((uint32_t)4u, 32);
    OSNumber *nPg12   = OSNumber::withNumber((uint32_t)12u, 32);
    OSNumber *nUs1    = OSNumber::withNumber((uint32_t)1u, 32);
    OSNumber *nPgFF00 = OSNumber::withNumber((uint32_t)0xFF00u, 32);
    OSNumber *nUs3    = OSNumber::withNumber((uint32_t)0x0003u, 32);
    OSNumber *nUs9    = OSNumber::withNumber((uint32_t)0x0009u, 32);
    OSNumber *nUs8    = OSNumber::withNumber((uint32_t)0x0008u, 32);
    OSNumber *nPg20   = OSNumber::withNumber((uint32_t)0x0020u, 32);
    OSNumber *nUs8A   = OSNumber::withNumber((uint32_t)0x008Au, 32);
    OSNumber *nPgFF0C = OSNumber::withNumber((uint32_t)0xFF0Cu, 32);
    OSNumber *nUs5    = OSNumber::withNumber((uint32_t)0x0005u, 32);
    bool ok = false;
    if (pers && pairs && pTouch && pCons && pAccel && pGyro && pOrient && pDevMot && pProx && pAls && arr &&
        sBundle && sClass && sProv && sTrans &&
        nScore && nPg13 && nUs4 && nPg12 && nUs1 && nPgFF00 && nUs3 && nUs9 && nUs8 && nPg20 && nUs8A && nPgFF0C && nUs5) {
        pTouch->setObject("DeviceUsagePage", nPg13);
        pTouch->setObject("DeviceUsage", nUs4);
        pCons->setObject("DeviceUsagePage", nPg12);
        pCons->setObject("DeviceUsage", nUs1);
        pAccel->setObject("DeviceUsagePage", nPgFF00);
        pAccel->setObject("DeviceUsage", nUs3);
        pGyro->setObject("DeviceUsagePage", nPgFF00);
        pGyro->setObject("DeviceUsage", nUs9);
        pOrient->setObject("DeviceUsagePage", nPg20);
        pOrient->setObject("DeviceUsage", nUs8A);
        pDevMot->setObject("DeviceUsagePage", nPgFF0C);
        pDevMot->setObject("DeviceUsage", nUs5);
        pProx->setObject("DeviceUsagePage", nPgFF00);
        pProx->setObject("DeviceUsage", nUs8);
        pAls->setObject("DeviceUsagePage", nPgFF00);
        pAls->setObject("DeviceUsage", nUs4);
        pairs->setObject(pTouch);
        pairs->setObject(pCons);
        pairs->setObject(pAccel);
        pairs->setObject(pGyro);
        pairs->setObject(pOrient);
        pairs->setObject(pDevMot);
        pairs->setObject(pProx);
        pairs->setObject(pAls);
        pers->setObject("CFBundleIdentifier", sBundle);
        pers->setObject("IOClass", sClass);
        pers->setObject("IOProviderClass", sProv);
        pers->setObject("IOProbeScore", nScore);
        pers->setObject("Transport", sTrans);
        pers->setObject("DeviceUsagePairs", pairs);
        arr->setObject(pers);
        ok = gIOCatalogue->addDrivers(arr, true);
    }
    OSSafeReleaseNULL(nUs5);
    OSSafeReleaseNULL(nPgFF0C);
    OSSafeReleaseNULL(nUs8A);
    OSSafeReleaseNULL(nPg20);
    OSSafeReleaseNULL(nUs8);
    OSSafeReleaseNULL(nUs9);
    OSSafeReleaseNULL(nUs3);
    OSSafeReleaseNULL(nPgFF00);
    OSSafeReleaseNULL(nUs1);
    OSSafeReleaseNULL(nPg12);
    OSSafeReleaseNULL(nUs4);
    OSSafeReleaseNULL(nPg13);
    OSSafeReleaseNULL(nScore);
    OSSafeReleaseNULL(sTrans);
    OSSafeReleaseNULL(sProv);
    OSSafeReleaseNULL(sClass);
    OSSafeReleaseNULL(sBundle);
    OSSafeReleaseNULL(arr);
    OSSafeReleaseNULL(pAls);
    OSSafeReleaseNULL(pProx);
    OSSafeReleaseNULL(pDevMot);
    OSSafeReleaseNULL(pOrient);
    OSSafeReleaseNULL(pGyro);
    OSSafeReleaseNULL(pAccel);
    OSSafeReleaseNULL(pCons);
    OSSafeReleaseNULL(pTouch);
    OSSafeReleaseNULL(pairs);
    OSSafeReleaseNULL(pers);
    return ok;
}

static void startHudIfEnabled() {
    static bool started = false;
    if (started) return;
    unsigned hidHud = 0;
    PE_parse_boot_argn("hid-hud", &hidHud, sizeof(hidHud));
    if (hidHud != 1) return;
    started = true;
    PeridotHidInput::updateHudSnapshot(activeTouchDevice, activeBtnDevice);
    thread_t hth = THREAD_NULL;
    if (kernel_thread_start(&hudThreadThunk, nullptr, &hth) == KERN_SUCCESS) {
        thread_deallocate(hth);
    }
}

extern "C" void native_hid_input_probe(void) {
    if (native_hid_stage) return;
    startHudIfEnabled();
    unsigned enabled = 0;
    PE_parse_boot_argn("offline-hid-input", &enabled, sizeof(enabled));
    if (enabled != 1) { native_hid_stage = 1; return; }
    native_hid_stage = 2;
    native_hid_load_status = OSKext::loadKextWithIdentifier(
        "com.apple.iokit.IOHIDFamily", false, false,
        kOSKextExcludeNone, kOSKextExcludeNone);
    if (native_hid_load_status != 0) { native_hid_stage = 3; return; }
    native_hid_matching_load_status = OSKext::loadKextWithIdentifier(
        "com.apple.iokit.IOHIDEventDriverSafeBoot", false, false,
        kOSKextExcludeNone, kOSKextExcludeNone);
    native_hid_event_load_status = OSKext::loadKextWithIdentifier(
        "com.apple.iokit.IOHIDEventDriver", false, false,
        kOSKextExcludeNone, kOSKextExcludeNone);
    IOService::startDeferredMatches();
    native_hid_pers_ok = registerPeridotInKernelHidPersonality() ? 1u : 0u;
    native_hid_stage = 4;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { native_hid_stage = 5; return; }
    native_hid_input_static_init();
    OSMetaClass::postModLoad(handle);
    native_hid_stage = 6;

    // Wait for IOHIDResource (standard provider for bridged HID devices on iOS 27).
    IOService *parent = nullptr;
    OSDictionary *resMatch = IOService::serviceMatching("IOHIDResource");
    if (resMatch) {
        parent = IOService::waitForMatchingService(resMatch, 5000000000ULL);
        resMatch->release();
    }
    bool releaseParent = (parent != nullptr);
    native_hid_parent_is_res = releaseParent ? 1u : 0u;
    if (!parent) {
        parent = IOService::getResourceService();
    }

    // 1. Standalone Touch Screen IOHIDDevice (Digitizer 0x0D/0x04)
    PeridotHidInput *tdev = new PeridotHidInput;
    bool tAtt = false, tStart = false;
    if (tdev && parent && tdev->init()) {
        tdev->configureRole(PeridotHidInput::kRoleTouch, nullptr);
        tAtt = tdev->attach(parent);
        if (tAtt) tStart = tdev->start(parent);
    }
    if (tStart) {
        activeTouchDevice = tdev;
        native_hid_ts_ok = 1;
    } else {
        if (tAtt) tdev->detach(parent);
        OSSafeReleaseNULL(tdev);
    }

    // 2. Standalone Consumer Buttons IOHIDDevice (Consumer 0x0C/0x01)
    PeridotHidInput *bdev = new PeridotHidInput;
    bool bAtt = false, bStart = false;
    if (bdev && parent && bdev->init()) {
        bdev->configureRole(PeridotHidInput::kRoleButtons, tdev);
        bAtt = bdev->attach(parent);
        if (bAtt) bStart = bdev->start(parent);
    }
    if (bStart) {
        activeBtnDevice = bdev;
        native_hid_bs_ok = 1;
    } else {
        if (bAtt) bdev->detach(parent);
        OSSafeReleaseNULL(bdev);
    }

    // 3. Standalone Accelerometer 3D IOHIDDevice (Apple SPU 0xFF00/0x03, Report ID 3)
    PeridotHidInput *adev = new PeridotHidInput;
    bool aAtt = false, aStart = false;
    if (adev && parent && adev->init()) {
        adev->configureRole(PeridotHidInput::kRoleAccel, nullptr);
        aAtt = adev->attach(parent);
        if (aAtt) aStart = adev->start(parent);
    }
    if (aStart) {
        activeAccelDevice = adev;
        native_hid_as_ok = 1;
    } else {
        if (aAtt) adev->detach(parent);
        OSSafeReleaseNULL(adev);
    }

    // 4. Standalone Gyrometer 3D IOHIDDevice (Apple SPU 0xFF00/0x09, Report ID 4)
    PeridotHidInput *gdev = new PeridotHidInput;
    bool gAtt = false, gStart = false;
    if (gdev && parent && gdev->init()) {
        gdev->configureRole(PeridotHidInput::kRoleGyro, nullptr);
        gAtt = gdev->attach(parent);
        if (gAtt) gStart = gdev->start(parent);
    }
    if (gStart) {
        activeGyroDevice = gdev;
        native_hid_gs_ok = 1;
    } else {
        if (gAtt) gdev->detach(parent);
        OSSafeReleaseNULL(gdev);
    }

    // 5. Standalone Device Orientation IOHIDDevice (Sensor 0x20/0x8A, Report ID 5)
    PeridotHidInput *odev = new PeridotHidInput;
    bool oAtt = false, oStart = false;
    if (odev && parent && odev->init()) {
        odev->configureRole(PeridotHidInput::kRoleOrientation, nullptr);
        oAtt = odev->attach(parent);
        if (oAtt) oStart = odev->start(parent);
    }
    if (oStart) {
        activeOrientDevice = odev;
        native_hid_os_ok = 1;
    } else {
        if (oAtt) odev->detach(parent);
        OSSafeReleaseNULL(odev);
    }

    // 6. Standalone 6-Axis SPU DeviceMotion IOHIDDevice (AppleVendorSensor 0xFF0C/0x05, Report ID 6)
    PeridotHidInput *dmdev = new PeridotHidInput;
    bool dmAtt = false, dmStart = false;
    if (dmdev && parent && dmdev->init()) {
        dmdev->configureRole(PeridotHidInput::kRoleDeviceMotion, nullptr);
        dmAtt = dmdev->attach(parent);
        if (dmAtt) dmStart = dmdev->start(parent);
    }
    if (dmStart) {
        activeDevMotionDevice = dmdev;
        native_hid_dm_ok = 1;
    } else {
        if (dmAtt) dmdev->detach(parent);
        OSSafeReleaseNULL(dmdev);
    }

    // 7. Standalone Proximity Sensor IOHIDDevice (AppleVendor 0xFF00/0x08 + Placement=1 + 0x20/0x12, Report ID 7)
    PeridotHidInput *pdev = new PeridotHidInput;
    bool pAtt = false, pStart = false;
    if (pdev && parent && pdev->init()) {
        pdev->configureRole(PeridotHidInput::kRoleProximity, nullptr);
        pAtt = pdev->attach(parent);
        if (pAtt) pStart = pdev->start(parent);
    }
    if (pStart) {
        activeProxDevice = pdev;
        native_hid_prx_ok = 1;
    } else {
        if (pAtt) pdev->detach(parent);
        OSSafeReleaseNULL(pdev);
    }

    // 8. Standalone Ambient Light Sensor IOHIDDevice (AppleVendor 0xFF00/0x04, Report ID 8)
    PeridotHidInput *ldev = new PeridotHidInput;
    bool lAtt = false, lStart = false;
    if (ldev && parent && ldev->init()) {
        ldev->configureRole(PeridotHidInput::kRoleAls, nullptr);
        lAtt = ldev->attach(parent);
        if (lAtt) lStart = ldev->start(parent);
    }
    if (lStart) {
        activeAlsDevice = ldev;
        native_hid_als_ok = 1;
    } else {
        if (lAtt) ldev->detach(parent);
        OSSafeReleaseNULL(ldev);
    }

    if (aStart || gStart || oStart || dmStart || pStart || lStart) {
        thread_t sth = THREAD_NULL;
        if (kernel_thread_start(&sensorHidThreadThunk, nullptr, &sth) == KERN_SUCCESS) {
            thread_deallocate(sth);
        }
        if (&peridot_sensor_set_hid_sink) {
            peridot_sensor_set_hid_sink(&sensorSinkThunk, nullptr);
        }
    }

    if (releaseParent) parent->release();

    if (tStart || bStart) {
        native_hid_stage = 10;
    } else {
        native_hid_stage = 7;
    }
    {
        char _hb[192];
        hid100_snprintf(_hb, sizeof(_hb), "HID108# f351 probe stg=%u ld=%d mld=%d/%d par=%u ts=%d bs=%d as=%d gs=%d os=%d nd=%u\n",
            native_hid_stage, native_hid_load_status,
            native_hid_matching_load_status, native_hid_event_load_status,
            native_hid_parent_is_res,
            tStart ? 1 : 0, bStart ? 1 : 0, aStart ? 1 : 0, gStart ? 1 : 0, oStart ? 1 : 0, native_hid_desc_calls);
        hid100_printf(_hb);
    }
}
