// SPDX-License-Identifier: BSD-2-Clause-Patent
// Board support for the peridot iOS 27 Legacy display binding.
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/libkern.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <pexpert/pexpert.h>
extern "C" IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
extern "C" OSObject *native_legacy_surface_create(OSObject *,void *,OSDictionary *);
extern "C" IOReturn native_legacy_surface_allocate(OSObject *);
extern "C" uint64_t native_legacy_surface_width(OSObject *),native_legacy_surface_height(OSObject *);
extern "C" uint64_t native_legacy_surface_stride(OSObject *);
extern "C" uint32_t native_legacy_surface_format(OSObject *),native_legacy_surface_planes(OSObject *);
extern "C" OSObject *native_legacy_default_surface_create(OSObject *root,uint32_t width,uint32_t height) {
    if(!root || !width || !height || width>16384 || height>16384)return nullptr;
    const uint64_t stride=(uint64_t(width)*4+127)&~uint64_t(127);
    const uint64_t bytes=(stride*height+4095)&~uint64_t(4095);
    OSDictionary *properties=OSDictionary::withCapacity(6);
    if(!properties)return nullptr;
    const char *keys[]={"IOSurfaceWidth","IOSurfaceHeight","IOSurfaceBytesPerRow",
                        "IOSurfaceBytesPerElement","IOSurfacePixelFormat","IOSurfaceAllocSize"};
    const uint64_t values[]={width,height,stride,4,0x42475241,bytes};
    bool valid=true;
    for(unsigned i=0;i<6 && valid;++i) {
        OSNumber *number=OSNumber::withNumber(values[i],64);
        valid=number && properties->setObject(keys[i],number);
        if(number)number->release();
    }
    OSObject *surface=valid?native_legacy_surface_create(root,nullptr,properties):nullptr;
    properties->release();
    if(!surface){printf("peridot-fb: default surface factory failed\n");return nullptr;}
    IOReturn status=native_legacy_surface_allocate(surface);
    IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);
    valid=status==kIOReturnSuccess && memory && memory->getLength()>=bytes &&
          native_legacy_surface_width(surface)==width && native_legacy_surface_height(surface)==height &&
          native_legacy_surface_stride(surface)==stride && native_legacy_surface_format(surface)==0x42475241 &&
          native_legacy_surface_planes(surface)==0;
    printf("peridot-fb: default surface %p status 0x%x valid %u %ux%u stride %llu bytes %llu\n",
           surface,status,valid,width,height,stride,bytes);
    if(!valid){surface->release();return nullptr;}
    return surface;
}
extern "C" uint64_t native_legacy_surface_allocation(OSObject *surface) {
    IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);return memory?memory->getLength():0;
}
extern "C" {char boot_progress_ext[8][48];}
extern "C" int boot_progress_prepare_scanout(void) {
    static bool handedOff = false;
    if (!handedOff) {
        handedOff = true;
        unsigned hidDiag = 0;
        PE_parse_boot_argn("hid-diag", &hidDiag, sizeof(hidDiag));
        if (!hidDiag) PE_initialize_console(nullptr, kPEDisableScreen);
    }
    return 1;
}
extern "C" void boot_progress_cancel_scanout(void) {}
extern "C" void boot_progress_stage(const char *) {}

// ---- Zero-flicker persistent HID diagnostic HUD (opt-in via boot-arg hid-hud=1) ----
namespace {

static const uint8_t kHudFont8x8[95][8] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // ' ' 0x20
    {0x18,0x3C,0x3C,0x18,0x18,0x00,0x18,0x00}, // '!'
    {0x6C,0x6C,0x24,0x00,0x00,0x00,0x00,0x00}, // '"'
    {0x6C,0x6C,0xFE,0x6C,0xFE,0x6C,0x6C,0x00}, // '#'
    {0x18,0x3E,0x60,0x3C,0x06,0x7C,0x18,0x00}, // '$'
    {0x00,0xC6,0xCC,0x18,0x30,0x66,0xC6,0x00}, // '%'
    {0x38,0x6C,0x38,0x76,0xDC,0xCC,0x76,0x00}, // '&'
    {0x18,0x18,0x30,0x00,0x00,0x00,0x00,0x00}, // apostrophe 0x27
    {0x0C,0x18,0x30,0x30,0x30,0x18,0x0C,0x00}, // '('
    {0x30,0x18,0x0C,0x0C,0x0C,0x18,0x30,0x00}, // ')'
    {0x00,0x66,0x3C,0xFF,0x3C,0x66,0x00,0x00}, // '*'
    {0x00,0x18,0x18,0x7E,0x18,0x18,0x00,0x00}, // '+'
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x30}, // ','
    {0x00,0x00,0x00,0x7E,0x00,0x00,0x00,0x00}, // '-'
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00}, // '.'
    {0x06,0x0C,0x18,0x30,0x60,0xC0,0x80,0x00}, // '/'
    {0x7C,0xC6,0xCE,0xDE,0xF6,0xE6,0x7C,0x00}, // '0'
    {0x18,0x38,0x18,0x18,0x18,0x18,0x7E,0x00}, // '1'
    {0x7C,0xC6,0x06,0x1C,0x30,0x66,0xFE,0x00}, // '2'
    {0x7C,0xC6,0x06,0x3C,0x06,0xC6,0x7C,0x00}, // '3'
    {0x1C,0x3C,0x6C,0xCC,0xFE,0x0C,0x1E,0x00}, // '4'
    {0xFE,0xC0,0xFC,0x06,0x06,0xC6,0x7C,0x00}, // '5'
    {0x38,0x60,0xC0,0xFC,0xC6,0xC6,0x7C,0x00}, // '6'
    {0xFE,0xC6,0x0C,0x18,0x30,0x30,0x30,0x00}, // '7'
    {0x7C,0xC6,0xC6,0x7C,0xC6,0xC6,0x7C,0x00}, // '8'
    {0x7C,0xC6,0xC6,0x7E,0x06,0x0C,0x78,0x00}, // '9'
    {0x00,0x18,0x18,0x00,0x00,0x18,0x18,0x00}, // ':'
    {0x00,0x18,0x18,0x00,0x00,0x18,0x18,0x30}, // ';'
    {0x06,0x0C,0x18,0x30,0x18,0x0C,0x06,0x00}, // '<'
    {0x00,0x00,0x7E,0x00,0x00,0x7E,0x00,0x00}, // '='
    {0x60,0x30,0x18,0x0C,0x18,0x30,0x60,0x00}, // '>'
    {0x7C,0xC6,0x0C,0x18,0x18,0x00,0x18,0x00}, // '?'
    {0x7C,0xC6,0xDE,0xDE,0xDE,0xC0,0x78,0x00}, // '@'
    {0x38,0x6C,0xC6,0xFE,0xC6,0xC6,0xC6,0x00}, // 'A'
    {0xFC,0x66,0x66,0x7C,0x66,0x66,0xFC,0x00}, // 'B'
    {0x3C,0x66,0xC0,0xC0,0xC0,0x66,0x3C,0x00}, // 'C'
    {0xF8,0x6C,0x66,0x66,0x66,0x6C,0xF8,0x00}, // 'D'
    {0xFE,0x62,0x68,0x78,0x68,0x62,0xFE,0x00}, // 'E'
    {0xFE,0x62,0x68,0x78,0x68,0x60,0xF0,0x00}, // 'F'
    {0x3C,0x66,0xC0,0xCE,0xC6,0x66,0x3E,0x00}, // 'G'
    {0xC6,0xC6,0xC6,0xFE,0xC6,0xC6,0xC6,0x00}, // 'H'
    {0x3C,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, // 'I'
    {0x1E,0x0C,0x0C,0x0C,0xCC,0xCC,0x78,0x00}, // 'J'
    {0xE6,0x66,0x6C,0x78,0x6C,0x66,0xE6,0x00}, // 'K'
    {0xF0,0x60,0x60,0x60,0x62,0x66,0xFE,0x00}, // 'L'
    {0xC6,0xEE,0xFE,0xFE,0xD6,0xC6,0xC6,0x00}, // 'M'
    {0xC6,0xE6,0xF6,0xDE,0xCE,0xC6,0xC6,0x00}, // 'N'
    {0x7C,0xC6,0xC6,0xC6,0xC6,0xC6,0x7C,0x00}, // 'O'
    {0xFC,0x66,0x66,0x7C,0x60,0x60,0xF0,0x00}, // 'P'
    {0x7C,0xC6,0xC6,0xC6,0xD6,0x7C,0x0E,0x00}, // 'Q'
    {0xFC,0x66,0x66,0x7C,0x6C,0x66,0xE6,0x00}, // 'R'
    {0x7C,0xC6,0x60,0x38,0x0C,0xC6,0x7C,0x00}, // 'S'
    {0x7E,0x5A,0x18,0x18,0x18,0x18,0x3C,0x00}, // 'T'
    {0xC6,0xC6,0xC6,0xC6,0xC6,0xC6,0x7C,0x00}, // 'U'
    {0xC6,0xC6,0xC6,0xC6,0xC6,0x6C,0x38,0x00}, // 'V'
    {0xC6,0xC6,0xC6,0xD6,0xFE,0xEE,0xC6,0x00}, // 'W'
    {0xC6,0xC6,0x6C,0x38,0x6C,0xC6,0xC6,0x00}, // 'X'
    {0x66,0x66,0x66,0x3C,0x18,0x18,0x3C,0x00}, // 'Y'
    {0xFE,0xC6,0x8C,0x18,0x32,0x66,0xFE,0x00}, // 'Z'
    {0x3C,0x30,0x30,0x30,0x30,0x30,0x3C,0x00}, // '['
    {0xC0,0x60,0x30,0x18,0x0C,0x06,0x02,0x00}, // '\'
    {0x3C,0x0C,0x0C,0x0C,0x0C,0x0C,0x3C,0x00}, // ']'
    {0x10,0x38,0x6C,0xC6,0x00,0x00,0x00,0x00}, // '^'
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF}, // '_'
    {0x30,0x18,0x0C,0x00,0x00,0x00,0x00,0x00}, // '`'
    {0x00,0x00,0x78,0x0C,0x7C,0xCC,0x76,0x00}, // 'a'
    {0xE0,0x60,0x7C,0x66,0x66,0x66,0xDC,0x00}, // 'b'
    {0x00,0x00,0x7C,0xC6,0xC0,0xC6,0x7C,0x00}, // 'c'
    {0x1C,0x0C,0x7C,0xCC,0xCC,0xCC,0x76,0x00}, // 'd'
    {0x00,0x00,0x7C,0xC6,0xFE,0xC0,0x7C,0x00}, // 'e'
    {0x38,0x6C,0x60,0xF8,0x60,0x60,0xF0,0x00}, // 'f'
    {0x00,0x00,0x76,0xCC,0xCC,0x7C,0x0C,0xF8}, // 'g'
    {0xE0,0x60,0x6C,0x76,0x66,0x66,0xE6,0x00}, // 'h'
    {0x18,0x00,0x38,0x18,0x18,0x18,0x3C,0x00}, // 'i'
    {0x06,0x00,0x0E,0x06,0x06,0x66,0x66,0x3C}, // 'j'
    {0xE0,0x60,0x66,0x6C,0x78,0x6C,0xE6,0x00}, // 'k'
    {0x38,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, // 'l'
    {0x00,0x00,0xEC,0xFE,0xD6,0xD6,0xC6,0x00}, // 'm'
    {0x00,0x00,0xDC,0x66,0x66,0x66,0x66,0x00}, // 'n'
    {0x00,0x00,0x7C,0xC6,0xC6,0xC6,0x7C,0x00}, // 'o'
    {0x00,0x00,0xDC,0x66,0x66,0x7C,0x60,0xF0}, // 'p'
    {0x00,0x00,0x76,0xCC,0xCC,0x7C,0x0C,0x1E}, // 'q'
    {0x00,0x00,0xDC,0x76,0x66,0x60,0xF0,0x00}, // 'r'
    {0x00,0x00,0x7C,0xC0,0x7C,0x06,0xFC,0x00}, // 's'
    {0x30,0x30,0xFC,0x30,0x30,0x36,0x1C,0x00}, // 't'
    {0x00,0x00,0xCC,0xCC,0xCC,0xCC,0x76,0x00}, // 'u'
    {0x00,0x00,0xC6,0xC6,0xC6,0x6C,0x38,0x00}, // 'v'
    {0x00,0x00,0xC6,0xD6,0xD6,0xFE,0x6C,0x00}, // 'w'
    {0x00,0x00,0xC6,0x6C,0x38,0x6C,0xC6,0x00}, // 'x'
    {0x00,0x00,0xC6,0xC6,0xC6,0x7E,0x06,0xFC}, // 'y'
    {0x00,0x00,0xFE,0x8C,0x18,0x32,0xFE,0x00}, // 'z'
    {0x0E,0x18,0x18,0x70,0x18,0x18,0x0E,0x00}, // '{'
    {0x18,0x18,0x18,0x00,0x18,0x18,0x18,0x00}, // '|'
    {0x70,0x18,0x18,0x0E,0x18,0x18,0x70,0x00}, // '}'
    {0x76,0xDC,0x00,0x00,0x00,0x00,0x00,0x00}, // '~'
};

static volatile uintptr_t gHudFbAddr = 0;
static volatile uint64_t  gHudFbBytes = 0;
static volatile uint32_t  gHudFbW = 0, gHudFbH = 0, gHudFbRowBytes = 0;
static volatile int       gHudEnabled = -1;
static volatile uint32_t  gHudPaintLock = 0;

static constexpr unsigned kHudLines = 16;
static constexpr unsigned kHudCols  = 74;
static char     gHudText[kHudLines][kHudCols + 1];
static uint32_t gHudColor[kHudLines];
static unsigned gHudActiveLines = kHudLines;
static bool gHudIsGpuMode = false;

static bool hudIsEnabled() {
    int e = gHudEnabled;
    if (e < 0) {
        unsigned hv = 0, gv = 0;
        PE_parse_boot_argn("hid-hud", &hv, sizeof(hv));
        PE_parse_boot_argn("gpu-hud", &gv, sizeof(gv));
        e = (hv == 1 || gv == 1) ? 1 : 0;
        gHudIsGpuMode = (gv == 1 && hv != 1);
        gHudActiveLines = kHudLines;
        gHudEnabled = e;
    }
    return e == 1;
}

extern "C" {
int hud_snprintf_live(char *, size_t, const char *, ...) __asm("_snprintf");
extern volatile int native_gpu_addon_stage __attribute__((weak_import));
extern volatile int native_gpu_addon_status __attribute__((weak_import));
extern volatile int native_gpu_addon_files __attribute__((weak_import));
extern volatile int native_gpu_addon_written __attribute__((weak_import));
extern volatile int native_gpu_addon_same __attribute__((weak_import));
extern volatile int native_gpu_addon_failed __attribute__((weak_import));
extern volatile int native_gpu_addon_error __attribute__((weak_import));
extern volatile uint32_t native_adreno_mount_fail[4] __attribute__((weak_import));
struct HudMetalDiag {
    uint32_t opens, busy, bad, closes, reports, property_reads, foreign_opens, foreign_type, name_reads, calls, last_selector, last_status, ext_entries, ext_selector, ext_status, ext_in, ext_out, tunnel_calls, probes, sel_bits[8], mb_maps, mb_calls, marks_total, marks[16], chk_macf, chk_res, chk_type, type_pass_lo, type_pass_hi, attach_status, inflight, inflight_since_calls, forced_unmaps;
    char opener[3][17];
    char reader[3][17];
    char name_reader[17];
    char starter[3][17];
    char report[64];
    char report2[64];
    uint32_t grants;
};
extern struct HudMetalDiag native_adreno_metal_diag __attribute__((weak_import));
struct HudOpenRecord { char name[20]; uint32_t type, macf, res, attach, foreign; };
extern struct HudOpenRecord native_adreno_open_log[8] __attribute__((weak_import));
extern volatile uint32_t native_adreno_open_log_count __attribute__((weak_import));
struct HudClientText { char name[20]; char text[64]; };
extern struct HudClientText native_adreno_client_text[4] __attribute__((weak_import));
struct HudAskerRecord { char name[20]; uint32_t reads; };
extern struct HudAskerRecord native_adreno_metal_askers[12] __attribute__((weak_import));
}

static void hudSetLineInternal(unsigned idx, uint32_t color, const char *text) {
    if (idx >= kHudLines || !text) return;
    char tmp[kHudCols + 1];
    unsigned i = 0;
    while (i < kHudCols && text[i]) {
        char c = text[i];
        tmp[i++] = (c >= 0x20 && c <= 0x7E) ? c : ' ';
    }
    while (i < kHudCols) tmp[i++] = ' ';
    tmp[kHudCols] = 0;
    memcpy(gHudText[idx], tmp, kHudCols + 1);
    gHudColor[idx] = color ? color : 0xFFFFFFFFu;
}

static void gpuHudRefreshLive() {
    if (!gHudIsGpuMode) return;
    char b[96];
    // L10: Addon unpack & union mount status
    int stg = &native_gpu_addon_stage ? native_gpu_addon_stage : -9;
    int st  = &native_gpu_addon_status ? native_gpu_addon_status : -9;
    int nf  = &native_gpu_addon_files ? native_gpu_addon_files : -9;
    int wr  = &native_gpu_addon_written ? native_gpu_addon_written : -9;
    int sm  = &native_gpu_addon_same ? native_gpu_addon_same : -9;
    int fl  = &native_gpu_addon_failed ? native_gpu_addon_failed : -9;
    int er  = &native_gpu_addon_error ? native_gpu_addon_error : -9;
    hud_snprintf_live(b, sizeof(b), "ADDON: stg=%d st=%d f=%d wr=%d sm=%d fl=%d er=%d", stg, st, nf, wr, sm, fl, er);
    hudSetLineInternal(10, (stg == 5 && st == 0 && fl == 0) ? 0xFF40FF60u : 0xFFFF5040u, b);

    if (&native_adreno_metal_diag) {
        const HudMetalDiag &d = native_adreno_metal_diag;
        // L11: AGXAccelerator property reads & IOServiceOpen counters
        hud_snprintf_live(b, sizeof(b), "AGX: prd=%u nrd=%u(%.12s) op=%u gr=%u by=%u bd=%u fo=%u",
                          d.property_reads, d.name_reads, d.name_reader[0] ? d.name_reader : "-",
                          d.opens, d.grants, d.busy, d.bad, d.foreign_opens);
        hudSetLineInternal(11, d.opens ? 0xFF40FF60u : (d.name_reads ? 0xFFFFE040u : 0xFFFF5040u), b);

        // L12: Calls, sandbox gates, mount_fail & starters
        uint32_t mf0 = &native_adreno_mount_fail ? native_adreno_mount_fail[0] : 0;
        uint32_t mf1 = &native_adreno_mount_fail ? native_adreno_mount_fail[1] : 0;
        hud_snprintf_live(b, sizeof(b), "CLI: cl=%u sel=%u lst=%x inf=%u mcf=%x res=%x mf=%u/%x",
                          d.calls, d.last_selector, d.last_status, d.inflight, d.chk_macf, d.chk_res,
                          mf0, mf1);
        hudSetLineInternal(12, d.calls ? 0xFF40FF60u : 0xFFFFE040u, b);

        // L13: Last 8 marks from NativeAdrenoMetal plugin (0x6800..0x6803 / 0x68f1 / 0x68f2)
        unsigned mt = d.marks_total;
        unsigned start = (mt > 8u) ? (mt - 8u) : 0u;
        uint32_t m[8] = {};
        for (unsigned k = 0; k < 8u && (start + k) < mt; ++k) m[k] = d.marks[(start + k) & 15u];
        hud_snprintf_live(b, sizeof(b), "MK(%u): %04x %04x %04x %04x %04x %04x %04x %04x",
                          mt, m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7]);
        hudSetLineInternal(13, mt ? 0xFF00D8FFu : 0xFF9098A8u, b);

        // L14: report or latest open_log entry
        if (d.report[0]) {
            hud_snprintf_live(b, sizeof(b), "R1: %.66s", d.report);
            hudSetLineInternal(14, 0xFFFFFFFFu, b);
        } else if (&native_adreno_open_log && &native_adreno_open_log_count && native_adreno_open_log_count > 0) {
            const HudOpenRecord &ol = native_adreno_open_log[(native_adreno_open_log_count - 1u) & 7u];
            hud_snprintf_live(b, sizeof(b), "OPEN(%u): %.14s typ=0x%x mcf=%x res=%x att=%x frg=%u",
                              native_adreno_open_log_count, ol.name[0] ? ol.name : "-",
                              ol.type, ol.macf, ol.res, ol.attach, ol.foreign);
            hudSetLineInternal(14, 0xFFFFE040u, b);
        } else {
            hudSetLineInternal(14, 0xFF9098A8u, "R1: [no report / no IOServiceOpen yet]");
        }

        // L15: report2 or client_text[0] or askers list
        if (d.report2[0]) {
            hud_snprintf_live(b, sizeof(b), "R2: %.66s", d.report2);
            hudSetLineInternal(15, 0xFF40FF60u, b);
        } else if (&native_adreno_client_text && native_adreno_client_text[0].name[0]) {
            hud_snprintf_live(b, sizeof(b), "CT: %.14s: %.50s", native_adreno_client_text[0].name, native_adreno_client_text[0].text);
            hudSetLineInternal(15, 0xFFFF8040u, b);
        } else if (&native_adreno_metal_askers && native_adreno_metal_askers[0].name[0]) {
            hud_snprintf_live(b, sizeof(b), "ASK: %.14s(%u) %.14s(%u) %.14s(%u)",
                              native_adreno_metal_askers[0].name, native_adreno_metal_askers[0].reads,
                              native_adreno_metal_askers[1].name[0] ? native_adreno_metal_askers[1].name : "-", native_adreno_metal_askers[1].reads,
                              native_adreno_metal_askers[2].name[0] ? native_adreno_metal_askers[2].name : "-", native_adreno_metal_askers[2].reads);
            hudSetLineInternal(15, 0xFFFFE040u, b);
        } else {
            hudSetLineInternal(15, 0xFF9098A8u, "R2: [no MetalPluginName askers yet]");
        }
    }
}

static inline void hudFillRect(volatile uint8_t *base, uint32_t rowBytes, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t color) {
    uint64_t pair = (uint64_t(color) << 32) | uint64_t(color);
    for (uint32_t dy = 0; dy < h; ++dy) {
        volatile uint32_t *row = reinterpret_cast<volatile uint32_t *>(base + uint64_t(y + dy) * rowBytes) + x;
        uint32_t dx = 0;
        if ((((uintptr_t)row) & 7u) == 0) {
            volatile uint64_t *row64 = reinterpret_cast<volatile uint64_t *>(row);
            for (; dx + 2 <= w; dx += 2) row64[dx >> 1] = pair;
        }
        for (; dx < w; ++dx) row[dx] = color;
    }
}
} // namespace

extern "C" int boot_progress_pulse_anchor(uintptr_t vaddr, uint64_t bytes, unsigned width, unsigned height, unsigned rowBytes) {
    if (!vaddr || !bytes || !width || !height || rowBytes < width * 4) return 0;
    gHudFbW = width;
    gHudFbH = height;
    gHudFbRowBytes = rowBytes;
    gHudFbBytes = bytes;
    __asm__ volatile("dmb ish" ::: "memory");
    gHudFbAddr = vaddr;
    return 1; // LegacyDisplayProbe retains diagnosticAnchorMapping while boot is alive
}

extern "C" void native_hid_hud_set_line(unsigned idx, const char *text, uint32_t bgraColor) {
    if (idx >= kHudLines || !text) return;
    char tmp[kHudCols + 1];
    unsigned i = 0;
    while (i < kHudCols && text[i]) {
        char c = text[i];
        tmp[i++] = (c >= 0x20 && c <= 0x7E) ? c : ' ';
    }
    while (i < kHudCols) tmp[i++] = ' ';
    tmp[kHudCols] = 0;
    memcpy(gHudText[idx], tmp, kHudCols + 1);
    gHudColor[idx] = bgraColor ? bgraColor : 0xFFFFFFFFu;
}

extern "C" void native_hid_hud_paint(int mustDraw) {
    if (!hudIsEnabled()) return;
    gpuHudRefreshLive();
    uintptr_t addr = gHudFbAddr;
    uint32_t w = gHudFbW, h = gHudFbH, rb = gHudFbRowBytes;
    uint64_t bytes = gHudFbBytes;
    if (!addr || w < 400 || h < 700 || rb < w * 4) return;
    if (mustDraw) {
        unsigned spins = 0;
        while (__atomic_exchange_n(&gHudPaintLock, 1u, __ATOMIC_ACQUIRE) != 0) {
            __asm__ volatile("yield" ::: "memory");
            if (++spins > 5000000u) return;
        }
    } else {
        if (__atomic_exchange_n(&gHudPaintLock, 1u, __ATOMIC_ACQUIRE) != 0) return;
    }

    volatile uint8_t *base = reinterpret_cast<volatile uint8_t *>(addr);
    // Layout: 16 lines x 32px line height = 512px + 24px top/bottom border = 536px total
    // Placed in lower-middle safe area (above Home Indicator)
    const uint32_t scaleX = 2; // 16px per char -> 74 chars = 1184px inside 1220px screen
    const uint32_t scaleY = 3; // 24px glyph height + 8px vertical gap = 32px per line
    const uint32_t lineH  = 32;
    const uint32_t padX   = 18;
    const uint32_t padY   = 12;
    const unsigned activeLines = (gHudActiveLines >= 1u && gHudActiveLines <= kHudLines) ? gHudActiveLines : kHudLines;
    const uint32_t boxW   = (kHudCols * 8 * scaleX + padX * 2 <= w) ? (kHudCols * 8 * scaleX + padX * 2) : w;
    const uint32_t boxH   = activeLines * lineH + padY * 2;
    const uint32_t boxX   = (w > boxW) ? ((w - boxW) / 2) & ~1u : 0;
    const uint32_t boxY   = (h > boxH + 180) ? (h - boxH - 180) : ((h > boxH) ? (h - boxH) : 0);

    if (uint64_t(boxY + boxH) * rb <= bytes) {
        const uint32_t bg = 0xFF080A10u;       // deep near-black
        const uint32_t border = 0xFF00D8FFu;   // cyan border
        hudFillRect(base, rb, boxX, boxY, boxW, 3, border);
        hudFillRect(base, rb, boxX, boxY + 3, boxW, padY - 3, bg);
        hudFillRect(base, rb, boxX, boxY + boxH - padY, boxW, padY - 3, bg);
        hudFillRect(base, rb, boxX, boxY + boxH - 3, boxW, 3, border);
        hudFillRect(base, rb, boxX, boxY + padY, 3, boxH - padY * 2, border);
        hudFillRect(base, rb, boxX + 3, boxY + padY, padX - 3, boxH - padY * 2, bg);
        hudFillRect(base, rb, boxX + boxW - padX, boxY + padY, padX - 3, boxH - padY * 2, bg);
        hudFillRect(base, rb, boxX + boxW - 3, boxY + padY, 3, boxH - padY * 2, border);

        const uint32_t textX = (boxX + padX) & ~1u;
        const uint32_t textW = kHudCols * 8 * scaleX;
        const bool aligned64 = (((addr | rb | (textX * 4)) & 7u) == 0);
        for (unsigned li = 0; li < activeLines; ++li) {
            const uint32_t y0 = boxY + padY + li * lineH;
            const uint32_t fg = gHudColor[li] ? gHudColor[li] : 0xFFFFFFFFu;
            const char *line = gHudText[li];
            const uint64_t fgPair = (uint64_t(fg) << 32) | uint64_t(fg);
            const uint64_t bgPair = (uint64_t(bg) << 32) | uint64_t(bg);
            // Direct per-pixel fg/bg draw for every scanline (zero clear-before-draw flicker!)
            for (unsigned gy = 0; gy < 8; ++gy) {
                for (unsigned sy = 0; sy < scaleY; ++sy) {
                    volatile uint8_t *rowPtr = base + uint64_t(y0 + gy * scaleY + sy) * rb + uint64_t(textX) * 4;
                    if (aligned64) {
                        volatile uint64_t *dst64 = reinterpret_cast<volatile uint64_t *>(rowPtr);
                        for (unsigned ci = 0; ci < kHudCols; ++ci) {
                            uint8_t ch = static_cast<uint8_t>(line[ci]);
                            uint8_t bits = (ch >= 0x20 && ch <= 0x7E) ? kHudFont8x8[ch - 0x20][gy] : 0;
                            dst64[0] = (bits & 0x80u) ? fgPair : bgPair;
                            dst64[1] = (bits & 0x40u) ? fgPair : bgPair;
                            dst64[2] = (bits & 0x20u) ? fgPair : bgPair;
                            dst64[3] = (bits & 0x10u) ? fgPair : bgPair;
                            dst64[4] = (bits & 0x08u) ? fgPair : bgPair;
                            dst64[5] = (bits & 0x04u) ? fgPair : bgPair;
                            dst64[6] = (bits & 0x02u) ? fgPair : bgPair;
                            dst64[7] = (bits & 0x01u) ? fgPair : bgPair;
                            dst64 += 8;
                        }
                    } else {
                        volatile uint32_t *dst32 = reinterpret_cast<volatile uint32_t *>(rowPtr);
                        for (unsigned ci = 0; ci < kHudCols; ++ci) {
                            uint8_t ch = static_cast<uint8_t>(line[ci]);
                            uint8_t bits = (ch >= 0x20 && ch <= 0x7E) ? kHudFont8x8[ch - 0x20][gy] : 0;
                            for (unsigned b = 0; b < 8; ++b) {
                                uint32_t px = (bits & (0x80u >> b)) ? fg : bg;
                                dst32[0] = px; dst32[1] = px;
                                dst32 += 2;
                            }
                        }
                    }
                }
            }
            hudFillRect(base, rb, textX, y0 + 8 * scaleY, textW, lineH - 8 * scaleY, bg);
        }
        __asm__ volatile("dsb sy" ::: "memory");
    }
    __atomic_store_n(&gHudPaintLock, 0u, __ATOMIC_RELEASE);
}

extern "C" __attribute__((weak)) bool native_adreno_fences(uint32_t *,uint32_t *) {return false;}
extern "C" __attribute__((weak)) uint32_t native_ufs_dpu_map(unsigned,const uint64_t *,unsigned) {return 0;}
extern "C" __attribute__((weak)) volatile uint32_t native_ufs_dpu_state = 0;
