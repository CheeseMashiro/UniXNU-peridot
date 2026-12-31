// Peridot Phase 3C-15 Build #8: early VTIsHardwareDecodeSupported hook for com.apple.WebKit.GPU.
// Loaded via LC_LOAD_DYLIB before GPUConnectionToWebProcess queries VP9 hardware decode support,
// eliminating the ~24 ms race with lazy-loaded NativeAdrenoMetal.bundle.
// Pure C, links ONLY /usr/lib/libSystem.B.dylib.

#include <dlfcn.h>
#include <libkern/OSCacheControl.h>
#include <mach/mach.h>
#include <mach/vm_map.h>
#include <os/log.h>
#include <ptrauth.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

__asm__(
    ".section __TEXT,__text,regular,pure_instructions\n"
    ".p2align 14\n"
    "_peridot_vfix_early_tramp_pool:\n"
    ".rept 4096\n"
    "nop\n"
    ".endr\n"
    ".p2align 14\n"
);
extern uint32_t peridot_vfix_early_tramp_pool[4096];

typedef unsigned char (*fn_VTIsHwDecodeSupported)(uint32_t codecType);
typedef void (*fn_VTRegisterSuppDec)(uint32_t codecType);
typedef unsigned char (*fn_VTIsVp9Enabled)(void);
typedef const void *(*fn_VTCopyAv1Caps)(void);

static os_log_t g_log = NULL;
static fn_VTIsHwDecodeSupported g_origVTIsHwDecodeSupported = NULL;
static fn_VTCopyAv1Caps g_origVTCopyAv1Caps = NULL;
static _Atomic uint32_t g_hwSupLogCnt = 0;
static _Atomic uint32_t g_av1CapsLogCnt = 0;
static _Atomic uint32_t g_earlyHwSupActive = 0;
static _Atomic uint32_t g_earlyAv1CapsActive = 0;

static bool isInsnSafeToRelocate(uint32_t ins) {
    if (((ins >> 24) & 0x1Fu) == 0x10u) return false;
    if ((ins & 0x7C000000u) == 0x14000000u) return false;
    if ((ins & 0xFF000010u) == 0x54000000u) return false;
    if ((ins & 0x7E000000u) == 0x34000000u) return false;
    if ((ins & 0x7E000000u) == 0x36000000u) return false;
    if ((ins & 0x3B000000u) == 0x18000000u) return false;
    if ((ins & 0xFE000000u) == 0xD6000000u) return false;
    return true;
}

static uint32_t g_nextTrampSlot = 0;
static const uint32_t kTrampSlotWords = 20u;
static const uint32_t kTrampMaxSlots = 64u;

static bool installInlineHookRaw(void *origSym, void *replFn, void **outTrampFn) {
    if (!origSym || !replFn || !outTrampFn || g_nextTrampSlot >= kTrampMaxSlots) return false;
    uint32_t *orig = (uint32_t *)ptrauth_strip(origSym, ptrauth_key_asia);
    void *replStripped = ptrauth_strip(replFn, ptrauth_key_asia);

    uint32_t saved[4];
    bool pcrel[4];
    uint64_t resumeAddr = (uint64_t)(uintptr_t)orig + 16ull;
    for (int i = 0; i < 4; ++i) {
        saved[i] = orig[i];
        pcrel[i] = ((saved[i] & 0x1F000000u) == 0x10000000u); // ADR / ADRP
        const bool tailB = (i == 3 && (saved[i] & 0xFC000000u) == 0x14000000u);
        if (!pcrel[i] && !tailB && !isInsnSafeToRelocate(saved[i])) return false;
    }

    uint32_t buf[20];
    uint32_t w = 0;
    for (int i = 0; i < 4; ++i) {
        const uint32_t ins = saved[i];
        if (i == 3 && (ins & 0xFC000000u) == 0x14000000u) {
            const uint32_t imm26 = ins & 0x03FFFFFFu;
            const int64_t simm26 = (imm26 & (1u << 25)) ? ((int64_t)imm26 - (1LL << 26)) : (int64_t)imm26;
            resumeAddr = (uint64_t)(uintptr_t)orig + 12ull + (uint64_t)(simm26 * 4LL);
            buf[w++] = 0xD503201Fu;
            continue;
        }
        if (!pcrel[i]) {
            buf[w++] = ins;
            continue;
        }
        const uint32_t rd = ins & 0x1Fu;
        if (rd == 31u) {
            buf[w++] = 0xD503201Fu;
            continue;
        }
        const uint32_t imm21 = (((ins >> 5) & 0x7FFFFu) << 2) | ((ins >> 29) & 3u);
        const int64_t simm = (imm21 & (1u << 20)) ? ((int64_t)imm21 - (1LL << 21)) : (int64_t)imm21;
        const uint64_t origPc = (uint64_t)(uintptr_t)orig + (uint64_t)i * 4ull;
        const uint64_t target = ((ins & 0x80000000u) != 0u)
            ? ((origPc & ~0xFFFULL) + (uint64_t)(simm * 4096LL))
            : (origPc + (uint64_t)simm);
        buf[w++] = 0xD2800000u | ((uint32_t)(target & 0xFFFFu) << 5) | rd;
        buf[w++] = 0xF2A00000u | ((uint32_t)((target >> 16) & 0xFFFFu) << 5) | rd;
        buf[w++] = 0xF2C00000u | ((uint32_t)((target >> 32) & 0xFFFFu) << 5) | rd;
    }
    if (w & 1u) buf[w++] = 0xD503201Fu;
    buf[w++] = 0x58000050u; // ldr x16, [pc, #8]
    buf[w++] = 0xD61F0200u; // br x16
    memcpy(&buf[w], &resumeAddr, sizeof(resumeAddr));
    w += 2u;

    uint32_t *tramp = &peridot_vfix_early_tramp_pool[g_nextTrampSlot * kTrampSlotWords];
    vm_address_t trampPage = ((vm_address_t)(uintptr_t)tramp) & ~((vm_address_t)vm_page_size - 1u);
    if (vm_protect(mach_task_self(), trampPage, vm_page_size, FALSE,
                   VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY) != KERN_SUCCESS) {
        return false;
    }
    memcpy(tramp, buf, (size_t)w * 4u);
    sys_icache_invalidate(tramp, (size_t)w * 4u);
    if (vm_protect(mach_task_self(), trampPage, vm_page_size, FALSE,
                   VM_PROT_READ | VM_PROT_EXECUTE) != KERN_SUCCESS) {
        return false;
    }

    *outTrampFn = ptrauth_sign_unauthenticated(tramp, ptrauth_key_asia, 0);

    vm_address_t pageStart = ((vm_address_t)(uintptr_t)orig) & ~((vm_address_t)vm_page_size - 1u);
    vm_address_t pageEnd = (((vm_address_t)(uintptr_t)orig + 16u + vm_page_size - 1u)) & ~((vm_address_t)vm_page_size - 1u);
    vm_size_t patchLen = pageEnd - pageStart;
    if (vm_protect(mach_task_self(), pageStart, patchLen, FALSE,
                   VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY) != KERN_SUCCESS) {
        *outTrampFn = NULL;
        return false;
    }
    orig[0] = 0x58000050u;
    orig[1] = 0xD61F0200u;
    uint64_t dstAddr = (uint64_t)(uintptr_t)replStripped;
    memcpy(&orig[2], &dstAddr, sizeof(dstAddr));
    sys_icache_invalidate(orig, 16);
    (void)vm_protect(mach_task_self(), pageStart, patchLen, FALSE, VM_PROT_READ | VM_PROT_EXECUTE);

    g_nextTrampSlot++;
    return true;
}

static void earlyLog(const char *msg) {
    if (g_log && msg) {
        os_log_with_type(g_log, OS_LOG_TYPE_DEFAULT, "%{public}s", msg);
    }
}

static unsigned char hook_early_VTIsHardwareDecodeSupported(uint32_t codecType) {
    unsigned char res = 0;
    if (codecType == 0x61766331u || codecType == 0x68766331u ||
        codecType == 0x68657631u || codecType == 0x76703039u ||
        codecType == 0x61763031u) {
        res = 1;
    } else if (g_origVTIsHwDecodeSupported) {
        res = g_origVTIsHwDecodeSupported(codecType);
    }
    if (atomic_fetch_add_explicit(&g_hwSupLogCnt, 1u, memory_order_relaxed) < 16u) {
        const char *pn = getprogname();
        char b[128];
        snprintf(b, sizeof(b), "F393_EARLY_HW_SUP proc=%s codec=0x%x -> %u",
                 pn ? pn : "?", codecType, (unsigned)res);
        earlyLog(b);
    }
    return res;
}

static const void *resolveEarlyVtKey(void *vtH,
                                     const void *(*fnCreateStr)(const void *, const char *, uint32_t),
                                     const char *sym1,
                                     const char *sym2,
                                     const char *fallback,
                                     bool *outNeedRelease) {
    *outNeedRelease = false;
    if (vtH) {
        if (sym1) {
            const void **p = (const void **)dlsym(vtH, sym1);
            if (p && *p) return *p;
        }
        if (sym2) {
            const void **p = (const void **)dlsym(vtH, sym2);
            if (p && *p) return *p;
        }
    }
    if (fnCreateStr && fallback) {
        const void *s = fnCreateStr(NULL, fallback, 0x08000100u); // kCFStringEncodingUTF8
        if (s) {
            *outNeedRelease = true;
            return s;
        }
    }
    return NULL;
}

static const void *hook_early_VTCopyAv1Caps(void) {
    const void *orig = g_origVTCopyAv1Caps ? g_origVTCopyAv1Caps() : NULL;
    void *cfH = dlopen("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation", RTLD_LAZY);
    void *vtH = dlopen("/System/Library/Frameworks/VideoToolbox.framework/VideoToolbox", RTLD_LAZY);
    if (!cfH) return orig;

    typedef void *(*fn_CFDictCreateMut)(const void *, long, const void *, const void *);
    typedef void (*fn_CFDictSetVal)(void *, const void *, const void *);
    typedef void *(*fn_CFArrayCreateMut)(const void *, long, const void *);
    typedef void (*fn_CFArrayAppend)(void *, const void *);
    typedef const void *(*fn_CFNumCreate)(const void *, long, const void *);
    typedef const void *(*fn_CFStrCreate)(const void *, const char *, uint32_t);
    typedef void (*fn_CFRelease)(const void *);

    fn_CFDictCreateMut fnDictNew = (fn_CFDictCreateMut)dlsym(cfH, "CFDictionaryCreateMutable");
    fn_CFDictSetVal fnDictSet = (fn_CFDictSetVal)dlsym(cfH, "CFDictionarySetValue");
    fn_CFArrayCreateMut fnArrNew = (fn_CFArrayCreateMut)dlsym(cfH, "CFArrayCreateMutable");
    fn_CFArrayAppend fnArrApp = (fn_CFArrayAppend)dlsym(cfH, "CFArrayAppendValue");
    fn_CFNumCreate fnNumNew = (fn_CFNumCreate)dlsym(cfH, "CFNumberCreate");
    fn_CFStrCreate fnStrNew = (fn_CFStrCreate)dlsym(cfH, "CFStringCreateWithCString");
    fn_CFRelease fnRel = (fn_CFRelease)dlsym(cfH, "CFRelease");
    const void *kKeyCb = dlsym(cfH, "kCFTypeDictionaryKeyCallBacks");
    const void *kValCb = dlsym(cfH, "kCFTypeDictionaryValueCallBacks");
    const void *kArrCb = dlsym(cfH, "kCFTypeArrayCallBacks");
    const void **pTrue = (const void **)dlsym(cfH, "kCFBooleanTrue");
    const void *cfTrue = (pTrue && *pTrue) ? *pTrue : NULL;

    if (!fnDictNew || !fnDictSet || !fnArrNew || !fnArrApp || !fnNumNew || !fnStrNew ||
        !fnRel || !kKeyCb || !kValCb || !kArrCb || !cfTrue) {
        return orig;
    }

    bool rel[6] = {false, false, false, false, false, false};
    const void *kSupProfs = resolveEarlyVtKey(vtH, fnStrNew,
        "kVTDecoderCodecCapability_SupportedProfiles",
        "kVTHEVCDecoderCapability_SupportedProfiles",
        "VTSupportedProfiles", &rel[0]);
    const void *kPerProf = resolveEarlyVtKey(vtH, fnStrNew,
        "kVTDecoderCodecCapability_PerProfileSupport",
        "kVTHEVCDecoderCapability_PerProfileSupport",
        "VTPerProfileSupport", &rel[1]);
    const void *kIsHw = resolveEarlyVtKey(vtH, fnStrNew,
        "kVTDecoderProfileCapability_IsHardwareAccelerated",
        "kVTHEVCDecoderProfileCapability_IsHardwareAccelerated",
        "VTIsHardwareAccelerated", &rel[2]);
    const void *kMaxDec = resolveEarlyVtKey(vtH, fnStrNew,
        "kVTDecoderProfileCapability_MaxDecodeLevel",
        "kVTHEVCDecoderProfileCapability_MaxDecodeLevel",
        "VTMaxDecodeLevel", &rel[3]);
    const void *kMaxPlay = resolveEarlyVtKey(vtH, fnStrNew,
        "kVTDecoderProfileCapability_MaxPlaybackLevel",
        "kVTHEVCDecoderProfileCapability_MaxPlaybackLevel",
        "VTMaxPlaybackLevel", &rel[4]);
    const void *kMaxHdr = resolveEarlyVtKey(vtH, fnStrNew,
        "kVTDecoderProfileCapability_MaxHDRPlaybackLevel",
        "kVTHEVCDecoderProfileCapability_MaxHDRPlaybackLevel",
        "VTMaxHDRPlaybackLevel", &rel[5]);

    const void *result = orig;
    if (kSupProfs && kPerProf && kIsHw && kMaxDec && kMaxPlay && kMaxHdr) {
        void *out = fnDictNew(NULL, 0, kKeyCb, kValCb);
        void *profs = fnArrNew(NULL, 0, kArrCb);
        void *per = fnDictNew(NULL, 0, kKeyCb, kValCb);
        void *ent = fnDictNew(NULL, 0, kKeyCb, kValCb);
        int32_t prof0 = 0;
        int32_t lvl15 = 15;
        const void *cf0 = fnNumNew(NULL, 3, &prof0); // kCFNumberSInt32Type = 3
        const void *cf15 = fnNumNew(NULL, 3, &lvl15);
        const void *k0 = fnStrNew(NULL, "0", 0x08000100u);

        if (out && profs && per && ent && cf0 && cf15 && k0) {
            fnArrApp(profs, cf0);
            fnDictSet(out, kSupProfs, profs);

            fnDictSet(ent, kIsHw, cfTrue);
            fnDictSet(ent, kMaxDec, cf15);
            fnDictSet(ent, kMaxPlay, cf15);
            fnDictSet(ent, kMaxHdr, cf15);
            fnDictSet(per, k0, ent);
            fnDictSet(out, kPerProf, per);

            if (orig) fnRel(orig);
            result = out;
            out = NULL;

            if (atomic_fetch_add_explicit(&g_av1CapsLogCnt, 1u, memory_order_relaxed) < 6u) {
                const char *pn = getprogname();
                char b[128];
                snprintf(b, sizeof(b), "F393_EARLY_AV1_CAPS proc=%s -> hw=1 (orig=%d)",
                         pn ? pn : "?", orig ? 1 : 0);
                earlyLog(b);
            }
        }
        if (k0) fnRel(k0);
        if (cf15) fnRel(cf15);
        if (cf0) fnRel(cf0);
        if (ent) fnRel(ent);
        if (per) fnRel(per);
        if (profs) fnRel(profs);
        if (out) fnRel(out);
    }

    const void *keys[6] = {kSupProfs, kPerProf, kIsHw, kMaxDec, kMaxPlay, kMaxHdr};
    for (int i = 0; i < 6; ++i) {
        if (rel[i] && keys[i]) fnRel(keys[i]);
    }
    return result;
}

__attribute__((visibility("default")))
uint32_t peridot_vfix_early_hwsup_active(void) {
    return atomic_load_explicit(&g_earlyHwSupActive, memory_order_relaxed);
}

__attribute__((visibility("default")))
uint32_t peridot_vfix_early_av1caps_active(void) {
    return atomic_load_explicit(&g_earlyAv1CapsActive, memory_order_relaxed);
}

__attribute__((constructor, used))
static void peridot_vfix_early_init(void) {
    const char *prog = getprogname();
    if (!prog || strstr(prog, "WebKit.GPU") == NULL) return;

    g_log = os_log_create("com.peridot.videofix", "early");

    void *vtH = dlopen("/System/Library/Frameworks/VideoToolbox.framework/VideoToolbox", RTLD_LAZY);
    if (!vtH) {
        earlyLog("F393_EARLY_INIT vt_dlopen_failed");
        return;
    }

    fn_VTRegisterSuppDec fnRegSupp = (fn_VTRegisterSuppDec)dlsym(vtH, "VTRegisterSupplementalVideoDecoderIfAvailable");
    if (fnRegSupp) {
        fnRegSupp(0x76703039u);
        fnRegSupp(0x61763031u);
    }

    fn_VTIsVp9Enabled fnVp9En = (fn_VTIsVp9Enabled)dlsym(vtH, "VTIsVP9DecodeEnabledForCurrentProcess");
    unsigned vp9en = (fnVp9En && fnVp9En()) ? 1u : 0u;

    void *symHwSup = dlsym(vtH, "VTIsHardwareDecodeSupported");
    void *tramp = NULL;
    bool ok = false;
    if (symHwSup && installInlineHookRaw(symHwSup, (void *)hook_early_VTIsHardwareDecodeSupported, &tramp)) {
        g_origVTIsHwDecodeSupported = (fn_VTIsHwDecodeSupported)tramp;
        atomic_store_explicit(&g_earlyHwSupActive, 1u, memory_order_relaxed);
        ok = true;
    }

    void *symAv1Caps = dlsym(vtH, "VTCopyAV1DecoderCapabilitiesDictionary");
    void *trampAv1Caps = NULL;
    bool okAv1Caps = false;
    if (symAv1Caps && installInlineHookRaw(symAv1Caps, (void *)hook_early_VTCopyAv1Caps, &trampAv1Caps)) {
        g_origVTCopyAv1Caps = (fn_VTCopyAv1Caps)trampAv1Caps;
        atomic_store_explicit(&g_earlyAv1CapsActive, 1u, memory_order_relaxed);
        okAv1Caps = true;
    }

    char msg[160];
    snprintf(msg, sizeof(msg), "F393_EARLY_INIT proc=%s ok=%u vp9en=%u av1caps=%u",
             prog, ok ? 1u : 0u, vp9en, okAv1Caps ? 1u : 0u);
    earlyLog(msg);
}
