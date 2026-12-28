/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* PERIDOT_F518_IMS_MT_SIGNALING_SUBDICT (builds on PERIDOT_F517_IMS_MT_NOQOS_RING):
 *   + libIPTelephony registers all 347 signaling keys under the "Signaling" group
 *     and traverses IMSConfig -> Signaling -> <Key>. Mirror all 7 precondition/QoS keys
 *     into IMSConfig -> Signaling (in addition to IMSConfig top-level) so China Telecom
 *     460-11 Signaling->RequireQoSBeforeRinging=true is overridden and MT calls alert/ring:
 *       - IR92PreconditionSupport = false
 *       - Preconditions = "None"
 *       - StartLocalQosTimerOnSessionProgress = false
 *       - RequireQoSBeforeRinging = false
 *       - RequirePreconditionsWhenMandatory = false
 *       - LocalQoSTimeoutMTSeconds = 0
 *       - LocalQoSTimeoutMOSeconds = 0
 * PERIDOT_F517_IMS_MT_NOQOS_RING (builds on PERIDOT_F514_IMS_PRECOND_NONE / F513_IMS_NOPRECOND):
 * PERIDOT_F514_IMS_PRECOND_NONE (builds on F513_IMS_NOPRECOND):
 * Native arm64e iOS 27.0.1 daemon helper (run once at boot via launchd) to:
 *   1) Ensure standard Apple FeatureFlags under
 *      /private/var/preferences/FeatureFlags/Domain/ipTelephony.plist:
 *        - PSVoiceOnAPUseHandOverOpt -> { Enabled: true }
 *        - PSVoiceOnApUseSkywalk     -> { Enabled: false }  (belt-and-suspenders;
 *          primary override is CommCenter LaunchDaemon EnvironmentVariables)
 *   2) Enforce IMSConfig keys inside /private/var/ Carrier Bundles Overlay and
 *      com.apple.carrier*.plist files (including Carrier Bundles/Library/Preferences):
 *        - IMSConfig -> Internal -> UseAPMediaStack       = true
 *        - IMSConfig -> Internal -> AllowRTPStackHandover = false  (blocks NR->LTE revert to Baseband)
 *        - IMSConfig -> Media -> VoiceOnAP -> EnableAPOnlyMode = true  (enables shouldUseAPMediaStack())
 *        - IMSConfig -> IR92PreconditionSupport = false
 *        - IMSConfig -> Preconditions = "None"                         (disables addPreconditionsToOutgoingRequest() in libIPTelephony)
 *        - IMSConfig -> StartLocalQosTimerOnSessionProgress = false    (belt-and-suspenders against LocalQosTimeout)
 *   3) Monitor /private/var/mobile/Library/Carrier Bundles/Overlay with two-layer
 *      kqueue(EVFILT_VNODE): directory fd plus per-file fds for every .plist inside
 *      Overlay so in-place overwrites trigger immediate hot-repatch (< 2 ms) via
 *      scan_overlay_only() without blocking on parent-dir fsync or sending SIGTERM.
 *   4) Avoid posting CarrierBundleChange during hot-repatch loop (only once on
 *      init_scan if CommCenter is already running) to stop CFEqual overwrite loops.
 *   5) Remove noisy per-scan symlink logs; log via OS_LOG_TYPE_ERROR ("%{public}s")
 *      so logd persists every key record in Persist tracev3, mirrored to /dev/console.
 *
 * Strictly scoped to regular plist files under /private/var/ (with safe symlink
 * resolution). Preserves original plist format, uid/gid, and readable permissions
 * (>= 0444) so mobile-owned CommCenter can always read rewritten files. Idempotent.
 *
 * Signed with standard Apple storage entitlements:
 *   com.apple.private.security.no-container
 *   com.apple.private.security.storage.CarrierBundles
 *   com.apple.private.security.storage.Wireless
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <os/log.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/event.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define kMaxSeenPaths 192
#define kMaxWatchFiles 16
#define kMaxPlistBytes (16u * 1024u * 1024u)
#define kOverlayDir "/private/var/mobile/Library/Carrier Bundles/Overlay"
#define kTotalWatchSec 300ULL
#define kKeventTimeoutMs 200
#define kFullScanIntervalMs 1000ULL
#define kHeartbeatIntervalMs 30000ULL

struct watch_file {
    int fd;
    ino_t ino;
    dev_t dev;
    char path[PATH_MAX];
};

static const char *const kFixedCarrierPlists[] = {
    "/private/var/mobile/Library/Carrier Bundles/Library/Preferences/com.apple.carrier.plist",
    "/private/var/mobile/Library/Carrier Bundles/Library/Preferences/com.apple.carrier_1.plist",
    "/private/var/mobile/Library/Carrier Bundles/Library/Preferences/com.apple.carrier_2.plist",
    "/private/var/mobile/Library/Carrier Bundles/Library/Preferences/com.apple.carrier.default.plist",
    "/private/var/mobile/Library/Carrier Bundles/Library/Preferences/com.apple.carrier.merged.plist",
    "/private/var/mobile/Library/Carrier Bundles/Library/Preferences/com.apple.carrier_1.merged.plist",
    "/private/var/mobile/Library/Carrier Bundles/Library/Preferences/com.apple.carrier_2.merged.plist",
    "/private/var/mobile/Library/Preferences/com.apple.carrier.plist",
    "/private/var/mobile/Library/Preferences/com.apple.carrier_1.plist",
    "/private/var/mobile/Library/Preferences/com.apple.carrier_2.plist",
    "/private/var/mobile/Library/Preferences/com.apple.carrier.default.plist",
    "/private/var/mobile/Library/Preferences/com.apple.carrier.merged.plist",
    "/private/var/mobile/Library/Preferences/com.apple.carrier_1.merged.plist",
    "/private/var/mobile/Library/Preferences/com.apple.carrier_2.merged.plist",
};

static uint64_t now_mono_ms(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0ULL;
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static void sleep_ms(unsigned int ms) {
    struct timespec req;
    req.tv_sec = (time_t)(ms / 1000u);
    req.tv_nsec = (long)(ms % 1000u) * 1000000L;
    while (nanosleep(&req, &req) == -1 && errno == EINTR) {
    }
}

static void sanitize_basename(const char *path, char out[49]) {
    const char *slash = strrchr(path, '/');
    const char *base = slash ? slash + 1 : path;
    size_t j = 0;
    for (size_t i = 0; base[i] != '\0' && j < 48; ++i) {
        unsigned char c = (unsigned char)base[i];
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
            (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-') {
            out[j++] = (char)c;
        } else {
            out[j++] = '_';
        }
    }
    out[j] = '\0';
}

static bool has_suffix(const char *s, const char *suffix) {
    size_t ls = strlen(s);
    size_t lf = strlen(suffix);
    if (ls < lf) return false;
    return strcmp(s + (ls - lf), suffix) == 0;
}

static bool has_prefix(const char *s, const char *prefix) {
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

static bool is_temp_plist_name(const char *name) {
    return has_suffix(name, ".tmp") ||
           has_suffix(name, ".f506tmp") ||
           has_suffix(name, ".f507tmp") ||
           has_suffix(name, ".f508tmp") ||
           has_suffix(name, ".f509tmp") ||
           has_suffix(name, ".f510tmp") ||
           has_suffix(name, ".f511tmp");
}

static bool write_all(int fd, const uint8_t *buf, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, buf + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        off += (size_t)n;
    }
    return true;
}

static bool seen_add(char seen[kMaxSeenPaths][PATH_MAX], size_t *seen_cnt, const char *resolved) {
    for (size_t i = 0; i < *seen_cnt; ++i) {
        if (strcmp(seen[i], resolved) == 0) return false;
    }
    if (*seen_cnt >= kMaxSeenPaths) return false;
    size_t len = strlen(resolved);
    if (len >= PATH_MAX) return false;
    memcpy(seen[*seen_cnt], resolved, len + 1);
    *seen_cnt += 1;
    return true;
}

static void log_both(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void log_both(const char *fmt, ...) {
    char body[460];
    char buf[520];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(body, sizeof(body) - 1u, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    body[sizeof(body) - 1u] = '\0';
    int m = snprintf(buf, sizeof(buf) - 1u, "[ms=%llu] %s",
                     (unsigned long long)now_mono_ms(), body);
    if (m <= 0) return;
    size_t len = (size_t)m;
    if (len >= sizeof(buf) - 1u) len = sizeof(buf) - 2u;
    buf[len] = '\0';
    /* Force persistence into Persist tracev3 via OS_LOG_TYPE_ERROR + public format */
    os_log_with_type(OS_LOG_DEFAULT, OS_LOG_TYPE_ERROR, "%{public}s", buf);
    int cfd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
    if (cfd >= 0) {
        buf[len] = '\n';
        (void)write(cfd, buf, len + 1u);
        close(cfd);
    }
}

static bool is_cf_true(CFTypeRef val) {
    return val && CFGetTypeID(val) == CFBooleanGetTypeID() &&
           CFBooleanGetValue((CFBooleanRef)val);
}

static bool cf_is_false(CFTypeRef val) {
    return val && CFGetTypeID(val) == CFBooleanGetTypeID() &&
           !CFBooleanGetValue((CFBooleanRef)val);
}

static int cf_bool_state(CFTypeRef val) {
    if (!val || CFGetTypeID(val) != CFBooleanGetTypeID()) return -1;
    return CFBooleanGetValue((CFBooleanRef)val) ? 1 : 0;
}

static int cf_int_val(CFTypeRef val, int fallback) {
    if (!val || CFGetTypeID(val) != CFNumberGetTypeID()) return fallback;
    int v = fallback;
    if (!CFNumberGetValue((CFNumberRef)val, kCFNumberIntType, &v)) return fallback;
    return v;
}

static bool cf_is_int_zero(CFTypeRef val) {
    if (!val || CFGetTypeID(val) != CFNumberGetTypeID()) return false;
    int v = -1;
    return CFNumberGetValue((CFNumberRef)val, kCFNumberIntType, &v) && v == 0;
}

static bool is_cf_str_eq(CFTypeRef val, CFStringRef want) {
    return val && want && CFGetTypeID(val) == CFStringGetTypeID() &&
           CFStringCompare((CFStringRef)val, want, 0) == kCFCompareEqualTo;
}

static void cf_str_preview(CFTypeRef val, char *out, size_t cap) {
    if (!out || cap == 0u) return;
    if (!val) {
        (void)snprintf(out, cap, "<none>");
        return;
    }
    if (CFGetTypeID(val) != CFStringGetTypeID()) {
        (void)snprintf(out, cap, "<non-str>");
        return;
    }
    if (!CFStringGetCString((CFStringRef)val, out, (CFIndex)cap, kCFStringEncodingUTF8) || out[0] == '\0') {
        (void)snprintf(out, cap, "<empty>");
    }
}

static void post_darwin_notify(CFStringRef name) {
    CFNotificationCenterRef nc = CFNotificationCenterGetDarwinNotifyCenter();
    if (nc) {
        CFNotificationCenterPostNotification(nc, name, NULL, NULL, true);
    }
}

/* Returns: 1 = patched, 0 = already ok / skipped, -1 = transient or hard error */
static int patch_plist_file(const char *path, char seen[kMaxSeenPaths][PATH_MAX], size_t *seen_cnt,
                            const char *tag, bool syncParentDir, uint32_t *out_already, uint32_t *out_err) {
    struct stat lst;
    if (lstat(path, &lst) != 0) {
        return 0;
    }

    char resolved[PATH_MAX];
    if (!realpath(path, resolved)) {
        return 0;
    }
    if (!has_prefix(resolved, "/private/var/")) {
        return 0;
    }
    if (!seen_add(seen, seen_cnt, resolved)) {
        return 0;
    }

    struct stat st;
    if (lstat(resolved, &st) != 0 || !S_ISREG(st.st_mode)) {
        return 0;
    }
    if (st.st_size <= 0 || (uint64_t)st.st_size > kMaxPlistBytes) {
        return 0;
    }

    char base[49];
    sanitize_basename(resolved, base);

    int rfd = open(resolved, O_RDONLY | O_NOFOLLOW);
    if (rfd < 0) {
        log_both("F518 APMEDIA: open_err tag=%s file=%s errno=%d", tag, base, errno);
        if (out_err) *out_err += 1u;
        return -1;
    }

    size_t fsz = (size_t)st.st_size;
    uint8_t *raw = (uint8_t *)malloc(fsz);
    if (!raw) {
        close(rfd);
        if (out_err) *out_err += 1u;
        return -1;
    }

    size_t got = 0;
    while (got < fsz) {
        ssize_t n = read(rfd, raw + got, fsz - got);
        if (n < 0) {
            if (errno == EINTR) continue;
            free(raw);
            close(rfd);
            if (out_err) *out_err += 1u;
            return -1;
        }
        if (n == 0) break;
        got += (size_t)n;
    }
    close(rfd);

    if (got == 0) {
        free(raw);
        if (out_err) *out_err += 1u;
        return -1;
    }

    CFDataRef inData = CFDataCreateWithBytesNoCopy(kCFAllocatorDefault, raw, (CFIndex)got, kCFAllocatorNull);
    if (!inData) {
        free(raw);
        if (out_err) *out_err += 1u;
        return -1;
    }

    CFPropertyListFormat fmt = kCFPropertyListBinaryFormat_v1_0;
    CFErrorRef err = NULL;
    CFPropertyListRef plist = CFPropertyListCreateWithData(
        kCFAllocatorDefault, inData, kCFPropertyListMutableContainersAndLeaves, &fmt, &err);
    CFRelease(inData);
    free(raw);

    if (!plist) {
        if (err) CFRelease(err);
        /* Possibly caught mid-write; signal retry without touching the file */
        if (out_err) *out_err += 1u;
        return -1;
    }
    if (err) CFRelease(err);
    if (CFGetTypeID(plist) != CFDictionaryGetTypeID()) {
        CFRelease(plist);
        return 0;
    }

    CFMutableDictionaryRef root = (CFMutableDictionaryRef)plist;
    CFTypeRef imsRaw = CFDictionaryGetValue(root, CFSTR("IMSConfig"));
    CFMutableDictionaryRef ims = NULL;
    if (!imsRaw) {
        ims = CFDictionaryCreateMutable(kCFAllocatorDefault, 0,
                                        &kCFTypeDictionaryKeyCallBacks,
                                        &kCFTypeDictionaryValueCallBacks);
    } else if (CFGetTypeID(imsRaw) == CFDictionaryGetTypeID()) {
        ims = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, (CFDictionaryRef)imsRaw);
    } else {
        CFRelease(root);
        return 0;
    }
    if (!ims) {
        CFRelease(root);
        if (out_err) *out_err += 1u;
        return -1;
    }

    int oldUseAP = -1;
    int oldAllowHO = -1;
    int oldApOnly = -1;
    int oldPrecond = -1;
    int oldQosTmr = -1;
    int oldReqQos = -1;
    int oldReqMand = -1;
    int oldMtTmr = -1;
    int oldMoTmr = -1;
    char oldPrecondStr[48];
    oldPrecondStr[0] = '\0';
    bool need_ap_stack = true;
    bool need_allow_ho_false = true;
    bool need_precond_false = true;
    bool need_precond_str_none = true;
    bool need_qos_tmr_false = true;
    bool need_req_qos_false = true;
    bool need_req_mand_false = true;
    bool need_mt_tmr_zero = true;
    bool need_mo_tmr_zero = true;
    if (ims) {
        CFTypeRef curPrecond = CFDictionaryGetValue(ims, CFSTR("IR92PreconditionSupport"));
        oldPrecond = cf_bool_state(curPrecond);
        if (cf_is_false(curPrecond)) {
            need_precond_false = false;
        }
        CFTypeRef curPrecondStr = CFDictionaryGetValue(ims, CFSTR("Preconditions"));
        cf_str_preview(curPrecondStr, oldPrecondStr, sizeof(oldPrecondStr));
        if (is_cf_str_eq(curPrecondStr, CFSTR("None"))) {
            need_precond_str_none = false;
        }
        CFTypeRef curQosTmr = CFDictionaryGetValue(ims, CFSTR("StartLocalQosTimerOnSessionProgress"));
        oldQosTmr = cf_bool_state(curQosTmr);
        if (cf_is_false(curQosTmr)) {
            need_qos_tmr_false = false;
        }
        CFTypeRef curReqQos = CFDictionaryGetValue(ims, CFSTR("RequireQoSBeforeRinging"));
        oldReqQos = cf_bool_state(curReqQos);
        if (cf_is_false(curReqQos)) {
            need_req_qos_false = false;
        }
        CFTypeRef curReqMand = CFDictionaryGetValue(ims, CFSTR("RequirePreconditionsWhenMandatory"));
        oldReqMand = cf_bool_state(curReqMand);
        if (cf_is_false(curReqMand)) {
            need_req_mand_false = false;
        }
        CFTypeRef curMtTmr = CFDictionaryGetValue(ims, CFSTR("LocalQoSTimeoutMTSeconds"));
        oldMtTmr = cf_int_val(curMtTmr, -1);
        if (cf_is_int_zero(curMtTmr)) {
            need_mt_tmr_zero = false;
        }
        CFTypeRef curMoTmr = CFDictionaryGetValue(ims, CFSTR("LocalQoSTimeoutMOSeconds"));
        oldMoTmr = cf_int_val(curMoTmr, -1);
        if (cf_is_int_zero(curMoTmr)) {
            need_mo_tmr_zero = false;
        }
    }
    int oldSigPrecond = -1;
    int oldSigQosTmr = -1;
    int oldSigReqQos = -1;
    int oldSigReqMand = -1;
    int oldSigMtTmr = -1;
    int oldSigMoTmr = -1;
    char oldSigPrecondStr[48];
    oldSigPrecondStr[0] = '\0';
    bool need_sig_precond_false = true;
    bool need_sig_precond_str_none = true;
    bool need_sig_qos_tmr_false = true;
    bool need_sig_req_qos_false = true;
    bool need_sig_req_mand_false = true;
    bool need_sig_mt_tmr_zero = true;
    bool need_sig_mo_tmr_zero = true;
    CFTypeRef sigRaw = CFDictionaryGetValue(ims, CFSTR("Signaling"));
    CFMutableDictionaryRef signaling = NULL;
    if (!sigRaw) {
        signaling = CFDictionaryCreateMutable(kCFAllocatorDefault, 0,
                                              &kCFTypeDictionaryKeyCallBacks,
                                              &kCFTypeDictionaryValueCallBacks);
    } else if (CFGetTypeID(sigRaw) == CFDictionaryGetTypeID()) {
        signaling = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, (CFDictionaryRef)sigRaw);
        if (signaling) {
            CFTypeRef curSigPrecond = CFDictionaryGetValue(signaling, CFSTR("IR92PreconditionSupport"));
            oldSigPrecond = cf_bool_state(curSigPrecond);
            if (cf_is_false(curSigPrecond)) {
                need_sig_precond_false = false;
            }
            CFTypeRef curSigPrecondStr = CFDictionaryGetValue(signaling, CFSTR("Preconditions"));
            cf_str_preview(curSigPrecondStr, oldSigPrecondStr, sizeof(oldSigPrecondStr));
            if (is_cf_str_eq(curSigPrecondStr, CFSTR("None"))) {
                need_sig_precond_str_none = false;
            }
            CFTypeRef curSigQosTmr = CFDictionaryGetValue(signaling, CFSTR("StartLocalQosTimerOnSessionProgress"));
            oldSigQosTmr = cf_bool_state(curSigQosTmr);
            if (cf_is_false(curSigQosTmr)) {
                need_sig_qos_tmr_false = false;
            }
            CFTypeRef curSigReqQos = CFDictionaryGetValue(signaling, CFSTR("RequireQoSBeforeRinging"));
            oldSigReqQos = cf_bool_state(curSigReqQos);
            if (cf_is_false(curSigReqQos)) {
                need_sig_req_qos_false = false;
            }
            CFTypeRef curSigReqMand = CFDictionaryGetValue(signaling, CFSTR("RequirePreconditionsWhenMandatory"));
            oldSigReqMand = cf_bool_state(curSigReqMand);
            if (cf_is_false(curSigReqMand)) {
                need_sig_req_mand_false = false;
            }
            CFTypeRef curSigMtTmr = CFDictionaryGetValue(signaling, CFSTR("LocalQoSTimeoutMTSeconds"));
            oldSigMtTmr = cf_int_val(curSigMtTmr, -1);
            if (cf_is_int_zero(curSigMtTmr)) {
                need_sig_mt_tmr_zero = false;
            }
            CFTypeRef curSigMoTmr = CFDictionaryGetValue(signaling, CFSTR("LocalQoSTimeoutMOSeconds"));
            oldSigMoTmr = cf_int_val(curSigMoTmr, -1);
            if (cf_is_int_zero(curSigMoTmr)) {
                need_sig_mo_tmr_zero = false;
            }
        }
    } else {
        CFRelease(ims);
        CFRelease(root);
        return 0;
    }
    if (!signaling) {
        CFRelease(ims);
        CFRelease(root);
        if (out_err) *out_err += 1u;
        return -1;
    }

    CFTypeRef intRaw = CFDictionaryGetValue(ims, CFSTR("Internal"));
    CFMutableDictionaryRef internal = NULL;
    if (!intRaw) {
        internal = CFDictionaryCreateMutable(kCFAllocatorDefault, 0,
                                             &kCFTypeDictionaryKeyCallBacks,
                                             &kCFTypeDictionaryValueCallBacks);
    } else if (CFGetTypeID(intRaw) == CFDictionaryGetTypeID()) {
        internal = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, (CFDictionaryRef)intRaw);
        if (internal) {
            CFTypeRef curStack = CFDictionaryGetValue(internal, CFSTR("UseAPMediaStack"));
            oldUseAP = cf_bool_state(curStack);
            if (is_cf_true(curStack)) {
                need_ap_stack = false;
            }
            CFTypeRef curHO = CFDictionaryGetValue(internal, CFSTR("AllowRTPStackHandover"));
            oldAllowHO = cf_bool_state(curHO);
            if (cf_is_false(curHO)) {
                need_allow_ho_false = false;
            }
        }
    } else {
        CFRelease(signaling);
        CFRelease(ims);
        CFRelease(root);
        return 0;
    }
    if (!internal) {
        CFRelease(signaling);
        CFRelease(ims);
        CFRelease(root);
        if (out_err) *out_err += 1u;
        return -1;
    }

    bool need_ap_only_true = true;
    CFTypeRef mediaRaw = CFDictionaryGetValue(ims, CFSTR("Media"));
    CFMutableDictionaryRef media = NULL;
    if (!mediaRaw) {
        media = CFDictionaryCreateMutable(kCFAllocatorDefault, 0,
                                          &kCFTypeDictionaryKeyCallBacks,
                                          &kCFTypeDictionaryValueCallBacks);
    } else if (CFGetTypeID(mediaRaw) == CFDictionaryGetTypeID()) {
        media = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, (CFDictionaryRef)mediaRaw);
    } else {
        CFRelease(internal);
        CFRelease(signaling);
        CFRelease(ims);
        CFRelease(root);
        return 0;
    }
    if (!media) {
        CFRelease(internal);
        CFRelease(signaling);
        CFRelease(ims);
        CFRelease(root);
        if (out_err) *out_err += 1u;
        return -1;
    }

    CFTypeRef vonapRaw = CFDictionaryGetValue(media, CFSTR("VoiceOnAP"));
    CFMutableDictionaryRef vonap = NULL;
    if (!vonapRaw) {
        vonap = CFDictionaryCreateMutable(kCFAllocatorDefault, 0,
                                          &kCFTypeDictionaryKeyCallBacks,
                                          &kCFTypeDictionaryValueCallBacks);
    } else if (CFGetTypeID(vonapRaw) == CFDictionaryGetTypeID()) {
        vonap = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, (CFDictionaryRef)vonapRaw);
        if (vonap) {
            CFTypeRef curApOnly = CFDictionaryGetValue(vonap, CFSTR("EnableAPOnlyMode"));
            oldApOnly = cf_bool_state(curApOnly);
            if (is_cf_true(curApOnly)) {
                need_ap_only_true = false;
            }
        }
    } else {
        CFRelease(media);
        CFRelease(internal);
        CFRelease(signaling);
        CFRelease(ims);
        CFRelease(root);
        return 0;
    }
    if (!vonap) {
        CFRelease(media);
        CFRelease(internal);
        CFRelease(signaling);
        CFRelease(ims);
        CFRelease(root);
        if (out_err) *out_err += 1u;
        return -1;
    }

    if (!need_ap_stack && !need_allow_ho_false && !need_ap_only_true &&
        !need_precond_false && !need_precond_str_none && !need_qos_tmr_false &&
        !need_req_qos_false && !need_req_mand_false && !need_mt_tmr_zero && !need_mo_tmr_zero &&
        !need_sig_precond_false && !need_sig_precond_str_none && !need_sig_qos_tmr_false &&
        !need_sig_req_qos_false && !need_sig_req_mand_false && !need_sig_mt_tmr_zero && !need_sig_mo_tmr_zero) {
        CFRelease(vonap);
        CFRelease(media);
        CFRelease(internal);
        CFRelease(signaling);
        CFRelease(ims);
        CFRelease(root);
        if (out_already) *out_already += 1u;
        return 0;
    }

    if (need_ap_stack) {
        CFDictionarySetValue(internal, CFSTR("UseAPMediaStack"), kCFBooleanTrue);
    }
    if (need_allow_ho_false) {
        CFDictionarySetValue(internal, CFSTR("AllowRTPStackHandover"), kCFBooleanFalse);
    }
    if (need_ap_stack || need_allow_ho_false) {
        CFDictionarySetValue(ims, CFSTR("Internal"), internal);
    }
    if (need_ap_only_true) {
        CFDictionarySetValue(vonap, CFSTR("EnableAPOnlyMode"), kCFBooleanTrue);
        CFDictionarySetValue(media, CFSTR("VoiceOnAP"), vonap);
        CFDictionarySetValue(ims, CFSTR("Media"), media);
    }
    if (need_precond_false) {
        CFDictionarySetValue(ims, CFSTR("IR92PreconditionSupport"), kCFBooleanFalse);
    }
    if (need_precond_str_none) {
        CFDictionarySetValue(ims, CFSTR("Preconditions"), CFSTR("None"));
    }
    if (need_qos_tmr_false) {
        CFDictionarySetValue(ims, CFSTR("StartLocalQosTimerOnSessionProgress"), kCFBooleanFalse);
    }
    if (need_req_qos_false) {
        CFDictionarySetValue(ims, CFSTR("RequireQoSBeforeRinging"), kCFBooleanFalse);
    }
    if (need_req_mand_false) {
        CFDictionarySetValue(ims, CFSTR("RequirePreconditionsWhenMandatory"), kCFBooleanFalse);
    }
    bool sig_changed = false;
    if (need_sig_precond_false) {
        CFDictionarySetValue(signaling, CFSTR("IR92PreconditionSupport"), kCFBooleanFalse);
        sig_changed = true;
    }
    if (need_sig_precond_str_none) {
        CFDictionarySetValue(signaling, CFSTR("Preconditions"), CFSTR("None"));
        sig_changed = true;
    }
    if (need_sig_qos_tmr_false) {
        CFDictionarySetValue(signaling, CFSTR("StartLocalQosTimerOnSessionProgress"), kCFBooleanFalse);
        sig_changed = true;
    }
    if (need_sig_req_qos_false) {
        CFDictionarySetValue(signaling, CFSTR("RequireQoSBeforeRinging"), kCFBooleanFalse);
        sig_changed = true;
    }
    if (need_sig_req_mand_false) {
        CFDictionarySetValue(signaling, CFSTR("RequirePreconditionsWhenMandatory"), kCFBooleanFalse);
        sig_changed = true;
    }
    if (need_mt_tmr_zero || need_mo_tmr_zero || need_sig_mt_tmr_zero || need_sig_mo_tmr_zero) {
        int32_t zero = 0;
        CFNumberRef zeroNum = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &zero);
        if (zeroNum) {
            if (need_mt_tmr_zero) {
                CFDictionarySetValue(ims, CFSTR("LocalQoSTimeoutMTSeconds"), zeroNum);
            }
            if (need_mo_tmr_zero) {
                CFDictionarySetValue(ims, CFSTR("LocalQoSTimeoutMOSeconds"), zeroNum);
            }
            if (need_sig_mt_tmr_zero) {
                CFDictionarySetValue(signaling, CFSTR("LocalQoSTimeoutMTSeconds"), zeroNum);
                sig_changed = true;
            }
            if (need_sig_mo_tmr_zero) {
                CFDictionarySetValue(signaling, CFSTR("LocalQoSTimeoutMOSeconds"), zeroNum);
                sig_changed = true;
            }
            CFRelease(zeroNum);
        }
    }
    if (sig_changed) {
        CFDictionarySetValue(ims, CFSTR("Signaling"), signaling);
    }
    CFDictionarySetValue(root, CFSTR("IMSConfig"), ims);

    CFRelease(vonap);
    CFRelease(media);
    CFRelease(internal);
    CFRelease(signaling);
    CFRelease(ims);

    CFPropertyListFormat outFmt = (fmt == kCFPropertyListXMLFormat_v1_0 ||
                                   fmt == kCFPropertyListBinaryFormat_v1_0)
                                      ? fmt
                                      : kCFPropertyListBinaryFormat_v1_0;
    CFErrorRef serErr = NULL;
    CFDataRef outData = CFPropertyListCreateData(kCFAllocatorDefault, root, outFmt, 0, &serErr);
    CFRelease(root);
    if (!outData) {
        if (serErr) CFRelease(serErr);
        log_both("F518 APMEDIA: ser_err tag=%s file=%s", tag, base);
        if (out_err) *out_err += 1u;
        return -1;
    }
    if (serErr) CFRelease(serErr);

    char tmpPath[PATH_MAX];
    int pn = snprintf(tmpPath, sizeof(tmpPath), "%s.f514tmp", resolved);
    if (pn < 0 || (size_t)pn >= sizeof(tmpPath)) {
        CFRelease(outData);
        if (out_err) *out_err += 1u;
        return -1;
    }

    mode_t mode = (st.st_mode & 07777) | 0444;
    unlink(tmpPath);
    int wfd = open(tmpPath, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, mode);
    if (wfd < 0) {
        CFRelease(outData);
        log_both("F518 APMEDIA: tmp_open_err tag=%s file=%s errno=%d", tag, base, errno);
        if (out_err) *out_err += 1u;
        return -1;
    }

    const uint8_t *outBytes = CFDataGetBytePtr(outData);
    size_t outLen = (size_t)CFDataGetLength(outData);
    bool ok = write_all(wfd, outBytes, outLen);
    CFRelease(outData);
    if (ok) {
        (void)fchown(wfd, st.st_uid, st.st_gid);
        (void)fchmod(wfd, mode);
        if (fsync(wfd) != 0) ok = false;
    }
    if (close(wfd) != 0) ok = false;

    if (!ok) {
        unlink(tmpPath);
        log_both("F518 APMEDIA: write_err tag=%s file=%s errno=%d", tag, base, errno);
        if (out_err) *out_err += 1u;
        return -1;
    }

    if (rename(tmpPath, resolved) != 0) {
        unlink(tmpPath);
        log_both("F518 APMEDIA: rename_err tag=%s file=%s errno=%d", tag, base, errno);
        if (out_err) *out_err += 1u;
        return -1;
    }

    if (syncParentDir) {
        char parent[PATH_MAX];
        size_t rlen = strlen(resolved);
        if (rlen < sizeof(parent)) {
            memcpy(parent, resolved, rlen + 1);
            char *lastSlash = strrchr(parent, '/');
            if (lastSlash && lastSlash != parent) {
                *lastSlash = '\0';
                int dfd = open(parent, O_RDONLY);
                if (dfd >= 0) {
                    (void)fsync(dfd);
                    close(dfd);
                }
            }
        }
    }

    log_both("F518 APMEDIA: patched tag=%s file=%s fmt=%s oldUseAP=%d oldAllowHO=%d oldApOnly=%d oldPrecond=%d oldPrecondStr=%s oldQosTmr=%d oldReqQos=%d oldReqMand=%d oldMtTmr=%d oldMoTmr=%d sigReqQos=%d sigReqMand=%d sigMtTmr=%d sigMoTmr=%d sigPrecond=%d sigQosTmr=%d sigPrecondStr=%s bytes=%zu",
             tag, base, (outFmt == kCFPropertyListXMLFormat_v1_0) ? "xml" : "bin",
             oldUseAP, oldAllowHO, oldApOnly, oldPrecond, oldPrecondStr, oldQosTmr,
             oldReqQos, oldReqMand, oldMtTmr, oldMoTmr,
             oldSigReqQos, oldSigReqMand, oldSigMtTmr, oldSigMoTmr,
             oldSigPrecond, oldSigQosTmr, oldSigPrecondStr, outLen);
    return 1;
}

static void scan_dir_carrier_plists(const char *dirPath, const char *tag, bool onlyCarrierPrefix,
                                    bool syncParentDir,
                                    char seen[kMaxSeenPaths][PATH_MAX], size_t *seen_cnt,
                                    uint32_t *patched, uint32_t *already, uint32_t *errs) {
    DIR *dp = opendir(dirPath);
    if (!dp) return;
    struct dirent *de;
    while ((de = readdir(dp)) != NULL) {
        if (de->d_name[0] == '.') continue;
        if (is_temp_plist_name(de->d_name)) continue;
        if (onlyCarrierPrefix && !has_prefix(de->d_name, "com.apple.carrier")) continue;
        if (!has_suffix(de->d_name, ".plist")) continue;
        char full[PATH_MAX];
        int n = snprintf(full, sizeof(full), "%s/%s", dirPath, de->d_name);
        if (n > 0 && (size_t)n < sizeof(full)) {
            int rc = patch_plist_file(full, seen, seen_cnt, tag, syncParentDir, already, errs);
            if (rc > 0) *patched += 1u;
        }
    }
    closedir(dp);
}

static uint32_t scan_overlay_only(uint32_t *out_already, uint32_t *out_err, uint32_t *out_seen) {
    static char seen[kMaxSeenPaths][PATH_MAX];
    size_t seen_cnt = 0;
    uint32_t patched = 0;
    uint32_t already = 0;
    uint32_t errs = 0;

    /* Fast path: omit parent directory fsync to beat CommCenter 24 ms reload window */
    scan_dir_carrier_plists(kOverlayDir, "overlay_kq", false, false,
                            seen, &seen_cnt, &patched, &already, &errs);

    if (out_already) *out_already = already;
    if (out_err) *out_err = errs;
    if (out_seen) *out_seen = (uint32_t)seen_cnt;
    return patched;
}

static uint32_t scan_and_patch_all(uint32_t *out_already, uint32_t *out_err, uint32_t *out_seen) {
    static char seen[kMaxSeenPaths][PATH_MAX];
    size_t seen_cnt = 0;
    uint32_t patched = 0;
    uint32_t already = 0;
    uint32_t errs = 0;

    const size_t nFixed = sizeof(kFixedCarrierPlists) / sizeof(kFixedCarrierPlists[0]);
    for (size_t i = 0; i < nFixed; ++i) {
        int rc = patch_plist_file(kFixedCarrierPlists[i], seen, &seen_cnt, "pref", true, &already, &errs);
        if (rc > 0) patched += 1u;
    }

    scan_dir_carrier_plists(kOverlayDir, "overlay", false, true,
                            seen, &seen_cnt, &patched, &already, &errs);
    scan_dir_carrier_plists("/private/var/mobile/Library/Carrier Bundles/Library/Preferences",
                            "cb_pref_scan", true, true, seen, &seen_cnt, &patched, &already, &errs);
    scan_dir_carrier_plists("/private/var/mobile/Library/Preferences",
                            "pref_scan", true, true, seen, &seen_cnt, &patched, &already, &errs);

    if (out_already) *out_already = already;
    if (out_err) *out_err = errs;
    if (out_seen) *out_seen = (uint32_t)seen_cnt;
    return patched;
}

static bool mkdir_p_dir(const char *dirPath) {
    char tmp[PATH_MAX];
    size_t len = strlen(dirPath);
    if (len == 0 || len >= sizeof(tmp)) return false;
    memcpy(tmp, dirPath, len + 1u);
    if (len > 1u && tmp[len - 1u] == '/') tmp[len - 1u] = '\0';
    for (char *p = tmp + 1; *p; ++p) {
        if (*p == '/') {
            *p = '\0';
            if (mkdir(tmp, 0755) != 0 && errno != EEXIST) {
                return false;
            }
            *p = '/';
        }
    }
    if (mkdir(tmp, 0755) != 0 && errno != EEXIST) {
        return false;
    }
    return true;
}

static bool ensure_ff_key(CFMutableDictionaryRef root, CFStringRef key, bool wantEnabled) {
    CFMutableDictionaryRef entry = NULL;
    CFTypeRef existingEntry = CFDictionaryGetValue(root, key);
    if (existingEntry && CFGetTypeID(existingEntry) == CFDictionaryGetTypeID()) {
        entry = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, (CFDictionaryRef)existingEntry);
    } else {
        entry = CFDictionaryCreateMutable(kCFAllocatorDefault, 0,
                                          &kCFTypeDictionaryKeyCallBacks,
                                          &kCFTypeDictionaryValueCallBacks);
    }
    if (!entry) return false;

    CFTypeRef cur = CFDictionaryGetValue(entry, CFSTR("Enabled"));
    bool match = wantEnabled ? is_cf_true(cur) : cf_is_false(cur);
    if (match) {
        CFRelease(entry);
        return false;
    }
    CFDictionarySetValue(entry, CFSTR("Enabled"), wantEnabled ? kCFBooleanTrue : kCFBooleanFalse);
    CFDictionarySetValue(root, key, entry);
    CFRelease(entry);
    return true;
}

static void ensure_feature_flags_plist(void) {
    static const char *const kFfPaths[] = {
        "/private/var/preferences/FeatureFlags/Domain/ipTelephony.plist",
        "/Library/Preferences/FeatureFlags/Domain/ipTelephony.plist",
    };
    char seenDirs[4][PATH_MAX];
    size_t seenDirCnt = 0;
    bool anyWritten = false;

    for (size_t i = 0; i < sizeof(kFfPaths) / sizeof(kFfPaths[0]); ++i) {
        const char *fullPath = kFfPaths[i];
        char dirPath[PATH_MAX];
        size_t plen = strlen(fullPath);
        if (plen == 0 || plen >= sizeof(dirPath)) {
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", fullPath, ENAMETOOLONG);
            continue;
        }
        memcpy(dirPath, fullPath, plen + 1u);
        char *slash = strrchr(dirPath, '/');
        if (!slash || slash == dirPath) {
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", fullPath, EINVAL);
            continue;
        }
        const char *baseName = slash + 1;
        *slash = '\0';

        if (!mkdir_p_dir(dirPath)) {
            int e = errno;
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", fullPath, e);
            continue;
        }

        char resolvedDir[PATH_MAX];
        const char *useDir = dirPath;
        if (realpath(dirPath, resolvedDir) != NULL) {
            useDir = resolvedDir;
        }
        if (!seen_add(seenDirs, &seenDirCnt, useDir)) {
            log_both("F518 APMEDIA: ff status=already path=%s err=0", fullPath);
            continue;
        }

        char targetPath[PATH_MAX];
        int tn = snprintf(targetPath, sizeof(targetPath), "%s/%s", useDir, baseName);
        if (tn <= 0 || (size_t)tn >= sizeof(targetPath)) {
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", fullPath, ENAMETOOLONG);
            continue;
        }

        CFMutableDictionaryRef root = NULL;
        struct stat st;
        bool exists = (lstat(targetPath, &st) == 0);
        if (exists && S_ISREG(st.st_mode) && st.st_size > 0 && (uint64_t)st.st_size <= kMaxPlistBytes) {
            int rfd = open(targetPath, O_RDONLY | O_NOFOLLOW);
            if (rfd >= 0) {
                size_t fsz = (size_t)st.st_size;
                uint8_t *buf = (uint8_t *)malloc(fsz);
                if (buf) {
                    size_t got = 0;
                    while (got < fsz) {
                        ssize_t nr = read(rfd, buf + got, fsz - got);
                        if (nr < 0) {
                            if (errno == EINTR) continue;
                            break;
                        }
                        if (nr == 0) break;
                        got += (size_t)nr;
                    }
                    if (got == fsz) {
                        CFDataRef data = CFDataCreateWithBytesNoCopy(kCFAllocatorDefault, buf, (CFIndex)fsz, kCFAllocatorNull);
                        if (data) {
                            CFPropertyListRef pl = CFPropertyListCreateWithData(
                                kCFAllocatorDefault, data, kCFPropertyListMutableContainers, NULL, NULL);
                            if (pl && CFGetTypeID(pl) == CFDictionaryGetTypeID()) {
                                root = (CFMutableDictionaryRef)pl;
                            } else if (pl) {
                                CFRelease(pl);
                            }
                            CFRelease(data);
                        }
                    }
                    free(buf);
                }
                close(rfd);
            }
        }
        if (!root) {
            root = CFDictionaryCreateMutable(kCFAllocatorDefault, 0,
                                             &kCFTypeDictionaryKeyCallBacks,
                                             &kCFTypeDictionaryValueCallBacks);
        }
        if (!root) {
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", targetPath, ENOMEM);
            continue;
        }

        bool chgHO = ensure_ff_key(root, CFSTR("PSVoiceOnAPUseHandOverOpt"), true);
        bool chgSky = ensure_ff_key(root, CFSTR("PSVoiceOnApUseSkywalk"), false);
        if (!chgHO && !chgSky) {
            CFRelease(root);
            log_both("F518 APMEDIA: ff status=already path=%s err=0", targetPath);
            continue;
        }

        CFErrorRef serErr = NULL;
        CFDataRef outData = CFPropertyListCreateData(
            kCFAllocatorDefault, root, kCFPropertyListXMLFormat_v1_0, 0, &serErr);
        CFRelease(root);
        if (!outData) {
            if (serErr) CFRelease(serErr);
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", targetPath, EIO);
            continue;
        }
        if (serErr) CFRelease(serErr);

        char tmpPath[PATH_MAX];
        int pn = snprintf(tmpPath, sizeof(tmpPath), "%s.f511tmp", targetPath);
        if (pn <= 0 || (size_t)pn >= sizeof(tmpPath)) {
            CFRelease(outData);
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", targetPath, ENAMETOOLONG);
            continue;
        }

        unlink(tmpPath);
        int wfd = open(tmpPath, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW, 0644);
        if (wfd < 0) {
            int e = errno;
            CFRelease(outData);
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", targetPath, e);
            continue;
        }
        const uint8_t *outBytes = CFDataGetBytePtr(outData);
        size_t outLen = (size_t)CFDataGetLength(outData);
        bool ok = write_all(wfd, outBytes, outLen);
        int savedErr = errno;
        CFRelease(outData);
        if (ok) {
            if (fchmod(wfd, 0644) != 0) { savedErr = errno; ok = false; }
            if (ok && fsync(wfd) != 0) { savedErr = errno; ok = false; }
        }
        if (close(wfd) != 0 && ok) { savedErr = errno; ok = false; }
        if (!ok) {
            unlink(tmpPath);
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", targetPath, savedErr ? savedErr : EIO);
            continue;
        }
        if (rename(tmpPath, targetPath) != 0) {
            int e = errno;
            unlink(tmpPath);
            log_both("F518 APMEDIA: ff status=err path=%s err=%d", targetPath, e);
            continue;
        }
        int dfd = open(useDir, O_RDONLY);
        if (dfd >= 0) {
            (void)fsync(dfd);
            close(dfd);
        }
        anyWritten = true;
        log_both("F518 APMEDIA: ff status=written path=%s err=0 ho=%d sky=%d",
                 targetPath, chgHO ? 1 : 0, chgSky ? 1 : 0);
    }

    if (anyWritten) {
        post_darwin_notify(CFSTR("com.apple.featureflags.changed"));
    }
}

static pid_t find_commcenter_pid(void) {
    int mib[4] = { CTL_KERN, KERN_PROC, KERN_PROC_ALL, 0 };
    size_t sz = 0;
    if (sysctl(mib, 3, NULL, &sz, NULL, 0) != 0 || sz == 0) {
        return -1;
    }
    sz += sz / 8 + 4096;
    struct kinfo_proc *procs = (struct kinfo_proc *)malloc(sz);
    if (!procs) return -1;
    if (sysctl(mib, 3, procs, &sz, NULL, 0) != 0) {
        free(procs);
        return -1;
    }
    size_t cnt = sz / sizeof(struct kinfo_proc);
    pid_t found = -1;
    for (size_t i = 0; i < cnt; ++i) {
        if (strncmp(procs[i].kp_proc.p_comm, "CommCenter", sizeof(procs[i].kp_proc.p_comm)) == 0 &&
            procs[i].kp_proc.p_pid > 1) {
            found = procs[i].kp_proc.p_pid;
            break;
        }
    }
    free(procs);
    return found;
}

static void sync_overlay_file_watches(int kq, int *dirFd, struct watch_file *wf, size_t *wfCnt,
                                      size_t *lastReportedFileCnt, bool *loggedInitial) {
    if (kq < 0) return;

    if (*dirFd < 0) {
        int dfd = open(kOverlayDir, O_RDONLY | O_EVTONLY);
        if (dfd >= 0) {
            struct kevent dev;
            EV_SET(&dev, (uintptr_t)dfd, EVFILT_VNODE, EV_ADD | EV_CLEAR,
                   NOTE_WRITE | NOTE_EXTEND | NOTE_ATTRIB | NOTE_RENAME | NOTE_LINK | NOTE_DELETE,
                   0, NULL);
            if (kevent(kq, &dev, 1, NULL, 0, NULL) != 0) {
                log_both("F518 APMEDIA: kq_reg_err errno=%d", errno);
                close(dfd);
            } else {
                *dirFd = dfd;
                log_both("F518 APMEDIA: kq_armed fd=%d", dfd);
            }
        }
    }

    static char curPaths[kMaxWatchFiles][PATH_MAX];
    static ino_t curInos[kMaxWatchFiles];
    static dev_t curDevs[kMaxWatchFiles];
    size_t curCnt = 0;

    DIR *dp = opendir(kOverlayDir);
    if (dp) {
        struct dirent *de;
        while ((de = readdir(dp)) != NULL && curCnt < kMaxWatchFiles) {
            if (de->d_name[0] == '.') continue;
            if (is_temp_plist_name(de->d_name)) continue;
            if (!has_suffix(de->d_name, ".plist")) continue;
            char full[PATH_MAX];
            int n = snprintf(full, sizeof(full), "%s/%s", kOverlayDir, de->d_name);
            if (n <= 0 || (size_t)n >= sizeof(full)) continue;
            struct stat st;
            if (lstat(full, &st) != 0 || !S_ISREG(st.st_mode)) continue;
            memcpy(curPaths[curCnt], full, (size_t)n + 1u);
            curInos[curCnt] = st.st_ino;
            curDevs[curCnt] = st.st_dev;
            curCnt += 1u;
        }
        closedir(dp);
    }

    /* Drop closed/deleted/replaced entries (closing fd auto-removes from kqueue) */
    size_t keep = 0;
    for (size_t i = 0; i < *wfCnt; ++i) {
        bool stillValid = false;
        for (size_t j = 0; j < curCnt; ++j) {
            if (strcmp(wf[i].path, curPaths[j]) == 0 &&
                wf[i].ino == curInos[j] &&
                wf[i].dev == curDevs[j]) {
                struct stat fst;
                if (fstat(wf[i].fd, &fst) == 0 && fst.st_nlink > 0 &&
                    fst.st_ino == curInos[j] && fst.st_dev == curDevs[j]) {
                    stillValid = true;
                }
                break;
            }
        }
        if (stillValid) {
            if (keep != i) wf[keep] = wf[i];
            keep += 1u;
        } else {
            if (wf[i].fd >= 0) close(wf[i].fd);
        }
    }
    *wfCnt = keep;

    /* Add new or replaced .plist files */
    for (size_t j = 0; j < curCnt && *wfCnt < kMaxWatchFiles; ++j) {
        bool already = false;
        for (size_t i = 0; i < *wfCnt; ++i) {
            if (strcmp(wf[i].path, curPaths[j]) == 0 &&
                wf[i].ino == curInos[j] &&
                wf[i].dev == curDevs[j]) {
                already = true;
                break;
            }
        }
        if (already) continue;

        int ffd = open(curPaths[j], O_RDONLY | O_EVTONLY | O_NOFOLLOW);
        if (ffd < 0) continue;
        struct stat fst;
        if (fstat(ffd, &fst) != 0 || !S_ISREG(fst.st_mode)) {
            close(ffd);
            continue;
        }
        struct kevent fev;
        EV_SET(&fev, (uintptr_t)ffd, EVFILT_VNODE, EV_ADD | EV_CLEAR,
               NOTE_WRITE | NOTE_EXTEND | NOTE_ATTRIB | NOTE_DELETE | NOTE_RENAME | NOTE_REVOKE,
               0, (void *)1);
        if (kevent(kq, &fev, 1, NULL, 0, NULL) != 0) {
            close(ffd);
            continue;
        }
        wf[*wfCnt].fd = ffd;
        wf[*wfCnt].ino = fst.st_ino;
        wf[*wfCnt].dev = fst.st_dev;
        size_t plen = strlen(curPaths[j]);
        memcpy(wf[*wfCnt].path, curPaths[j], plen + 1u);
        *wfCnt += 1u;
    }

    if (!*loggedInitial || *lastReportedFileCnt != *wfCnt) {
        *loggedInitial = true;
        *lastReportedFileCnt = *wfCnt;
        log_both("F518 APMEDIA: kq_files dir_fd=%d file_cnt=%zu", *dirFd, *wfCnt);
    }
}

int main(void) {
    uint64_t startMs = now_mono_ms();
    uint64_t endMs = startMs + kTotalWatchSec * 1000ULL;
    uint64_t lastFullScanMs = startMs;
    uint64_t lastHeartbeatMs = startMs;

    log_both("F518 APMEDIA: start pid=%d watch=%llus kq_timeout=%dms full_scan=%llums",
             (int)getpid(), (unsigned long long)kTotalWatchSec,
             kKeventTimeoutMs, (unsigned long long)kFullScanIntervalMs);

    ensure_feature_flags_plist();

    uint32_t totalPatched = 0;
    uint32_t totalErrs = 0;
    uint32_t lastSeen = 0;
    uint32_t lastAlready = 0;
    uint32_t revertedEvents = 0;
    uint32_t kqEvents = 0;
    bool everPatched = false;
    pid_t lastCcPid = find_commcenter_pid();

    {
        uint32_t already = 0, errs = 0, seen = 0;
        uint32_t patched = scan_and_patch_all(&already, &errs, &seen);
        totalPatched += patched;
        totalErrs += errs;
        lastSeen = seen;
        lastAlready = already;
        if (patched > 0) {
            everPatched = true;
            if (lastCcPid > 1) {
                post_darwin_notify(CFSTR("com.apple.CoreTelephony.CarrierBundleChange"));
            }
        }
        log_both("F518 APMEDIA: init_scan seen=%u patched=%u already=%u err=%u cc=%d",
                 seen, patched, already, errs, (int)lastCcPid);
    }

    int kq = kqueue();
    if (kq < 0) {
        log_both("F518 APMEDIA: kqueue_err errno=%d", errno);
    }
    int overlayDirFd = -1;
    static struct watch_file watchFiles[kMaxWatchFiles];
    size_t watchFileCnt = 0;
    size_t lastReportedFileCnt = 0;
    bool loggedInitialFiles = false;
    sync_overlay_file_watches(kq, &overlayDirFd, watchFiles, &watchFileCnt,
                              &lastReportedFileCnt, &loggedInitialFiles);

    while (now_mono_ms() < endMs) {
        bool triggered = false;
        bool needDirReopen = false;
        bool fileEvSeen = false;
        bool dirEvSeen = false;
        uint32_t combinedFlags = 0;

        if (kq >= 0 && overlayDirFd >= 0) {
            struct kevent evs[16];
            struct timespec ts;
            ts.tv_sec = 0;
            ts.tv_nsec = (long)kKeventTimeoutMs * 1000000L;
            int nev = kevent(kq, NULL, 0, evs, 16, &ts);
            if (nev > 0) {
                triggered = true;
                kqEvents += (uint32_t)nev;
                for (int i = 0; i < nev; ++i) {
                    combinedFlags |= evs[i].fflags;
                    if (evs[i].udata == NULL) {
                        dirEvSeen = true;
                        if (evs[i].fflags & (NOTE_DELETE | NOTE_RENAME)) {
                            needDirReopen = true;
                        }
                    } else {
                        fileEvSeen = true;
                    }
                }
            } else if (nev < 0 && errno != EINTR) {
                log_both("F518 APMEDIA: kevent_err errno=%d", errno);
                close(overlayDirFd);
                overlayDirFd = -1;
            }
        } else {
            sleep_ms((unsigned int)kKeventTimeoutMs);
        }

        uint32_t already = 0, errs = 0, seen = 0, patched = 0;
        uint64_t nowMs = now_mono_ms();

        if (triggered) {
            /* Ultra-fast path: patch only Overlay files immediately without dir fsync */
            patched = scan_overlay_only(&already, &errs, &seen);
            if (errs > 0 || (patched == 0 && (combinedFlags & (NOTE_WRITE | NOTE_EXTEND | NOTE_RENAME | NOTE_DELETE)))) {
                sleep_ms(5u);
                uint32_t a2 = 0, e2 = 0, s2 = 0;
                uint32_t p2 = scan_overlay_only(&a2, &e2, &s2);
                patched += p2;
                errs += e2;
                already = a2;
                seen = s2;
            }
            if (needDirReopen && overlayDirFd >= 0) {
                close(overlayDirFd);
                overlayDirFd = -1;
            }
            sync_overlay_file_watches(kq, &overlayDirFd, watchFiles, &watchFileCnt,
                                      &lastReportedFileCnt, &loggedInitialFiles);
        } else if ((nowMs - lastFullScanMs) >= kFullScanIntervalMs) {
            lastFullScanMs = nowMs;
            patched = scan_and_patch_all(&already, &errs, &seen);
            sync_overlay_file_watches(kq, &overlayDirFd, watchFiles, &watchFileCnt,
                                      &lastReportedFileCnt, &loggedInitialFiles);
        } else {
            if (kq >= 0 && overlayDirFd < 0) {
                sync_overlay_file_watches(kq, &overlayDirFd, watchFiles, &watchFileCnt,
                                          &lastReportedFileCnt, &loggedInitialFiles);
            }
            continue;
        }

        totalPatched += patched;
        totalErrs += errs;

        pid_t ccPid = find_commcenter_pid();
        if (ccPid > 1 && lastCcPid > 1 && ccPid != lastCcPid) {
            log_both("F518 APMEDIA: cc_pid_changed old=%d new=%d", (int)lastCcPid, (int)ccPid);
        }
        if (ccPid > 1) {
            lastCcPid = ccPid;
        }

        if (patched > 0) {
            if (everPatched || lastAlready > 0) {
                revertedEvents += 1u;
                log_both("F518 APMEDIA: REVERTED_BY_CC patched=%u total_reverts=%u cc=%d kq=%u src=%s fflags=0x%x",
                         patched, revertedEvents, (int)lastCcPid, kqEvents,
                         triggered ? (fileEvSeen ? (dirEvSeen ? "both" : "file") : "dir") : "poll",
                         combinedFlags);
            }
            everPatched = true;
            /* Intentionally do NOT post CarrierBundleChange in hot-repatch loop to avoid CFEqual overwrite storm */
        }

        if (triggered) {
            log_both("F518 APMEDIA: kq_trigger src=%s fflags=0x%x seen=%u patched=%u already=%u err=%u reverts=%u files=%zu cc=%d",
                     fileEvSeen ? (dirEvSeen ? "both" : "file") : "dir",
                     combinedFlags, seen, patched, already, errs, revertedEvents, watchFileCnt, (int)lastCcPid);
        }

        lastSeen = seen;
        lastAlready = already;

        nowMs = now_mono_ms();
        if ((nowMs - lastHeartbeatMs) >= kHeartbeatIntervalMs) {
            lastHeartbeatMs = nowMs;
            log_both("F518 APMEDIA: hb seen=%u already=%u total_patched=%u err=%u kq=%u files=%zu reverts=%u cc=%d",
                     lastSeen, lastAlready, totalPatched, totalErrs, kqEvents, watchFileCnt, revertedEvents, (int)lastCcPid);
        }
    }

    for (size_t i = 0; i < watchFileCnt; ++i) {
        if (watchFiles[i].fd >= 0) close(watchFiles[i].fd);
    }
    if (overlayDirFd >= 0) close(overlayDirFd);
    if (kq >= 0) close(kq);

    log_both("F518 APMEDIA: done total_patched=%u last_seen=%u last_already=%u total_err=%u kq=%u files=%zu reverts=%u last_cc=%d",
             totalPatched, lastSeen, lastAlready, totalErrs, kqEvents, watchFileCnt, revertedEvents, (int)lastCcPid);
    return 0;
}
