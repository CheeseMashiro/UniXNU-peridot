/* SPDX-License-Identifier: MIT */
/* Peridot (SM8635 / Cliffs / Adreno 735 / gen71100) staged GPU bring-up probe.
 *
 * Boot-arg: peridot-gpu=<stage> (default 0 = off)
 *   stage >= 1: Validate OS3.0.5.0 gen71100 firmware + AOP command-db + 14-OPP HFI table.
 *   stage >= 2: Load Apple IOGPUFamily (0 stubbed) + deferred AGXAccelerator : IOAcceleratorES.
 *   stage >= 3..5: Power on Cliffs CX GDSC (0x3d9908c), enable clocks, probe SMMU & GMU AO counter.
 *   stage >= 6: Configure GMU 200MHz/FF/sleep clocks, bring up GMU 4K SMMU context (bank=5, sid=5),
 *               map Non-Cacheable CPU views, and run ShengGmuColdStart + 14-OPP HFI handshake.
 *   stage >= 7: Wake GX via GMU OOB_BOOT_SLUMBER, bring up GPU 4K SMMU context (bank=0, sid=0/2),
 *               load gen71100_sqe.fw, run A7xx hw_init + CP_ME_INIT + PM4 CP_MEM_WRITE hardware test.
 */
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/thread.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

#include "AdrenoPM4.h"
#include "NativeAdrenoA740HwInit.h"
#include "NativeAdrenoABI.h"
#include "NativeAdrenoCpInit.h"
#include "NativeAdrenoFirmware.h"
#include "NativeAdrenoGmuConfig.h"
#include "NativeAdrenoGmuContext.h"
#include "NativeAdrenoGmuPlatform.h"
#include "NativeAdrenoGpuContext.h"
#include "NativeAdrenoIrq.h"
#include "NativeAdrenoKernelTime.h"
#include "NativeAdrenoProfile.h"
#include "NativeAdrenoPwrup.h"
#include "NativeAdrenoRing.h"
#include "NativeAdrenoSubmit.h"
#include "NativeAdrenoTimer.h"
#include "ShengGmu.h"
#include "ShengGmuCommandDb.h"
#include "ShengGmuCommandDbSource.h"
#include "ShengGmuSource.h"
#include "ShengGmuVotes.h"
#include "ShengGmuVotesSource.h"
#include "PeridotThermal.h"

extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" volatile uint32_t sheng_gmu_build_fail;
extern "C" volatile uint32_t native_adreno_io_coherent;

extern "C" const uint8_t native_adreno_firmware_image[] __attribute__((weak));
extern "C" const uint64_t native_adreno_firmware_image_size __attribute__((weak));
extern "C" const uint8_t native_adreno_sqe_firmware_image[] __attribute__((weak));
extern "C" const uint64_t native_adreno_sqe_firmware_image_size __attribute__((weak));
extern "C" const uint8_t native_adreno_zap_image[] __attribute__((weak));
extern "C" const uint64_t native_adreno_zap_image_size __attribute__((weak));

extern "C" void native_adreno_accelerator_static_init(void) __asm__("__GLOBAL__sub_I_NativeAdrenoAccelerator.cpp");
extern "C" IOService *native_adreno_accelerator_allocate(void);
extern "C" unsigned native_adreno_accelerator_instance_size(void);
extern "C" IOReturn native_adreno_publish(NativeAdrenoVm *vm, NativeAdrenoSubmit *submit, NativeAdrenoRing *ring,
    const NativeAdrenoRingClock *clock, const NativeAdrenoTimer *timer, const NativeAdrenoAbiDeviceInfo *info,
    uint32_t input_bits, uint32_t output_bits);
extern "C" IOService *native_adreno_published_service(void);

extern "C" int armcpu_spi_attach(uint32_t intid, bool edge, void (*fn)(void *), void *ctx,
                                 uint32_t *readback, uint64_t *router) __attribute__((weak));
extern "C" int assert_wait_timeout(void *event, int interruptible, uint32_t interval, uint32_t scale_factor);
extern "C" int thread_block(void (*continuation)(void *, int));
extern "C" int thread_wakeup_prim(void *event, int one_thread, int result);
extern "C" int get_preemption_level(void);
extern "C" int ml_get_interrupts_enabled(void);
extern "C" int ml_at_interrupt_context(void);

/* GPU IRQ & sleeping wait telemetry (read by PeridotUsbSerial [g]):
 * native_gpu_irq[0]: attach status (0=not attempted, 1=attached, 2=disabled, 3=attach_fail, 4=storm_masked)
 * native_gpu_irq[1]: total GPU IRQs handled
 * native_gpu_irq[2]: IRQs with nonzero RBBM_INT_0_STATUS
 * native_gpu_irq[3]: last nonzero RBBM_INT_0_STATUS
 * native_gpu_irq[4]: total empty or error IRQs
 * native_gpu_irq[5]: GIC enable/readback low 32 bits
 * native_gpu_idle_stats[0]: sleeping waits (thread_block)
 * native_gpu_idle_stats[1]: fallback busy-spin waits (IODelay)
 * native_gpu_idle_stats[2]: sleeping waits that timed out (wait_result == 1)
 * native_gpu_idle_stats[3]: configured gpu-pause-us
 * native_gpu_idle_stats[4]: grace-spin exits (GPU IRQ landed before we slept)  [f220]
 * native_gpu_idle_stats[5]: grace-spin iterations burned without an IRQ        [f220]
 */
extern "C" volatile uint32_t native_gpu_irq[8] = {};
extern "C" volatile uint32_t native_gpu_idle_stats[8] = {};
/* f226: [0]=opp_idx, [1]=bw_idx, [2]=mhz, [3]=vote_err */
extern "C" volatile uint32_t native_gpu_opp_info[4] = {};
/* PERIDOT_F294_STANDBY_POWER: PM telemetry exported to PeridotUsbSerial [g]/[k] */
extern "C" volatile uint32_t peridot_pm_stats[16] = {};
/* PERIDOT_F296_THERMAL_SCHED: per-cluster CPU utilization [0..2]=d0/d1/d2 %, [3]=gpu submits/s */
extern "C" volatile uint32_t peridot_sched_util[4] = {};
extern "C" volatile uint32_t peridot_orient_boost_active = 0u; /* PERIDOT_F371_X4_BOOST */
extern "C" void *processor_array[] __attribute__((weak_import));
extern "C" unsigned int processor_count __attribute__((weak_import));
extern "C" void processor_cpu_load_info(void *processor, uint32_t ticks[4]) __attribute__((weak_import));
extern "C" void peridot_thermal_sample(void) __attribute__((weak_import));
extern "C" int peridot_thermal_get_snapshot(PeridotThermalSnapshot *out) __attribute__((weak_import));
extern "C" volatile uint32_t peridot_display_off __attribute__((weak_import));
extern "C" volatile uint32_t native_hid_prx_mode __attribute__((weak_import));
extern "C" volatile int32_t native_battery_stats[16] __attribute__((weak_import));
extern "C" volatile uint32_t native_touch_seq __attribute__((weak_import));
extern "C" volatile uint32_t native_touch_count __attribute__((weak_import));
extern "C" volatile uint32_t native_audio_dsp_stats[16] __attribute__((weak_import));
/* PERIDOT_F303_AUDIO_ACTIVE_PSCI_PROBE: accurate CoreAudio IO active flag + read-only PSCI probe */
extern "C" volatile int32_t native_audio_stats[16] __attribute__((weak_import));
extern "C" volatile uint32_t native_bt_stats[16] __attribute__((weak)); /* PERIDOT_F358_AUDIO_RT_DVFS */
extern "C" volatile uint32_t peridot_psci_info[2];
volatile uint32_t peridot_psci_info[2]; /* [0]=PSCI_VERSION, [1]=PSCI_FEATURES(CPU_SUSPEND) */
/* PERIDOT_F305_CPU_HOTPLUG: standby big-core (CPU3..7) PSCI_CPU_OFF / wake PSCI_CPU_ON (all __bss) */
extern "C" int peridot_cpu_set_online(int cpu_id, int online) __attribute__((weak_import));
extern "C" volatile uint32_t peridot_cpu_hp_stats[6];
volatile uint32_t peridot_cpu_hp_stats[6]; /* [0]=en [1]=offMask [2]=offCycles [3]=onCycles [4]=lastOffRc [5]=lastOnRc */
static volatile uint32_t g_pm_cpu_hp_en;
static volatile uint32_t g_pm_cpu_off_mask;
extern "C" bool native_adreno_fences(uint32_t *submitted, uint32_t *retired) __attribute__((weak_import));
extern "C" bool native_adreno_exec_if_idle(bool (*fn)(void *), void *ctx) __attribute__((weak_import));

extern "C" {
extern volatile uint32_t native_adreno_pool_mib;
extern volatile uint32_t native_adreno_pool_status;
extern volatile uint32_t native_adreno_pool_wc;
extern volatile uint32_t native_adreno_pool_chunks;
extern volatile uint32_t native_adreno_pool_stats[8];
}
static volatile uint32_t g_gpu_irq_seq = 0;
static volatile uint32_t g_gpu_irq_empty_streak = 0;
static bool g_gpu_irq_attached = false;
static uint32_t g_gpu_pause_us = 8000u; /* phase3c5: restored 8000u matching smooth D17AP f529 (race closed) */

static volatile uint32_t g_peridot_gpu_ran = 0;

struct MmioWin { volatile uint8_t *base; size_t bytes; };

struct PeridotPlacementTag {};
inline void *operator new(size_t, void *p, PeridotPlacementTag) noexcept { return p; }

/* Persistent device-lifetime state for Stage 6 & 7 (heap-allocated to keep __DATA small) */
struct PeridotGpuState {
    NativeAdrenoGmuContext gmu_ctx;
    NativeAdrenoGpuContext gpu_ctx;
    NativeAdrenoGmuPlatform gmu_plat;
    ShengGmuDevice gmu_dev{};
    AdrenoHfiStartupConfig startup{};
    NativeAdrenoRing gpu_ring;
    NativeAdrenoCpInit cp_init;
    NativeAdrenoIrq gpu_irq;
    NativeAdrenoTimer gpu_timer;
    NativeAdrenoSubmit gpu_submit;
    NativeAdrenoMemory ib_mem;
    NativeAdrenoMemory zap_meta;
    NativeAdrenoAbiDeviceInfo dev_info{};
    NativeAdrenoRingClock ring_clk{};
    NativeAdrenoTimeIo time_io{};
    MmioWin gmu_time_win{};
    IOService *agx_service = nullptr;
    IOMemoryMap *keep_maps[28]{};
    uint32_t pwrup_stage_buf[GpuPageBytes / 4u]{};
    NativeAdrenoMemory coh_mem;
};
static PeridotGpuState *g_state = nullptr;

static MmioWin g_smmu_win{};
static MmioWin g_gpu_win{};
static NativeAdrenoGmuTime g_gmu_time{};

static inline uint32_t mmio_r32(volatile uint8_t *base, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(base + off);
}
static inline uint64_t mmio_r64(volatile uint8_t *base, uint32_t off) {
    return *reinterpret_cast<volatile uint64_t *>(base + off);
}
static inline void mmio_w32(volatile uint8_t *base, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static uint32_t poll_clear_mask(volatile uint8_t *base, uint32_t off, uint32_t mask, unsigned max_us) {
    for (unsigned i = 0; i < max_us; i += 10) {
        uint32_t v = mmio_r32(base, off);
        if ((v & mask) == 0u) return v;
        IODelay(10);
    }
    return mmio_r32(base, off);
}
static uint32_t poll_set_mask(volatile uint8_t *base, uint32_t off, uint32_t mask, unsigned max_us) {
    for (unsigned i = 0; i < max_us; i += 10) {
        uint32_t v = mmio_r32(base, off);
        if ((v & mask) == mask) return v;
        IODelay(10);
    }
    return mmio_r32(base, off);
}

static IOMemoryMap *map_mmio(uint64_t phys, uint64_t bytes) {
    IODeviceMemory *m = IODeviceMemory::withRange(phys, bytes);
    if (!m) return nullptr;
    IOMemoryMap *map = m->map(kIOMapAnywhere | kIOMapInhibitCache);
    m->release();
    return map;
}
static IOMemoryMap *map_nc_ram(uint64_t phys, uint64_t bytes) {
    IODeviceMemory *m = IODeviceMemory::withRange(phys, bytes);
    if (!m) return nullptr;
    IOMemoryMap *map = m->map(kIOMapAnywhere | kIOMapWriteCombineCache);
    if (!map) map = m->map(kIOMapAnywhere | kIOMapInhibitCache);
    m->release();
    return map;
}

static int smmu_r32(void *c, size_t off, uint32_t *out) {
    auto *w = static_cast<MmioWin *>(c);
    if (!w || !out || (off & 3u) || off + 4u > w->bytes) return 1;
    *out = *reinterpret_cast<volatile uint32_t *>(w->base + off);
    return 0;
}
static int smmu_r64(void *c, size_t off, uint64_t *out) {
    auto *w = static_cast<MmioWin *>(c);
    if (!w || !out || (off & 7u) || off + 8u > w->bytes) return 1;
    *out = *reinterpret_cast<volatile uint64_t *>(w->base + off);
    return 0;
}
static int smmu_w32(void *c, size_t off, uint32_t val) {
    auto *w = static_cast<MmioWin *>(c);
    if (!w || (off & 3u) || off + 4u > w->bytes) return 1;
    *reinterpret_cast<volatile uint32_t *>(w->base + off) = val;
    return 0;
}
static int smmu_w64(void *c, size_t off, uint64_t val) {
    auto *w = static_cast<MmioWin *>(c);
    if (!w || (off & 7u) || off + 8u > w->bytes) return 1;
    *reinterpret_cast<volatile uint64_t *>(w->base + off) = val;
    return 0;
}
static int smmu_bar(void *) {
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

static int gpu_reg_r32(void *c, uint32_t reg_dw, uint32_t *out) {
    auto *w = static_cast<MmioWin *>(c);
    size_t off = static_cast<size_t>(reg_dw) * 4u;
    if (!w || !out || off + 4u > w->bytes) return 1;
    *out = *reinterpret_cast<volatile uint32_t *>(w->base + off);
    return 0;
}
static int gpu_reg_w32(void *c, uint32_t reg_dw, uint32_t val) {
    auto *w = static_cast<MmioWin *>(c);
    size_t off = static_cast<size_t>(reg_dw) * 4u;
    if (!w || off + 4u > w->bytes) return 1;
    *reinterpret_cast<volatile uint32_t *>(w->base + off) = val;
    return 0;
}
static int gpu_reg_bar(void *) {
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}
static int nc_publish(void *, const volatile uint32_t *, size_t) {
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}
static int nc_acquire(void *, volatile uint32_t *, size_t) {
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}
static uint64_t ring_now_us(void *) {
    uint64_t us = 0;
    NativeAdrenoKernelTime::now_us(nullptr, &us);
    return us;
}
static void peridot_gpu_irq(void *ctx) {
    auto *irq = static_cast<NativeAdrenoIrq *>(ctx);
    __atomic_fetch_add(&native_gpu_irq[1], 1u, __ATOMIC_RELAXED);
    if (!irq) return;
    NativeAdrenoIrqResult res{};
    IOReturn rc = irq->handle(&res);
    if (rc == kIOReturnSuccess && res.status != 0u) {
        g_gpu_irq_empty_streak = 0u;
        __atomic_fetch_add(&native_gpu_irq[2], 1u, __ATOMIC_RELAXED);
        native_gpu_irq[3] = res.status;
    } else {
        __atomic_fetch_add(&native_gpu_irq[4], 1u, __ATOMIC_RELAXED);
        uint32_t streak = __atomic_add_fetch(&g_gpu_irq_empty_streak, 1u, __ATOMIC_RELAXED);
        if (streak > 64u && g_gpu_win.base) {
            /* Mask A7XX RBBM_INT_0_MASK (dword 0x38) to prevent level-IRQ storm */
            *reinterpret_cast<volatile uint32_t *>(g_gpu_win.base + 0x38u * 4u) = 0u;
            __asm__ volatile("dsb sy" ::: "memory");
            native_gpu_irq[0] = 4u;
            g_gpu_irq_attached = false;
        }
    }
    __atomic_fetch_add(&g_gpu_irq_seq, 1u, __ATOMIC_RELEASE);
    thread_wakeup_prim(const_cast<uint32_t *>(&g_gpu_irq_seq), 0 /*FALSE*/, 0 /*THREAD_AWAKENED*/);
}

extern "C" uint32_t peridot_gpu_irq_seq_snap(void) {
    return __atomic_load_n(&g_gpu_irq_seq, __ATOMIC_ACQUIRE);
}

extern "C" int peridot_gpu_idle_wait(uint32_t seen_seq, uint32_t want_fence) {
    auto done = [&]() -> bool {
        if (__atomic_load_n(&g_gpu_irq_seq, __ATOMIC_ACQUIRE) != seen_seq) return true;
        if (want_fence != 0u && g_state != nullptr &&
            static_cast<int32_t>(g_state->gpu_ring.readHardwareRetired() - want_fence) >= 0) {
            return true;
        }
        return false;
    };
    if (done()) return 0;
    if (ml_get_interrupts_enabled() &&
        !ml_at_interrupt_context() &&
        get_preemption_level() == 0) {
        __atomic_fetch_add(&native_gpu_idle_stats[0], 1u, __ATOMIC_RELAXED);
        for (unsigned spin = 0; spin < 2u; ++spin) {
            if (done()) {
                __atomic_fetch_add(&native_gpu_idle_stats[4], 1u, __ATOMIC_RELAXED);
                return 0;
            }
            IODelay(10);
            __atomic_fetch_add(&native_gpu_idle_stats[5], 1u, __ATOMIC_RELAXED);
        }
        uint32_t wait_us = g_gpu_irq_attached ? g_gpu_pause_us : 250u;
        (void)assert_wait_timeout(const_cast<uint32_t *>(&g_gpu_irq_seq), 0, wait_us, 1000u);
        if (done()) {
            thread_wakeup_prim(const_cast<uint32_t *>(&g_gpu_irq_seq), 0 /*FALSE*/, 0 /*THREAD_AWAKENED*/);
        }
        int wr = thread_block(nullptr);
        if (wr == 1) {
            __atomic_fetch_add(&native_gpu_idle_stats[2], 1u, __ATOMIC_RELAXED);
        }
        return 0;
    }
    __atomic_fetch_add(&native_gpu_idle_stats[1], 1u, __ATOMIC_RELAXED);
    IODelay(20);
    return 0;
}

static int ring_idle_us(void *) {
    const uint32_t seen = __atomic_load_n(&g_gpu_irq_seq, __ATOMIC_ACQUIRE);
    const uint32_t last = g_state ? g_state->gpu_ring.lastSubmitted() : 0u;
    return peridot_gpu_idle_wait(seen, last);
}
static int hfi_wait_100us(void *) {
    IODelay(100);
    return 0;
}

static int gmu_time_r32(void *c, uint32_t byte_off, uint32_t *out) {
    auto *w = static_cast<MmioWin *>(c);
    if (!w || !out || (byte_off & 3u) || byte_off + 4u > w->bytes) return 1;
    *out = *reinterpret_cast<volatile uint32_t *>(w->base + byte_off);
    return 0;
}

static inline void gpu_w32(volatile uint8_t *base, uint32_t reg_dw, uint32_t val) {
    mmio_w32(base, reg_dw * 4u, val);
}
static inline void gpu_w64(volatile uint8_t *base, uint32_t reg_dw, uint64_t val) {
    mmio_w32(base, reg_dw * 4u, static_cast<uint32_t>(val));
    mmio_w32(base, (reg_dw + 1u) * 4u, static_cast<uint32_t>(val >> 32));
}
static inline uint32_t gpu_r32(volatile uint8_t *base, uint32_t reg_dw) {
    return mmio_r32(base, reg_dw * 4u);
}

static int64_t qcom_scm_smc64(uint32_t svc, uint32_t cmd, uint32_t arginfo,
                              uint64_t arg0, uint64_t arg1, uint64_t arg2,
                              uint64_t *res1) {
    /* ARM_SMCCC_STD_CALL(0) | ARM_SMCCC_SMC_64(1) | ARM_SMCCC_OWNER_SIP(2) */
    const uint64_t fn_id = 0x42000000ULL |
                           ((static_cast<uint64_t>(svc) & 0xffULL) << 8) |
                           (static_cast<uint64_t>(cmd) & 0xffULL);
    for (int busy = 0; busy < 10; ++busy) {
        uint64_t a0 = fn_id;
        uint64_t a6 = 0;
        int64_t ret = -1;
        uint64_t r1 = 0;
        for (int intr = 0; intr < 64; ++intr) {
            register uint64_t x0 __asm__("x0") = a0;
            register uint64_t x1 __asm__("x1") = arginfo;
            register uint64_t x2 __asm__("x2") = arg0;
            register uint64_t x3 __asm__("x3") = arg1;
            register uint64_t x4 __asm__("x4") = arg2;
            register uint64_t x5 __asm__("x5") = 0;
            register uint64_t x6 __asm__("x6") = a6;
            register uint64_t x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x6)
                             : "r"(x4), "r"(x5), "r"(x7)
                             : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            ret = static_cast<int64_t>(x0);
            r1 = x1;
            a6 = x6;
            if (ret == 1) { /* QCOM_SCM_INTERRUPTED */
                a0 = 1ULL;
                continue;
            }
            break;
        }
        if (ret == -12) { /* QCOM_SCM_V2_EBUSY */
            IOSleep(30);
            continue;
        }
        if (res1) *res1 = r1;
        return ret;
    }
    return -12;
}

extern "C" void native_hid_hud_set_line(unsigned idx, const char *text, uint32_t bgraColor) __attribute__((weak_import));
extern "C" int gpu_hud_snprintf_z(char *, size_t, const char *, ...) __asm("_snprintf");

static bool peridot_load_zap_shader(volatile uint8_t *gpu_base, NativeAdrenoRing &ring,
                                    const NativeAdrenoRingClock &rclk) {
    /* Official peridot_orig.dtb: gpu_microcode_region@9899a000 { reg = <0x0 0x9899a000 0x0 0x2000>; } */
    constexpr uint64_t kZapRegionPhys = 0x9899a000ULL;
    constexpr uint64_t kZapRegionSize = 0x2000ULL;
    constexpr uint32_t kGpuPasId      = 13u;

    const uint8_t *zap = native_adreno_zap_image;
    const uint64_t zap_sz = reinterpret_cast<uintptr_t>(&native_adreno_zap_image_size)
                                ? native_adreno_zap_image_size : 0u;
    if (!reinterpret_cast<uintptr_t>(zap) || zap_sz < 64u ||
        zap[0] != 0x7fu || zap[1] != 'E' || zap[2] != 'L' || zap[3] != 'F') {
        IOLog("peridot-gpu: s8 zap invalid image sz=%llu\n", static_cast<unsigned long long>(zap_sz));
        return false;
    }

    auto rd16 = [zap](size_t o) -> uint16_t {
        return static_cast<uint16_t>(zap[o] | (static_cast<uint16_t>(zap[o + 1]) << 8));
    };
    auto rd32 = [zap](size_t o) -> uint32_t {
        return static_cast<uint32_t>(zap[o]) |
               (static_cast<uint32_t>(zap[o + 1]) << 8) |
               (static_cast<uint32_t>(zap[o + 2]) << 16) |
               (static_cast<uint32_t>(zap[o + 3]) << 24);
    };

    const uint32_t phoff = rd32(28);
    const uint16_t phentsz = rd16(42);
    const uint16_t phnum = rd16(44);
    if (phentsz != 32u || phnum < 2u || static_cast<uint64_t>(phoff) + static_cast<uint64_t>(phnum) * 32u > zap_sz) {
        IOLog("peridot-gpu: s8 zap bad phdr off=%u sz=%u num=%u\n", phoff, phentsz, phnum);
        return false;
    }

    uint32_t hdr_sz = 0, hash_off = 0, hash_sz = 0;
    uint32_t load_off = 0, load_filesz = 0, load_memsz = 0;
    for (uint16_t i = 0; i < phnum; ++i) {
        const size_t o = phoff + static_cast<size_t>(i) * 32u;
        const uint32_t p_type   = rd32(o + 0);
        const uint32_t p_offset = rd32(o + 4);
        const uint32_t p_filesz = rd32(o + 16);
        const uint32_t p_memsz  = rd32(o + 20);
        const uint32_t p_flags  = rd32(o + 24);
        if (i == 0) {
            hdr_sz = p_filesz;
        } else if ((p_flags & (7u << 24)) == (2u << 24)) { /* QCOM_MDT_TYPE_HASH */
            hash_off = p_offset;
            hash_sz  = p_filesz;
        } else if (p_type == 1u && p_memsz > 0u) {
            load_off    = p_offset;
            load_filesz = p_filesz;
            load_memsz  = p_memsz;
        }
    }
    if (!hdr_sz || !hash_sz || !load_filesz ||
        static_cast<uint64_t>(hdr_sz) + hash_sz > GpuPageBytes ||
        static_cast<uint64_t>(hash_off) + hash_sz > zap_sz ||
        static_cast<uint64_t>(load_off) + load_filesz > zap_sz) {
        IOLog("peridot-gpu: s8 zap bad segs hdr=%u hash=%u@0x%x load=%u@0x%x\n",
              hdr_sz, hash_sz, hash_off, load_filesz, load_off);
        return false;
    }

    /* Stage metadata (PH[0] + HASH) in 4K-aligned non-cacheable physical memory (zero cache aliases) */
    if (g_state->zap_meta.allocate(GpuPageBytes, 40u, true, GpuPageBytes) != kIOReturnSuccess) {
        IOLog("peridot-gpu: s8 zap meta alloc fail\n");
        return false;
    }
    (void)g_state->zap_meta.publishForDevice(0, GpuPageBytes, false);
    const uint64_t meta_phys = g_state->zap_meta.spans()[0].physical;
    IOMemoryMap *meta_nc = map_nc_ram(meta_phys, GpuPageBytes);
    if (!meta_nc) {
        IOLog("peridot-gpu: s8 zap meta nc map fail\n");
        return false;
    }
    g_state->keep_maps[20] = meta_nc;
    volatile uint8_t *mdst = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(meta_nc->getVirtualAddress()));
    for (size_t i = 0; i < GpuPageBytes; ++i) mdst[i] = 0;
    for (uint32_t i = 0; i < hdr_sz; ++i) mdst[i] = zap[i];
    for (uint32_t i = 0; i < hash_sz; ++i) mdst[hdr_sz + i] = zap[hash_off + i];
    __asm__ volatile("dsb sy" ::: "memory");

    /* Step 1: PAS_INIT_IMAGE (svc=2, cmd=1, arginfo=QCOM_SCM_ARGS(2, VAL, RW)=0x82) */
    uint64_t r_init = 0, r_mem = 0, r_auth = 0;
    int64_t s_init = qcom_scm_smc64(2u, 1u, 0x82u, kGpuPasId, meta_phys, 0u, &r_init);

    /* Step 2: PAS_MEM_SETUP (svc=2, cmd=2, arginfo=QCOM_SCM_ARGS(3)=0x03) */
    const uint64_t reloc_size = (static_cast<uint64_t>(load_memsz) + 0xfffULL) & ~0xfffULL;
    int64_t s_mem = -1;
    if (s_init == 0 && r_init == 0) {
        s_mem = qcom_scm_smc64(2u, 2u, 0x03u, kGpuPasId, kZapRegionPhys, reloc_size, &r_mem);
    }

    /* Step 3: Copy LOAD segment into reserved region 0x9899a000 (reloc offset = 0) */
    int64_t s_auth = -1;
    if (s_mem == 0 && r_mem == 0) {
        IOMemoryMap *zap_nc = map_nc_ram(kZapRegionPhys, kZapRegionSize);
        if (zap_nc) {
            volatile uint8_t *zdst = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(zap_nc->getVirtualAddress()));
            for (uint64_t i = 0; i < reloc_size; ++i) zdst[i] = 0;
            for (uint32_t i = 0; i < load_filesz; ++i) zdst[i] = zap[load_off + i];
            __asm__ volatile("dsb sy" ::: "memory");
            zap_nc->release();
            /* Step 4: PAS_AUTH_AND_RESET (svc=2, cmd=5, arginfo=QCOM_SCM_ARGS(1)=0x01) */
            s_auth = qcom_scm_smc64(2u, 5u, 0x01u, kGpuPasId, 0u, 0u, &r_auth);
        }
    }

    /* Step 5: Emit CP_SET_SECURE_MODE(0) (opcode 0x66) to drop GPU out of secure trust mode */
    uint32_t trust_pre = gpu_r32(gpu_base, A740_RBBM_SECVID_TRUST_CNTL);
    uint32_t sec_fence = 0, sec_obs = 0;
    NativeAdrenoRingFence sec_w = NativeAdrenoRingFenceArgument;
    if (s_auth == 0 && r_auth == 0) {
        uint32_t hdr = 0;
        if (AdrenoPM4Type7(/*CP_SET_SECURE_MODE=*/0x66u, 1u, &hdr) == AdrenoPM4Success) {
            uint32_t pkt[2] = {hdr, 0u};
            if (ring.submit(pkt, 2u, &sec_fence) == kIOReturnSuccess) {
                sec_w = ring.wait(sec_fence, &rclk, 500000u, &sec_obs);
            }
        }
    }
    uint32_t trust_post = gpu_r32(gpu_base, A740_RBBM_SECVID_TRUST_CNTL);
    IOLog("peridot-gpu: s8 zap init=%lld/%llu mem=%lld/%llu auth=%lld/%llu sec=%d(f=%u/%u) trust=0x%x->0x%x\n",
          static_cast<long long>(s_init), static_cast<unsigned long long>(r_init),
          static_cast<long long>(s_mem),  static_cast<unsigned long long>(r_mem),
          static_cast<long long>(s_auth), static_cast<unsigned long long>(r_auth),
          static_cast<int>(sec_w), sec_fence, sec_obs, trust_pre, trust_post);
    {
        char zbuf[96];
        bool zok = (s_auth == 0 && r_auth == 0 && trust_post == 0u);
        gpu_hud_snprintf_z(zbuf, sizeof(zbuf), "S8a ZAP: i=%lld/%llu m=%lld/%llu a=%lld/%llu sec=%d tr=%x->%x",
                           static_cast<long long>(s_init), static_cast<unsigned long long>(r_init),
                           static_cast<long long>(s_mem),  static_cast<unsigned long long>(r_mem),
                           static_cast<long long>(s_auth), static_cast<unsigned long long>(r_auth),
                           static_cast<int>(sec_w), trust_pre, trust_post);
        if (native_hid_hud_set_line) native_hid_hud_set_line(8, zbuf, zok ? 0xFF40FF60u : 0xFFFFE040u);
    }
    return (s_auth == 0 && r_auth == 0 && trust_post == 0u);
}

extern "C" void native_hid_hud_set_line(unsigned idx, const char *text, uint32_t bgraColor) __attribute__((weak_import));
extern "C" int gpu_hud_snprintf(char *, size_t, const char *, ...) __asm("_snprintf");

namespace {
constexpr uint32_t kGpuHudCyan  = 0xFF00D8FFu;
constexpr uint32_t kGpuHudGreen = 0xFF40FF60u;
constexpr uint32_t kGpuHudYel   = 0xFFFFE040u;
constexpr uint32_t kGpuHudRed   = 0xFFFF5040u;
constexpr uint32_t kGpuHudGray  = 0xFF9098A8u;

static inline void gpu_hud_set(unsigned idx, uint32_t color, const char *text) {
    if (native_hid_hud_set_line) native_hid_hud_set_line(idx, text, color);
}
} // namespace

/* ---- f197: SM8635 EPSS CPUFreq + L3 Boost (verified from stock peridot.dts:13356,14756) ---- */
namespace {
constexpr uint64_t kEpssDomainBase[3] = {0x17d91000ULL, 0x17d92000ULL, 0x17d93000ULL};
constexpr unsigned kEpssDomainCpus[3] = {3u, 4u, 1u}; /* A520 x3, A720 x4, X4 x1 */
/* f220: 0 = no cap. epss_pick_level() then returns the highest non-turbo LUT
 * entry for each domain (device log f219: d1 max=2803MHz, d2 max=2918MHz).
 * f219 and earlier capped this at 2400/2600, which voted the A720 cluster to
 * 2361MHz while the hardware was already running at 2803MHz before our vote. */
constexpr uint32_t kEpssCapKHz[3]     = {0u, 0u, 0u};
constexpr uint64_t kEpssL3Base        = 0x17d90000ULL;
constexpr uint32_t kEpssL3CapKHz      = 1600000u;
constexpr uint64_t kEpssWinSize       = 0x1000ULL;
constexpr uint32_t kEpssRegEnable     = 0x0u;
constexpr uint32_t kEpssRegDomainSt   = 0x20u;
constexpr uint32_t kEpssRegL3Vote     = 0x90u;
constexpr uint32_t kEpssRegDcvsCtrl   = 0xb0u;
constexpr uint32_t kEpssRegFreqLut    = 0x100u;
constexpr uint32_t kEpssRegPerfState  = 0x320u;
constexpr unsigned kEpssLutEntries    = 40u;
constexpr uint32_t kEpssXoKHz         = 19200u;
constexpr uint32_t kEpssGpllHalfKHz   = 300000u;

struct EpssWin {
    IOMemoryMap *map;
    uintptr_t va;
    uint32_t enabled;
    uint32_t rows;
    uint32_t preKHz;
    int32_t voted;
    uint32_t votedKHz;
    uint32_t maxNonTurboKHz;
    int32_t activeLvl;
    uint32_t activeKHz;
    int32_t idleLvl;
    uint32_t idleKHz;
    int32_t standbyLvl;
    uint32_t standbyKHz;
};
constexpr uint32_t kEpssIdleCapKHz[3] = {1190400u, 1324800u, 1363200u};
constexpr uint32_t kEpssL3IdleCapKHz  = 806400u;
EpssWin g_epss_dom[3]{};
EpssWin g_epss_l3{};
uint32_t g_epss_mode = 0;
uint32_t g_epss_inited = 0;

static inline uint32_t epss_r32(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(base + off);
}
static inline void epss_w32(uintptr_t base, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}
static inline uint32_t epss_lut_khz(uint32_t row) {
    return (row >> 30) ? (kEpssXoKHz * (row & 0xffu)) : kEpssGpllHalfKHz;
}
static int32_t epss_pick_level(uintptr_t va, bool skip_turbo, uint32_t cap_khz,
                               uint32_t *out_khz, uint32_t *out_rows, uint32_t *out_max_khz) {
    int32_t best = -1;
    uint32_t best_khz = 0, prev_khz = 0, rows = 0, max_khz = 0;
    for (unsigned i = 0; i < kEpssLutEntries; ++i) {
        uint32_t row = epss_r32(va, kEpssRegFreqLut + i * 4u);
        uint32_t khz = epss_lut_khz(row);
        if (i > 0u && khz == prev_khz) break;
        rows = i + 1u;
        prev_khz = khz;
        if (skip_turbo && (((row >> 16) & 7u) == 1u)) continue;
        if (khz > max_khz) max_khz = khz;
        if (cap_khz && khz > cap_khz) continue;
        if (khz >= best_khz) {
            best = static_cast<int32_t>(i);
            best_khz = khz;
        }
    }
    if (out_khz) *out_khz = best_khz;
    if (out_rows) *out_rows = rows;
    if (out_max_khz) *out_max_khz = max_khz;
    return best;
}
static bool epss_map(EpssWin &w, uint64_t phys) {
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, kEpssWinSize);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0u;
    w.voted = -1;
    return w.va != 0u;
}
static void peridot_cpufreq_init(void) {
    if (g_epss_inited) return;
    g_epss_inited = 1;
    uint32_t mode = 3u; /* default: vote safe non-turbo caps; pass peridot-cpufreq=0 to disable, =1 for read-only */
    (void)PE_parse_boot_argn("peridot-cpufreq", &mode, sizeof(mode));
    /* f220: optional runtime cap in kHz applied to every domain (0 = per-domain default). */
    uint32_t cap_override = 0u;
    (void)PE_parse_boot_argn("peridot-cpufreq-cap", &cap_override, sizeof(cap_override));
    g_epss_mode = mode;
    if (mode == 0u) return;

    for (unsigned d = 0; d < 3u; ++d) {
        EpssWin &w = g_epss_dom[d];
        if (!epss_map(w, kEpssDomainBase[d])) continue;
        w.enabled = epss_r32(w.va, kEpssRegEnable) & 1u;
        w.preKHz = (epss_r32(w.va, kEpssRegDomainSt) & 0xffu) * kEpssXoKHz;
        uint32_t pick_khz = 0, rows = 0, max_khz = 0;
        const uint32_t cap_khz = cap_override ? cap_override : kEpssCapKHz[d];
        int32_t lvl = epss_pick_level(w.va, true, cap_khz, &pick_khz, &rows, &max_khz);
        w.rows = rows;
        w.maxNonTurboKHz = max_khz;
        w.activeLvl = lvl;
        w.activeKHz = pick_khz;
        uint32_t idle_khz = 0;
        int32_t ilvl = epss_pick_level(w.va, true, kEpssIdleCapKHz[d], &idle_khz, nullptr, nullptr);
        if (ilvl < 0) { ilvl = 0; idle_khz = epss_lut_khz(epss_r32(w.va, kEpssRegFreqLut)); }
        w.idleLvl = ilvl;
        w.idleKHz = idle_khz;
        w.standbyLvl = 0;
        w.standbyKHz = epss_lut_khz(epss_r32(w.va, kEpssRegFreqLut));
        if (mode >= 2u && w.enabled == 1u && rows >= 2u && lvl >= 0 && pick_khz >= 500000u && pick_khz <= 3200000u) {
            epss_w32(w.va, kEpssRegPerfState, static_cast<uint32_t>(lvl));
            if (epss_r32(w.va, kEpssRegDcvsCtrl) & 1u) {
                for (unsigned c = 1u; c < kEpssDomainCpus[d]; ++c) {
                    epss_w32(w.va, kEpssRegPerfState + c * 4u, static_cast<uint32_t>(lvl));
                }
            }
            w.voted = lvl;
            w.votedKHz = pick_khz;
        }
        IOLog("peridot-cpufreq: d%u en=%u rows=%u pre=%uMHz max=%uMHz voted=%d@%uMHz cur=%uMHz\n",
              d, w.enabled, w.rows, w.preKHz / 1000u, w.maxNonTurboKHz / 1000u,
              w.voted, w.votedKHz / 1000u,
              ((epss_r32(w.va, kEpssRegDomainSt) & 0xffu) * kEpssXoKHz) / 1000u);
    }

    if (epss_map(g_epss_l3, kEpssL3Base)) {
        g_epss_l3.enabled = epss_r32(g_epss_l3.va, kEpssRegEnable) & 1u;
        uint32_t l3_khz = 0, l3_rows = 0, l3_max = 0;
        int32_t lvl = epss_pick_level(g_epss_l3.va, false, kEpssL3CapKHz, &l3_khz, &l3_rows, &l3_max);
        g_epss_l3.rows = l3_rows;
        g_epss_l3.maxNonTurboKHz = l3_max;
        g_epss_l3.activeLvl = lvl;
        g_epss_l3.activeKHz = l3_khz;
        uint32_t l3_idle_khz = 0;
        int32_t l3_ilvl = epss_pick_level(g_epss_l3.va, false, kEpssL3IdleCapKHz, &l3_idle_khz, nullptr, nullptr);
        if (l3_ilvl < 0) { l3_ilvl = 0; l3_idle_khz = epss_lut_khz(epss_r32(g_epss_l3.va, kEpssRegFreqLut)); }
        g_epss_l3.idleLvl = l3_ilvl;
        g_epss_l3.idleKHz = l3_idle_khz;
        g_epss_l3.standbyLvl = 0;
        g_epss_l3.standbyKHz = epss_lut_khz(epss_r32(g_epss_l3.va, kEpssRegFreqLut));
        if (mode >= 2u && g_epss_l3.enabled == 1u && l3_rows >= 2u && lvl >= 0 && l3_khz >= 300000u && l3_khz <= 2400000u) {
            epss_w32(g_epss_l3.va, kEpssRegL3Vote, static_cast<uint32_t>(lvl));
            g_epss_l3.voted = lvl;
            g_epss_l3.votedKHz = l3_khz;
        }
        IOLog("peridot-cpufreq: L3 en=%u rows=%u max=%uMHz voted=%d@%uMHz\n",
              g_epss_l3.enabled, g_epss_l3.rows, g_epss_l3.maxNonTurboKHz / 1000u,
              g_epss_l3.voted, g_epss_l3.votedKHz / 1000u);
    }
}

/* ---- f294+f296 (PERIDOT_F294_STANDBY_POWER / PERIDOT_F296_THERMAL_SCHED):
 * Stock-aligned Peridot SM8635 3+4+1 Load-Based EPSS DVFS + TSENS Thermal Mitigation +
 * Dynamic GPU OPP/BW + Modern Standby (IOMFB setPowerState) Unified SoC Scheduler ---- */
enum PeridotPmState : uint32_t {
    kPmStandby = 0u, /* Screen off: min CPU EPSS LUT + min safe GPU OPP1/BW1 */
    kPmIdle    = 1u, /* Screen on, low load / static screen */
    kPmActive  = 2u, /* Screen on, active load / touch / powerkey wake */
};

/* Stock Peridot SM8635 (init.kernel.post_boot-cliffs_default_3_4_1.sh) frequency curves (kHz) */
static constexpr uint32_t kStockMinKHz[3]      = {  595200u,  633600u,  633600u };
static constexpr uint32_t kStockMidLowKHz[3]   = {  902400u, 1056000u, 1094400u };
static constexpr uint32_t kStockHispeedKHz[3]  = { 1113600u, 1190400u, 1459200u };
static constexpr uint32_t kStockHighKHz[3]     = { 1593600u, 1900800u, 2112000u };
static constexpr uint32_t kStockFmaxCapKHz[3]  = { 2016000u, 2611200u, 2803200u };
static constexpr uint32_t kStockPwrKeyKHz[3]   = { 1804800u, 2572800u, 2457600u };
static constexpr uint32_t kStockInputBoost[3]  = { 1593600u, 1900800u, 2112000u };

static volatile uint32_t g_pm_enabled = 1u;
static volatile uint32_t g_pm_gpu_enabled = 1u;
static volatile uint32_t g_pm_started = 0u;
static volatile uint32_t g_pm_state = kPmActive;
static volatile uint32_t g_pm_cpu_state = kPmActive;
static volatile uint32_t g_pm_gpu_state = kPmActive;
static volatile uint32_t g_pm_wake_seq = 0u;
static volatile uint64_t g_pm_last_act_ms = 0ULL;
static volatile uint64_t g_pm_last_gpu_ms = 0ULL;
static volatile uint64_t g_pm_touch_boost_until = 0ULL;
static volatile uint64_t g_pm_orient_boost_until = 0ULL;
static volatile uint64_t g_pm_pwrkey_boost_until = 0ULL;
static volatile uint64_t g_pm_disp_off_ms = 0ULL;
static uint32_t g_pm_gpu_active_opp = 11u;
static uint32_t g_pm_gpu_active_bw  = 6u;
static volatile uint32_t g_pm_gpu_cur_opp    = 11u;
static volatile uint32_t g_pm_gpu_cur_bw     = 6u;
static volatile uint32_t g_pm_gpu_th_opp     = 11u;
static volatile uint32_t g_pm_gpu_th_bw      = 6u;
static volatile uint32_t g_pm_gpu_ready = 0u;
static IOLock *g_pm_hfi_lock = nullptr;

static inline uint64_t pm_now_ms(void) {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

static void epss_vote_domain_khz(unsigned d, uint32_t target_khz, bool force_min) {
    if (g_epss_mode < 2u || d >= 3u) return;
    EpssWin &w = g_epss_dom[d];
    if (!w.va || w.enabled != 1u || w.rows < 2u) return;

    int32_t lvl = 0;
    uint32_t pick_khz = w.standbyKHz;
    if (!force_min) {
        lvl = epss_pick_level(w.va, true, target_khz, &pick_khz, nullptr, nullptr);
        if (lvl < 0) {
            lvl = 0;
            pick_khz = w.standbyKHz;
        }
    }
    if (lvl == w.voted) return;

    epss_w32(w.va, kEpssRegPerfState, static_cast<uint32_t>(lvl));
    if (epss_r32(w.va, kEpssRegDcvsCtrl) & 1u) {
        for (unsigned c = 1u; c < kEpssDomainCpus[d]; ++c) {
            epss_w32(w.va, kEpssRegPerfState + c * 4u, static_cast<uint32_t>(lvl));
        }
    }
    w.voted = lvl;
    w.votedKHz = pick_khz;
}

static void epss_vote_l3_khz(uint32_t target_khz, bool force_min) {
    if (g_epss_mode < 2u) return;
    if (!g_epss_l3.va || g_epss_l3.enabled != 1u || g_epss_l3.rows < 2u) return;

    int32_t lvl = 0;
    uint32_t pick_khz = g_epss_l3.standbyKHz;
    if (!force_min) {
        lvl = epss_pick_level(g_epss_l3.va, false, target_khz, &pick_khz, nullptr, nullptr);
        if (lvl < 0) {
            lvl = 0;
            pick_khz = g_epss_l3.standbyKHz;
        }
    }
    if (lvl == g_epss_l3.voted) return;

    epss_w32(g_epss_l3.va, kEpssRegL3Vote, static_cast<uint32_t>(lvl));
    g_epss_l3.voted = lvl;
    g_epss_l3.votedKHz = pick_khz;
}

struct GpuVoteReqCtx {
    uint32_t want_opp;
    uint32_t want_bw;
    uint32_t logical_state;
};

/* Lock ordering invariant: NativeAdrenoPublish g.lock (outer) -> g_pm_hfi_lock (inner).
 * ONLY invoked when g.lock is held AND GPU ring is 100% drained (submitted == retired). */
static bool pm_hfi_vote_under_gpu_idle_cb(void *arg) {
    const auto *req = static_cast<const GpuVoteReqCtx *>(arg);
    if (!req || !g_state || !g_pm_hfi_lock) return false;

    IOLockLock(g_pm_hfi_lock);
    const uint32_t cur_opp = __atomic_load_n(&g_pm_gpu_cur_opp, __ATOMIC_ACQUIRE);
    const uint32_t cur_bw  = __atomic_load_n(&g_pm_gpu_cur_bw,  __ATOMIC_ACQUIRE);
    if (req->want_opp == cur_opp && req->want_bw == cur_bw) {
        __atomic_store_n(&g_pm_gpu_state, req->logical_state, __ATOMIC_RELEASE);
        IOLockUnlock(g_pm_hfi_lock);
        return true;
    }

    uint32_t vote_req[3] = {1u, req->want_opp, req->want_bw};
    uint32_t vote_rep[16]{};
    size_t vote_rep_words = 0;
    uint32_t vote_fw_err = 0;
    AdrenoHfiStatus st = AdrenoHfiExchange(&g_state->gmu_dev.hfi, /*HFI_H2F_MSG_GX_BW_PERF_VOTE=*/30u,
                                           vote_req, 3u, 5000u, hfi_wait_100us,
                                           vote_rep, 16u, &vote_rep_words, &vote_fw_err);
    const bool ok = (static_cast<int>(st) == 0 && vote_fw_err == 0u);
    if (ok) {
        __atomic_store_n(&g_pm_gpu_cur_opp, req->want_opp, __ATOMIC_RELEASE);
        __atomic_store_n(&g_pm_gpu_cur_bw,  req->want_bw,  __ATOMIC_RELEASE);
        __atomic_store_n(&g_pm_gpu_state,   req->logical_state, __ATOMIC_RELEASE);
        native_gpu_opp_info[0] = req->want_opp;
        native_gpu_opp_info[1] = req->want_bw;
        native_gpu_opp_info[2] = (req->want_opp < SHENG_GPU_OPPS) ? static_cast<uint32_t>(sheng_gpu_opps[req->want_opp].hz / 1000000ULL) : 0u;
        native_gpu_opp_info[3] = 0u;
        __atomic_fetch_add(&peridot_pm_stats[5], 1u, __ATOMIC_RELAXED);
    } else {
        native_gpu_opp_info[3] = vote_fw_err ? vote_fw_err : static_cast<uint32_t>(st);
        __atomic_fetch_add(&peridot_pm_stats[6], 1u, __ATOMIC_RELAXED);
    }
    IOLockUnlock(g_pm_hfi_lock);
    return ok;
}

static bool pm_apply_gpu_opp_bw(uint32_t want_opp, uint32_t want_bw, uint32_t logical_state, bool caller_holds_gpu_idle_lock = false) {
    if (!__atomic_load_n(&g_pm_gpu_enabled, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&g_pm_gpu_ready, __ATOMIC_ACQUIRE) ||
        !g_state || !g_pm_hfi_lock) {
        return false;
    }
    if (want_opp < 1u) want_opp = 1u;
    if (want_opp > g_pm_gpu_active_opp) want_opp = g_pm_gpu_active_opp;
    if (want_bw < 1u) want_bw = 1u;
    if (want_bw > g_pm_gpu_active_bw) want_bw = g_pm_gpu_active_bw;

    if (want_opp == __atomic_load_n(&g_pm_gpu_cur_opp, __ATOMIC_ACQUIRE) &&
        want_bw  == __atomic_load_n(&g_pm_gpu_cur_bw,  __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&g_pm_gpu_state, logical_state, __ATOMIC_RELEASE);
        return true;
    }

    GpuVoteReqCtx ctx{want_opp, want_bw, logical_state};
    if (caller_holds_gpu_idle_lock) {
        return pm_hfi_vote_under_gpu_idle_cb(&ctx);
    }
    if (!native_adreno_exec_if_idle) return false;
    return native_adreno_exec_if_idle(pm_hfi_vote_under_gpu_idle_cb, &ctx);
}

static inline void pm_wake_worker(void) {
    __atomic_fetch_add(&g_pm_wake_seq, 1u, __ATOMIC_RELEASE);
    thread_wakeup_prim(const_cast<uint32_t *>(&g_pm_wake_seq), 0, 0);
}

/* PERIDOT_F358_AUDIO_RT_DVFS: XNU 100ms polling + RT thread migration across 4x A720 cores
 * previously trapped d1 (A720) at 1190 MHz and d2 (X4) at 1094 MHz during AirPods Pro 3
 * head-tracking spatial audio, causing audiomxd HAL_client_IO_duration=4.78ms > 4.817ms budget
 * SafetyViolationOccurred overloads. Lower ramp thresholds & raise mid-load A720/X4 floors
 * while preserving idle min LUT & TSENS thermal caps. */
static inline uint32_t sched_pick_cluster_khz(unsigned d, uint32_t util_pct) {
    if (util_pct >= 65u) return kStockFmaxCapKHz[d];
    if (util_pct >= 40u) return kStockHighKHz[d];
    if (util_pct >= 20u) return (d == 0u) ? kStockHispeedKHz[0] : (d == 1u ? 1593600u : 1804800u);
    if (util_pct >= 8u)  return kStockMidLowKHz[d];
    return kStockMinKHz[d];
}

struct CpuTickSnap {
    uint32_t busy[8];
    uint32_t total[8];
    bool valid;
};

static void sample_cluster_utils(CpuTickSnap &prev, uint32_t out_util[3]) {
    out_util[0] = out_util[1] = out_util[2] = 0u;
    if (!(&processor_array) || !(&processor_count) || !processor_cpu_load_info) return;
    uint32_t ncpu = processor_count;
    if (ncpu > 8u) ncpu = 8u;
    uint32_t curBusy[8]{}, curTot[8]{};
    uint32_t ucpu[8]{};
    for (uint32_t c = 0u; c < ncpu; ++c) {
        void *pr = processor_array[c];
        if (!pr) continue;
        uint32_t tk[4] = {0u, 0u, 0u, 0u};
        processor_cpu_load_info(pr, tk);
        /* tk[0]=USER, tk[1]=SYSTEM, tk[2]=IDLE, tk[3]=NICE */
        uint32_t busy = tk[0] + tk[1] + tk[3];
        uint32_t tot  = busy + tk[2];
        curBusy[c] = busy;
        curTot[c]  = tot;
        if (prev.valid) {
            uint32_t db = busy - prev.busy[c];
            uint32_t dt = tot  - prev.total[c];
            if (dt > 0u) {
                uint32_t pct = (db * 100u) / dt;
                if (pct > 100u) pct = 100u;
                ucpu[c] = pct;
            }
        }
    }
    for (uint32_t c = 0u; c < 8u; ++c) {
        prev.busy[c]  = curBusy[c];
        prev.total[c] = curTot[c];
    }
    prev.valid = true;

    /* Peridot SM8635 3+4+1 topology: d0=CPU0..2 (A520), d1=CPU3..6 (A720), d2=CPU7 (X4) */
    uint32_t u0 = ucpu[0];
    if (ucpu[1] > u0) u0 = ucpu[1];
    if (ucpu[2] > u0) u0 = ucpu[2];

    uint32_t u1 = ucpu[3];
    if (ucpu[4] > u1) u1 = ucpu[4];
    if (ucpu[5] > u1) u1 = ucpu[5];
    if (ucpu[6] > u1) u1 = ucpu[6];

    uint32_t u2 = ucpu[7];
    out_util[0] = u0;
    out_util[1] = u1;
    out_util[2] = u2;
    peridot_sched_util[0] = u0;
    peridot_sched_util[1] = u1;
    peridot_sched_util[2] = u2;
}

static void pm_worker_thread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "peridot-pm");
    uint32_t lastTouchSeq = (&native_touch_seq) ? native_touch_seq : 0u;
    uint32_t lastGpuSub = 0u, lastGpuRet = 0u;
    if (native_adreno_fences) (void)native_adreno_fences(&lastGpuSub, &lastGpuRet);
    uint64_t lastTickMs = pm_now_ms();
    __atomic_store_n(&g_pm_last_act_ms, lastTickMs, __ATOMIC_RELEASE);
    __atomic_store_n(&g_pm_last_gpu_ms, lastTickMs, __ATOMIC_RELEASE);
    uint64_t accStandbyMs = 0ULL, accIdleMs = 0ULL, accActiveMs = 0ULL;
    CpuTickSnap cpuSnap{};
    uint32_t prevBtBytes = 0u;
    bool prevBtValid = false;
    uint64_t btAudioHoldUntilMs = 0ULL;

    for (;;) {
        const uint32_t seenWake = __atomic_load_n(&g_pm_wake_seq, __ATOMIC_ACQUIRE);
        const uint64_t now = pm_now_ms();
        const uint64_t dt = (now >= lastTickMs) ? (now - lastTickMs) : 0ULL;
        lastTickMs = now;

        /* 1. Sample SM8635 TSENS v2 sensors & update 5-level thermal mitigation caps */
        if (peridot_thermal_sample) peridot_thermal_sample();
        PeridotThermalSnapshot th{};
        bool hasTh = (peridot_thermal_get_snapshot != nullptr) && (peridot_thermal_get_snapshot(&th) != 0);
        if (!hasTh) {
            th.cpu_cap_khz[0] = kStockFmaxCapKHz[0];
            th.cpu_cap_khz[1] = kStockFmaxCapKHz[1];
            th.cpu_cap_khz[2] = kStockFmaxCapKHz[2];
            th.l3_cap_khz     = 1593600u;
            th.gpu_max_opp    = g_pm_gpu_active_opp;
            th.gpu_max_bw     = g_pm_gpu_active_bw;
        }
        __atomic_store_n(&g_pm_gpu_th_opp, th.gpu_max_opp, __ATOMIC_RELEASE);
        __atomic_store_n(&g_pm_gpu_th_bw,  th.gpu_max_bw,  __ATOMIC_RELEASE);

        /* 2. Sample real per-cluster CPU utilization */
        uint32_t util[3] = {0u, 0u, 0u};
        sample_cluster_utils(cpuSnap, util);

        const uint32_t curSt = __atomic_load_n(&g_pm_state, __ATOMIC_ACQUIRE);
        if (curSt == kPmStandby) accStandbyMs += dt;
        else if (curSt == kPmIdle) accIdleMs += dt;
        else accActiveMs += dt;
        peridot_pm_stats[11] = static_cast<uint32_t>(accStandbyMs / 1000ULL);
        peridot_pm_stats[12] = static_cast<uint32_t>(accIdleMs / 1000ULL);
        peridot_pm_stats[13] = static_cast<uint32_t>(accActiveMs / 1000ULL);

        if (!__atomic_load_n(&g_pm_enabled, __ATOMIC_ACQUIRE)) {
            if (curSt != kPmActive) {
                __atomic_store_n(&g_pm_state, kPmActive, __ATOMIC_RELEASE);
                peridot_pm_stats[1] = kPmActive;
            }
            for (unsigned d = 0u; d < 3u; ++d) {
                uint32_t cap = g_epss_dom[d].activeKHz;
                if (cap > th.cpu_cap_khz[d]) cap = th.cpu_cap_khz[d];
                epss_vote_domain_khz(d, cap, false);
            }
            uint32_t l3c = g_epss_l3.activeKHz;
            if (l3c > th.l3_cap_khz) l3c = th.l3_cap_khz;
            epss_vote_l3_khz(l3c, false);
            __atomic_store_n(&g_pm_cpu_state, kPmActive, __ATOMIC_RELEASE);
            (void)pm_apply_gpu_opp_bw(th.gpu_max_opp, th.gpu_max_bw, kPmActive);
            peridot_pm_stats[0] = 0u;
            (void)assert_wait_timeout(const_cast<uint32_t *>(&g_pm_wake_seq), 0, 500u, 1000000u);
            if (__atomic_load_n(&g_pm_wake_seq, __ATOMIC_ACQUIRE) == seenWake) {
                (void)thread_block(nullptr);
            }
            continue;
        }
        peridot_pm_stats[0] = __atomic_load_n(&g_pm_gpu_ready, __ATOMIC_ACQUIRE) ? 2u : 1u;

        /* 3. Observe touch & GPU submission rate */
        if (&native_touch_seq) {
            uint32_t tseq = native_touch_seq;
            if (tseq != lastTouchSeq || (&native_touch_count && native_touch_count > 0u)) {
                lastTouchSeq = tseq;
                __atomic_store_n(&g_pm_last_act_ms, now, __ATOMIC_RELEASE);
                __atomic_store_n(&g_pm_touch_boost_until, now + 450ULL, __ATOMIC_RELEASE);
            }
        }
        bool gpuBusy = false;
        uint32_t gpuSubPerSec = 0u;
        if (native_adreno_fences) {
            uint32_t sub = 0u, ret = 0u;
            if (native_adreno_fences(&sub, &ret)) {
                uint32_t dSub = sub - lastGpuSub;
                lastGpuSub = sub;
                if (dSub > 0u && dt > 0u) {
                    gpuSubPerSec = static_cast<uint32_t>((static_cast<uint64_t>(dSub) * 1000ULL) / dt);
                    __atomic_store_n(&g_pm_last_gpu_ms, now, __ATOMIC_RELEASE);
                    __atomic_store_n(&g_pm_last_act_ms, now, __ATOMIC_RELEASE);
                }
                gpuBusy = (sub != ret);
            }
        }
        peridot_sched_util[3] = gpuSubPerSec;

        bool btAudioActive = false;
        if (&native_bt_stats) {
            const uint32_t curBtBytes = native_bt_stats[8] + native_bt_stats[9];
            if (prevBtValid) {
                const uint32_t dBt = curBtBytes - prevBtBytes;
                if (dBt >= 256u) {
                    btAudioHoldUntilMs = now + 4000ULL;
                }
            }
            prevBtBytes = curBtBytes;
            prevBtValid = true;
            btAudioActive = (now < btAudioHoldUntilMs);
        }
        const bool dispOff = (&peridot_display_off) && (__atomic_load_n(&peridot_display_off, __ATOMIC_ACQUIRE) != 0u);
        /* PERIDOT_F528_CALL_RT_GUARD: keep voice/IVR calls out of standby throttling & CPU offlining */
        const bool audioActive = (&native_audio_stats) && (native_audio_stats[3] != 0);
        const bool inCallActive = audioActive || ((&native_hid_prx_mode) && (__atomic_load_n(&native_hid_prx_mode, __ATOMIC_RELAXED) >= 2u));
        const bool rtAudioActive = btAudioActive || inCallActive;
        if (!dispOff || rtAudioActive || __atomic_load_n(&g_pm_cpu_hp_en, __ATOMIC_ACQUIRE) == 0u) {
            /* Immediately bring back any offlined big cores (CPU 3..7) before active work */
            uint32_t curOff = __atomic_load_n(&g_pm_cpu_off_mask, __ATOMIC_ACQUIRE);
            if (curOff != 0u && peridot_cpu_set_online) {
                int lastRc = 0;
                for (int cpu = 3; cpu <= 7; ++cpu) {
                    if (curOff & (1u << cpu)) {
                        int rc = peridot_cpu_set_online(cpu, 1);
                        lastRc = rc;
                        if (rc == 0 || rc == 5 /* KERN_FAILURE: already online */) {
                            curOff &= ~(1u << cpu);
                        }
                    }
                }
                __atomic_store_n(&g_pm_cpu_off_mask, curOff, __ATOMIC_RELEASE);
                peridot_cpu_hp_stats[1] = curOff;
                peridot_cpu_hp_stats[5] = static_cast<uint32_t>(lastRc);
                __atomic_fetch_add(&peridot_cpu_hp_stats[3], 1u, __ATOMIC_RELAXED);
            }
        }
        if (dispOff) {
            __atomic_store_n(&peridot_orient_boost_active, 0u, __ATOMIC_RELEASE);
            uint64_t offAt = __atomic_load_n(&g_pm_disp_off_ms, __ATOMIC_ACQUIRE);
            if (offAt == 0ULL) {
                offAt = now;
                __atomic_store_n(&g_pm_disp_off_ms, offAt, __ATOMIC_RELEASE);
            }
            if ((now >= offAt + 300ULL) && !gpuBusy) {
                if (curSt != kPmStandby) {
                    __atomic_store_n(&g_pm_state, kPmStandby, __ATOMIC_RELEASE);
                    peridot_pm_stats[1] = kPmStandby;
                    __atomic_fetch_add(&peridot_pm_stats[2], 1u, __ATOMIC_RELAXED);
                }
                /* Screen-off STANDBY: all clusters to min LUT; keep A520+A720 clocked if BT audio plays */
                if (rtAudioActive) {
                    /* PERIDOT_F362_BT_SWEETSPOT: keep A720 & X4 clocked (RT runs on big cores) */
                    uint32_t a520 = kStockHispeedKHz[0];
                    uint32_t a720 = kStockHighKHz[1];
                    uint32_t x4   = kStockHighKHz[2];
                    uint32_t l3bt = 1209600u;
                    if (a520 > th.cpu_cap_khz[0]) a520 = th.cpu_cap_khz[0];
                    if (a720 > th.cpu_cap_khz[1]) a720 = th.cpu_cap_khz[1];
                    if (x4   > th.cpu_cap_khz[2]) x4   = th.cpu_cap_khz[2];
                    if (l3bt > th.l3_cap_khz) l3bt = th.l3_cap_khz;
                    epss_vote_domain_khz(0u, a520, false);
                    epss_vote_domain_khz(1u, a720, false);
                    epss_vote_domain_khz(2u, x4,   false);
                    epss_vote_l3_khz(l3bt, false);
                } else if (audioActive) {
                    uint32_t a520 = kStockHispeedKHz[0];
                    if (a520 > th.cpu_cap_khz[0]) a520 = th.cpu_cap_khz[0];
                    epss_vote_domain_khz(0u, a520, false);
                    epss_vote_domain_khz(1u, 0u, true);
                    epss_vote_domain_khz(2u, 0u, true);
                    epss_vote_l3_khz(0u, true);
                } else {
                    epss_vote_domain_khz(0u, 0u, true);
                    epss_vote_domain_khz(1u, 0u, true);
                    epss_vote_domain_khz(2u, 0u, true);
                    epss_vote_l3_khz(0u, true);
                }
                __atomic_store_n(&g_pm_cpu_state, kPmStandby, __ATOMIC_RELEASE);
                (void)pm_apply_gpu_opp_bw(1u, 1u, kPmStandby);

                /* PERIDOT_F305_CPU_HOTPLUG: after 2.0s in STANDBY, offline Gold/Prime cores (skip during BT/voice call audio) */
                if (!rtAudioActive &&
                    __atomic_load_n(&g_pm_cpu_hp_en, __ATOMIC_ACQUIRE) != 0u &&
                    peridot_cpu_set_online &&
                    (now >= offAt + 2000ULL)) {
                    uint32_t curOff = __atomic_load_n(&g_pm_cpu_off_mask, __ATOMIC_ACQUIRE);
                    const uint32_t wantOff = 0xF8u; /* bits 3..7: 4x A720 + 1x X4; keep 3x A520 (CPU 0..2) online */
                    if ((curOff & wantOff) != wantOff) {
                        int lastRc = 0;
                        bool anyChanged = false;
                        for (int cpu = 7; cpu >= 3; --cpu) {
                            if ((curOff & (1u << cpu)) == 0u) {
                                /* Abort immediately if display woke up mid-loop */
                                if ((&peridot_display_off) && (__atomic_load_n(&peridot_display_off, __ATOMIC_ACQUIRE) == 0u)) break;
                                int rc = peridot_cpu_set_online(cpu, 0);
                                lastRc = rc;
                                if (rc == 0) {
                                    curOff |= (1u << cpu);
                                    anyChanged = true;
                                }
                            }
                        }
                        __atomic_store_n(&g_pm_cpu_off_mask, curOff, __ATOMIC_RELEASE);
                        peridot_cpu_hp_stats[1] = curOff;
                        peridot_cpu_hp_stats[4] = static_cast<uint32_t>(lastRc);
                        if (anyChanged) {
                            __atomic_fetch_add(&peridot_cpu_hp_stats[2], 1u, __ATOMIC_RELAXED);
                        }
                    }
                }
                /* Track battery current during STANDBY */
                if (&native_battery_stats && native_battery_stats[0] >= 4) {
                    int32_t ma = native_battery_stats[3];
                    peridot_pm_stats[15] = static_cast<uint32_t>(ma);
                    if (ma < 0) {
                        uint32_t absMa = static_cast<uint32_t>(-ma);
                        uint32_t curMin = peridot_pm_stats[14];
                        if (curMin == 0u || absMa < curMin) peridot_pm_stats[14] = absMa;
                    }
                }
            }
        } else {
            __atomic_store_n(&g_pm_disp_off_ms, 0ULL, __ATOMIC_RELEASE);
            const bool pwrKeyBoost = (now < __atomic_load_n(&g_pm_pwrkey_boost_until, __ATOMIC_ACQUIRE));
            const bool touchBoost  = (now < __atomic_load_n(&g_pm_touch_boost_until, __ATOMIC_ACQUIRE));
            const bool orientBoost = (now < __atomic_load_n(&g_pm_orient_boost_until, __ATOMIC_ACQUIRE));
            __atomic_store_n(&peridot_orient_boost_active, orientBoost ? 1u : 0u, __ATOMIC_RELEASE);

            /* Stock-aligned per-cluster CPU frequency selection capped by TSENS thermal policy */
            const bool a520High = (util[0] >= 75u);
            uint32_t tgtKHz[3];
            for (unsigned d = 0u; d < 3u; ++d) {
                uint32_t f = sched_pick_cluster_khz(d, util[d]);
                if (d == 2u && (util[1] >= 40u || gpuSubPerSec >= 15u) && f < kStockHispeedKHz[2]) f = kStockHispeedKHz[2];
                if (a520High && d >= 1u && f < kStockHighKHz[d]) f = kStockHighKHz[d];
                if (btAudioActive && d >= 1u) {
                    /* PERIDOT_F362_BT_SWEETSPOT: efficient A720(1900MHz) & X4(2112MHz) RT floor without 87C L3 Heavy thermal cliff */
                    const uint32_t rtFloor = kStockHighKHz[d];
                    if (f < rtFloor) f = rtFloor;
                }
                if (orientBoost && d >= 1u && f < kStockFmaxCapKHz[d]) f = kStockFmaxCapKHz[d];
                if (touchBoost && f < kStockInputBoost[d]) f = kStockInputBoost[d];
                if (pwrKeyBoost && f < kStockPwrKeyKHz[d]) f = kStockPwrKeyKHz[d];
                if (f > th.cpu_cap_khz[d]) f = th.cpu_cap_khz[d];
                tgtKHz[d] = f;
                epss_vote_domain_khz(d, f, false);
            }

            uint32_t maxU = util[0];
            if (util[1] > maxU) maxU = util[1];
            if (util[2] > maxU) maxU = util[2];
            uint32_t l3Tgt = (maxU >= 65u || orientBoost) ? 1593600u :
                             (maxU >= 40u || pwrKeyBoost || btAudioActive || touchBoost) ? 1209600u :
                             (maxU >= 20u)  ?  806400u : 403200u;
            if (l3Tgt > th.l3_cap_khz) l3Tgt = th.l3_cap_khz;
            epss_vote_l3_khz(l3Tgt, false);

            /* f298: Lock-synchronized idle-only GPU OPP/BW policy (eliminates CP_HW_ERROR 0x800000).
             * Active rendering stays at thermal-capped active OPP (no mid-frame 100ms oscillation);
             * downclocks to OPP3/BW2 ONLY after >= 1.5s continuous GPU idle under g.lock + sub==ret. */
            const uint64_t lastGpuMs = __atomic_load_n(&g_pm_last_gpu_ms, __ATOMIC_ACQUIRE);
            const bool gpuIdleLong = (!gpuBusy && !touchBoost && !pwrKeyBoost && (now >= lastGpuMs + 2500ULL));
            uint32_t wantOpp = gpuIdleLong ? 3u : g_pm_gpu_active_opp;
            uint32_t wantBw  = gpuIdleLong ? 3u : g_pm_gpu_active_bw; /* OPP3=500MHz -> stock BW3=6.67GB/s */
            uint32_t gpuSt   = gpuIdleLong ? kPmIdle : kPmActive;
            if (wantOpp > th.gpu_max_opp) wantOpp = th.gpu_max_opp;
            if (wantBw  > th.gpu_max_bw)  wantBw  = th.gpu_max_bw;
            (void)pm_apply_gpu_opp_bw(wantOpp, wantBw, gpuSt, false);

            const bool isActive = pwrKeyBoost || touchBoost || (maxU >= 50u) || (gpuSubPerSec > 25u);
            const uint32_t wantSt = isActive ? kPmActive : kPmIdle;
            __atomic_store_n(&g_pm_cpu_state, wantSt, __ATOMIC_RELEASE);
            if (wantSt != curSt) {
                __atomic_store_n(&g_pm_state, wantSt, __ATOMIC_RELEASE);
                peridot_pm_stats[1] = wantSt;
                __atomic_fetch_add(&peridot_pm_stats[(wantSt == kPmIdle) ? 3u : 4u], 1u, __ATOMIC_RELAXED);
            }
        }

        const bool activeBurst = !dispOff && (now < __atomic_load_n(&g_pm_touch_boost_until, __ATOMIC_ACQUIRE) || now < __atomic_load_n(&g_pm_pwrkey_boost_until, __ATOMIC_ACQUIRE) || now < __atomic_load_n(&g_pm_orient_boost_until, __ATOMIC_ACQUIRE) || gpuBusy || gpuSubPerSec > 0u);
        const uint32_t sleepMs = (dispOff && __atomic_load_n(&g_pm_state, __ATOMIC_ACQUIRE) == kPmStandby) ? 1000u : (activeBurst ? 50u : 100u);
        if (__atomic_load_n(&g_pm_wake_seq, __ATOMIC_ACQUIRE) == seenWake) {
            (void)assert_wait_timeout(const_cast<uint32_t *>(&g_pm_wake_seq), 0, sleepMs, 1000000u);
            if (__atomic_load_n(&g_pm_wake_seq, __ATOMIC_ACQUIRE) == seenWake) {
                (void)thread_block(nullptr);
            }
        }
    }
}

static void peridot_pm_start(void) {
    if (__atomic_exchange_n(&g_pm_started, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    uint32_t pmArg = 1u;
    if (PE_parse_boot_argn("peridot-pm", &pmArg, sizeof(pmArg))) {
        __atomic_store_n(&g_pm_enabled, pmArg ? 1u : 0u, __ATOMIC_RELEASE);
    }
    uint32_t pmGpuArg = 1u;
    if (PE_parse_boot_argn("peridot-pm-gpu", &pmGpuArg, sizeof(pmGpuArg))) {
        __atomic_store_n(&g_pm_gpu_enabled, pmGpuArg ? 1u : 0u, __ATOMIC_RELEASE);
    }
    uint32_t hpArg = 1u;
    (void)PE_parse_boot_argn("peridot-cpu-hotplug", &hpArg, sizeof(hpArg));
    __atomic_store_n(&g_pm_cpu_hp_en, hpArg ? 1u : 0u, __ATOMIC_RELEASE);
    peridot_cpu_hp_stats[0] = hpArg ? 1u : 0u;
    g_pm_hfi_lock = IOLockAlloc();
    peridot_pm_stats[0] = __atomic_load_n(&g_pm_enabled, __ATOMIC_ACQUIRE) ? 1u : 0u;
    peridot_pm_stats[1] = kPmActive;
    thread_t th = nullptr;
    /* Read-only PSCI 1.1 capability probe (PSCI_VERSION=0x84000000, PSCI_FEATURES(CPU_SUSPEND)=0x8400000A) */
    {
        register uint64_t x0 __asm__("x0") = 0x84000000ULL;
        register uint64_t x1 __asm__("x1") = 0ULL;
        register uint64_t x2 __asm__("x2") = 0ULL;
        register uint64_t x3 __asm__("x3") = 0ULL;
        __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :: "x4","x5","x6","x7","memory");
        peridot_psci_info[0] = static_cast<uint32_t>(x0);
        x0 = 0x8400000AULL; x1 = 0xC4000001ULL; x2 = 0ULL; x3 = 0ULL;
        __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :: "x4","x5","x6","x7","memory");
        peridot_psci_info[1] = static_cast<uint32_t>(x0);
    }
    if (kernel_thread_start(pm_worker_thread, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
        IOLog("peridot-pm: f294 dynamic power manager started (en=%u gpu_pm=%u sched=f299-stock-341-safegpu)\n",
              g_pm_enabled, g_pm_gpu_enabled);
    }
}
} // namespace

extern "C" uint32_t peridot_cpu_hotplug_toggle(void) {
    uint32_t prev = __atomic_load_n(&g_pm_cpu_hp_en, __ATOMIC_ACQUIRE);
    uint32_t next = prev ? 0u : 1u;
    __atomic_store_n(&g_pm_cpu_hp_en, next, __ATOMIC_RELEASE);
    peridot_cpu_hp_stats[0] = next;
    __atomic_fetch_add(&g_pm_wake_seq, 1u, __ATOMIC_ACQ_REL);
    thread_wakeup(const_cast<uint32_t *>(&g_pm_wake_seq));
    return next;
}
extern "C" void peridot_power_on_display_change(uint32_t displayOn) {
    const uint64_t now = pm_now_ms();
    if (displayOn) {
        __atomic_fetch_add(&peridot_pm_stats[9], 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&g_pm_disp_off_ms, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&g_pm_last_act_ms, now, __ATOMIC_RELEASE);
        /* Stock Peridot powerkey_input_boost: 400ms (1804 / 2572 / 2457 MHz) */
        __atomic_store_n(&g_pm_pwrkey_boost_until, now + 400ULL, __ATOMIC_RELEASE);
        if (__atomic_load_n(&g_pm_enabled, __ATOMIC_ACQUIRE)) {
            __atomic_store_n(&g_pm_state, kPmActive, __ATOMIC_RELEASE);
            peridot_pm_stats[1] = kPmActive;
            __atomic_fetch_add(&peridot_pm_stats[4], 1u, __ATOMIC_RELAXED);
            for (unsigned d = 0u; d < 3u; ++d) {
                epss_vote_domain_khz(d, kStockPwrKeyKHz[d], false);
            }
            epss_vote_l3_khz(1209600u, false);
            __atomic_store_n(&g_pm_cpu_state, kPmActive, __ATOMIC_RELEASE);
        }
    } else {
        __atomic_fetch_add(&peridot_pm_stats[10], 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&g_pm_disp_off_ms, now, __ATOMIC_RELEASE);
        __atomic_store_n(&g_pm_pwrkey_boost_until, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&g_pm_touch_boost_until, 0ULL, __ATOMIC_RELEASE);
    }
    pm_wake_worker();
}

extern "C" void peridot_power_prepare_gpu_submit(void) {
    if (!__atomic_load_n(&g_pm_enabled, __ATOMIC_ACQUIRE)) return;
    const uint64_t now = pm_now_ms();
    __atomic_store_n(&g_pm_last_gpu_ms, now, __ATOMIC_RELEASE);
    __atomic_store_n(&g_pm_last_act_ms, now, __ATOMIC_RELEASE);
    uint32_t wantOpp = g_pm_gpu_active_opp;
    uint32_t wantBw  = g_pm_gpu_active_bw;
    const uint32_t thOpp = __atomic_load_n(&g_pm_gpu_th_opp, __ATOMIC_ACQUIRE);
    const uint32_t thBw  = __atomic_load_n(&g_pm_gpu_th_bw,  __ATOMIC_ACQUIRE);
    if (thOpp >= 1u && wantOpp > thOpp) wantOpp = thOpp;
    if (thBw  >= 1u && wantBw  > thBw)  wantBw  = thBw;
    if (__atomic_load_n(&g_pm_gpu_cur_opp, __ATOMIC_ACQUIRE) != wantOpp ||
        __atomic_load_n(&g_pm_gpu_cur_bw,  __ATOMIC_ACQUIRE) != wantBw) {
        __atomic_fetch_add(&peridot_pm_stats[7], 1u, __ATOMIC_RELAXED);
        (void)pm_apply_gpu_opp_bw(wantOpp, wantBw, kPmActive, true);
    }
}

extern "C" void peridot_power_note_gpu_submit(void) {
    if (!__atomic_load_n(&g_pm_enabled, __ATOMIC_ACQUIRE)) return;
    const uint64_t now = pm_now_ms();
    __atomic_store_n(&g_pm_last_gpu_ms, now, __ATOMIC_RELEASE);
    __atomic_store_n(&g_pm_last_act_ms, now, __ATOMIC_RELEASE);
}

/* PERIDOT_F365_ORIENT_BOOST: 800ms thermal-capped A720/X4/L3 burst on orientation edge */
extern "C" void peridot_power_note_orient_change(void) {
    if (!__atomic_load_n(&g_pm_enabled, __ATOMIC_ACQUIRE)) return;
    if ((&peridot_display_off) && (__atomic_load_n(&peridot_display_off, __ATOMIC_ACQUIRE) != 0u)) return;
    const uint64_t now = pm_now_ms();
    __atomic_store_n(&g_pm_last_act_ms, now, __ATOMIC_RELEASE);
    __atomic_store_n(&g_pm_orient_boost_until, now + 1500ULL, __ATOMIC_RELEASE); /* PERIDOT_F366_ORIENT_BOOST_1500MS */
    __atomic_store_n(&peridot_orient_boost_active, 1u, __ATOMIC_RELEASE);
    PeridotThermalSnapshot th{};
    bool hasTh = (peridot_thermal_get_snapshot != nullptr) && (peridot_thermal_get_snapshot(&th) != 0);
    uint32_t a720 = hasTh ? th.cpu_cap_khz[1] : kStockFmaxCapKHz[1];
    uint32_t x4   = hasTh ? th.cpu_cap_khz[2] : kStockFmaxCapKHz[2];
    uint32_t l3   = hasTh ? th.l3_cap_khz     : 1593600u;
    if (a720 > kStockFmaxCapKHz[1]) a720 = kStockFmaxCapKHz[1];
    if (x4   > kStockFmaxCapKHz[2]) x4   = kStockFmaxCapKHz[2];
    if (l3   > 1593600u)            l3   = 1593600u;
    if (g_epss_dom[1].votedKHz < a720) epss_vote_domain_khz(1u, a720, false);
    if (g_epss_dom[2].votedKHz < x4)   epss_vote_domain_khz(2u, x4, false);
    if (g_epss_l3.votedKHz < l3)       epss_vote_l3_khz(l3, false);
    pm_wake_worker();
}

extern "C" void peridot_power_note_touch_activity(void) {
    if (!__atomic_load_n(&g_pm_enabled, __ATOMIC_ACQUIRE)) return;
    const uint64_t now = pm_now_ms();
    __atomic_store_n(&g_pm_last_act_ms, now, __ATOMIC_RELEASE);
    __atomic_store_n(&g_pm_touch_boost_until, now + 450ULL, __ATOMIC_RELEASE);
    /* Instant thermal-capped input_boost across A520/A720/X4 + L3 */
    PeridotThermalSnapshot th{};
    bool hasTh = (peridot_thermal_get_snapshot != nullptr) && (peridot_thermal_get_snapshot(&th) != 0);
    uint32_t t0 = kStockInputBoost[0];
    uint32_t t1 = kStockInputBoost[1];
    uint32_t t2 = kStockInputBoost[2];
    uint32_t tl3 = 1209600u;
    if (hasTh) {
        if (t0 > th.cpu_cap_khz[0]) t0 = th.cpu_cap_khz[0];
        if (t1 > th.cpu_cap_khz[1]) t1 = th.cpu_cap_khz[1];
        if (t2 > th.cpu_cap_khz[2]) t2 = th.cpu_cap_khz[2];
        if (tl3 > th.l3_cap_khz)    tl3 = th.l3_cap_khz;
    }
    if (g_epss_dom[0].votedKHz < t0 || g_epss_dom[1].votedKHz < t1 ||
        g_epss_dom[2].votedKHz < t2 || g_epss_l3.votedKHz < tl3) {
        __atomic_fetch_add(&peridot_pm_stats[8], 1u, __ATOMIC_RELAXED);
        if (g_epss_dom[0].votedKHz < t0) epss_vote_domain_khz(0u, t0, false);
        if (g_epss_dom[1].votedKHz < t1) epss_vote_domain_khz(1u, t1, false);
        if (g_epss_dom[2].votedKHz < t2) epss_vote_domain_khz(2u, t2, false);
        if (g_epss_l3.votedKHz < tl3)    epss_vote_l3_khz(tl3, false);
        pm_wake_worker();
    }
}

extern "C" uint32_t peridot_power_toggle_enabled(void) {
    uint32_t cur = __atomic_load_n(&g_pm_enabled, __ATOMIC_ACQUIRE);
    uint32_t nxt = cur ? 0u : 1u;
    __atomic_store_n(&g_pm_enabled, nxt, __ATOMIC_RELEASE);
    pm_wake_worker();
    return nxt;
}

extern "C" uint32_t peridot_power_status_text(char *buf, uint32_t cap) {
    if (!buf || cap < 64u) return 0u;
    static const char *const kStNames[3] = {"STANDBY", "IDLE", "ACTIVE"};
    uint32_t st = __atomic_load_n(&g_pm_state, __ATOMIC_ACQUIRE);
    if (st > 2u) st = 2u;
    uint32_t dispOff = (&peridot_display_off) ? __atomic_load_n(&peridot_display_off, __ATOMIC_ACQUIRE) : 0u;
    int n = snprintf(buf, cap,
                     "PM: en=%u(%u) st=%s dispOff=%u util=(%u%%/%u%%/%u%%,gpu=%u/s) gpuOpp=%u(%uMHz,bw=%u,chg=%u,err=%u) sec(S/I/A)=%u/%u/%u sbyMa(min/last)=-%u/%d",
                     __atomic_load_n(&g_pm_enabled, __ATOMIC_ACQUIRE),
                     peridot_pm_stats[0], kStNames[st], dispOff,
                     peridot_sched_util[0], peridot_sched_util[1], peridot_sched_util[2], peridot_sched_util[3],
                     native_gpu_opp_info[0], native_gpu_opp_info[2], native_gpu_opp_info[1],
                     peridot_pm_stats[5], peridot_pm_stats[6],
                     peridot_pm_stats[11], peridot_pm_stats[12], peridot_pm_stats[13],
                     peridot_pm_stats[14], static_cast<int32_t>(peridot_pm_stats[15]));
    return (n > 0) ? (static_cast<uint32_t>(n) < cap ? static_cast<uint32_t>(n) : (cap - 1u)) : 0u;
}

extern "C" uint32_t peridot_cpufreq_status_text(char *buf, uint32_t cap) {
    if (!buf || cap < 32u) return 0u;
    int n = snprintf(buf, cap, "CPUFREQ(m=%u)", g_epss_mode);
    if (n < 0) return 0u;
    uint32_t pos = static_cast<uint32_t>(n);
    for (unsigned d = 0; d < 3u && pos + 1u < cap; ++d) {
        const EpssWin &w = g_epss_dom[d];
        if (!w.va) {
            int k = snprintf(buf + pos, cap - pos, " d%u:nomap", d);
            if (k > 0) pos += static_cast<uint32_t>(k);
            continue;
        }
        uint32_t cur = ((epss_r32(w.va, kEpssRegDomainSt) & 0xffu) * kEpssXoKHz) / 1000u;
        int k = snprintf(buf + pos, cap - pos, " d%u:e%u(%ur)pre%u->c%u/v%d@%u",
                         d, w.enabled, w.rows, w.preKHz / 1000u, cur, w.voted, w.votedKHz / 1000u);
        if (k > 0) pos += static_cast<uint32_t>(k);
    }
    if (pos + 1u < cap) {
        if (!g_epss_l3.va) {
            int k = snprintf(buf + pos, cap - pos, " L3:nomap");
            if (k > 0) pos += static_cast<uint32_t>(k);
        } else {
            int k = snprintf(buf + pos, cap - pos, " L3:e%u(%ur)v%d@%u",
                             g_epss_l3.enabled, g_epss_l3.rows, g_epss_l3.voted, g_epss_l3.votedKHz / 1000u);
            if (k > 0) pos += static_cast<uint32_t>(k);
        }
    }
    return pos < cap ? pos : (cap - 1u);
}

extern "C" void peridot_gpu_probe(void) {
    peridot_cpufreq_init();
    peridot_pm_start();
    uint32_t stage = 0;
    if (!PE_parse_boot_argn("peridot-gpu", &stage, sizeof(stage)) || !stage) return;
    if (g_peridot_gpu_ran) return;
    g_peridot_gpu_ran = 1;
    char hud_buf[96];
    uint32_t agx_enable = 0;
    PE_parse_boot_argn("peridot-gpu-agx", &agx_enable, sizeof(agx_enable));
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "PERIDOT GPU/METAL HUD f122    gpu=%u agx_pub=%u", stage, agx_enable);
    gpu_hud_set(0, kGpuHudCyan, hud_buf);
    for (unsigned hi = 1; hi < 12; ++hi) gpu_hud_set(hi, kGpuHudGray, "...");

    void *raw_state = IOMalloc(sizeof(PeridotGpuState));
    if (!raw_state) {
        IOLog("peridot-gpu: IOMalloc(%zu) failed\n", sizeof(PeridotGpuState));
        return;
    }
    bzero(raw_state, sizeof(PeridotGpuState));
    g_state = new (raw_state, PeridotPlacementTag{}) PeridotGpuState();

    NativeAdrenoGmuContext &g_gmu_ctx = g_state->gmu_ctx;
    NativeAdrenoGpuContext &g_gpu_ctx = g_state->gpu_ctx;
    NativeAdrenoGmuPlatform &g_gmu_plat = g_state->gmu_plat;
    ShengGmuDevice &g_gmu_dev = g_state->gmu_dev;
    AdrenoHfiStartupConfig &g_startup = g_state->startup;
    NativeAdrenoRing &g_gpu_ring = g_state->gpu_ring;
    NativeAdrenoCpInit &g_cp_init = g_state->cp_init;
    NativeAdrenoIrq &g_gpu_irq = g_state->gpu_irq;
    IOMemoryMap **g_keep_maps = g_state->keep_maps;

    /* ---- Stage 1: Embedded firmware validation + AOP command-db + HFI startup ---- */
    const uint64_t gmu_sz = reinterpret_cast<uintptr_t>(&native_adreno_firmware_image_size)
                                ? native_adreno_firmware_image_size : 0;
    const uint64_t sqe_sz = reinterpret_cast<uintptr_t>(&native_adreno_sqe_firmware_image_size)
                                ? native_adreno_sqe_firmware_image_size : 0;
    const uint64_t zap_sz = reinterpret_cast<uintptr_t>(&native_adreno_zap_image_size)
                                ? native_adreno_zap_image_size : 0;

    int fw_ok = 0;
    IOReturn fw_rc = kIOReturnNotFound;
    NativeAdrenoFirmwareView fw_view{};
    if (reinterpret_cast<uintptr_t>(native_adreno_firmware_image) && gmu_sz) {
        NativeAdrenoFirmwareRules rules{};
        rules.bytes = SHENG_GMU_FIRMWARE_BYTES;
        for (unsigned i = 0; i < 32; ++i) rules.sha256[i] = sheng_gmu_firmware_sha256[i];
        fw_rc = NativeAdrenoFirmware::validate(native_adreno_firmware_image, gmu_sz, &rules, &fw_view);
        if (fw_rc == kIOReturnSuccess) fw_ok = 1;
    }

    const NativeAdrenoProfile *prof = NativeAdrenoProfileTable::find(SHENG_GMU_CHIP_ID);
    uint32_t db_ver = 0, db_magic = 0;
    int db_status = -1, startup_status = -1;
    uint32_t gpu_opps = 0, bw_cnt = 0, acd_cnt = 0;

    IOMemoryMap *db_map = map_mmio(SHENG_GMU_COMMAND_DB_BASE, SHENG_GMU_COMMAND_DB_BYTES);
    if (db_map) {
        const uint8_t *base = reinterpret_cast<const uint8_t *>(static_cast<uintptr_t>(db_map->getVirtualAddress()));
        db_ver = static_cast<uint32_t>(base[0]) | (static_cast<uint32_t>(base[1]) << 8) |
                 (static_cast<uint32_t>(base[2]) << 16) | (static_cast<uint32_t>(base[3]) << 24);
        db_magic = static_cast<uint32_t>(base[4]) | (static_cast<uint32_t>(base[5]) << 8) |
                   (static_cast<uint32_t>(base[6]) << 16) | (static_cast<uint32_t>(base[7]) << 24);
        ShengGmuVoteInputs inputs{};
        if (db_ver != 0 && db_magic == 0x0c0330dbu) {
            db_status = static_cast<int>(ShengGmuCommandDbInputs(base, SHENG_GMU_COMMAND_DB_BYTES, db_ver, &inputs));
            if (db_status == static_cast<int>(ShengGmuDbSuccess)) {
                inputs.chip_id = prof ? prof->chip_id : SHENG_GMU_CHIP_ID;
                inputs.enable_acd = (prof && prof->acd) ? 1u : 0u;
                inputs.enable_ifpc = (prof && prof->ifpc) ? 1u : 0u;
                startup_status = static_cast<int>(ShengGmuBuildStartup(&inputs, &g_startup));
                gpu_opps = g_startup.gpu_count;
                bw_cnt = g_startup.bandwidth_count;
                acd_cnt = g_startup.acd_count;
            }
        } else {
            db_status = -2;
        }
        db_map->release();
    }

    IOLog("peridot-gpu: s1 chip=0x%08x fw=%d(0x%x gmu=%llu sqe=%llu zap=%llu) cmddb=0x%llx(ver=%u magic=0x%08x rc=%d) hfi=%d(opps=%u bw=%u acd=%u)\n",
          prof ? prof->chip_id : 0u, fw_ok, static_cast<unsigned>(fw_rc),
          static_cast<unsigned long long>(gmu_sz), static_cast<unsigned long long>(sqe_sz),
          static_cast<unsigned long long>(zap_sz),
          static_cast<unsigned long long>(SHENG_GMU_COMMAND_DB_BASE),
          db_ver, db_magic, db_status, startup_status, gpu_opps, bw_cnt, acd_cnt);
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S1 FW: chip=0x%08x fw=%d(0x%x) gmu=%llu sqe=%llu zap=%llu",
             prof ? prof->chip_id : 0u, fw_ok, static_cast<unsigned>(fw_rc),
             static_cast<unsigned long long>(gmu_sz), static_cast<unsigned long long>(sqe_sz),
             static_cast<unsigned long long>(zap_sz));
    gpu_hud_set(1, fw_ok ? kGpuHudGreen : kGpuHudRed, hud_buf);
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S1 DB: ver=%u mag=0x%08x rc=%d hfi=%d(opp=%u bw=%u acd=%u)",
             db_ver, db_magic, db_status, startup_status, gpu_opps, bw_cnt, acd_cnt);
    gpu_hud_set(2, (startup_status == 0 && gpu_opps > 0) ? kGpuHudGreen : kGpuHudRed, hud_buf);
    if (stage < 2) return;

    /* ---- Stage 2: Load Apple IOGPUFamily (0 stubbed) & register AGXAccelerator ---- */
    kern_return_t iogpu_kr = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGPUFamily");
    const OSSymbol *parent_sym = OSSymbol::withCStringNoCopy("IOAcceleratorES");
    const OSMetaClass *parent_meta = parent_sym ? OSMetaClass::getMetaClassWithName(parent_sym) : nullptr;
    if (parent_sym) parent_sym->release();

    int meta_rc = -1, agx_meta_ok = 0, alloc_ok = 0, cast_ok = 0;
    unsigned agx_sz = native_adreno_accelerator_instance_size();
    if (iogpu_kr == KERN_SUCCESS && parent_meta != nullptr) {
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (handle) {
            native_adreno_accelerator_static_init();
            meta_rc = static_cast<int>(OSMetaClass::postModLoad(handle));
            const OSSymbol *agx_sym = OSSymbol::withCStringNoCopy("AGXAccelerator");
            const OSMetaClass *agx_meta = agx_sym ? OSMetaClass::getMetaClassWithName(agx_sym) : nullptr;
            if (agx_sym) agx_sym->release();
            agx_meta_ok = (agx_meta != nullptr) ? 1 : 0;
            if (meta_rc == 0 && agx_meta_ok) {
                IOService *acc = native_adreno_accelerator_allocate();
                if (acc) {
                    alloc_ok = 1;
                    if (acc->metaCast("IOAcceleratorES") != nullptr) cast_ok = 1;
                    acc->release();
                }
            }
        }
    }
    IOLog("peridot-gpu: s2 iogpu=0x%x parent=%d meta=%d agx=%d alloc=%d cast=%d sz=%u\n",
          static_cast<unsigned>(iogpu_kr), parent_meta ? 1 : 0, meta_rc,
          agx_meta_ok, alloc_ok, cast_ok, agx_sz);
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S2 AGX: iogpu=0x%x par=%d meta=%d agx=%d alc=%d cst=%d sz=%u",
             static_cast<unsigned>(iogpu_kr), parent_meta ? 1 : 0, meta_rc,
             agx_meta_ok, alloc_ok, cast_ok, agx_sz);
    gpu_hud_set(3, (iogpu_kr == KERN_SUCCESS && cast_ok == 1) ? kGpuHudGreen : kGpuHudRed, hud_buf);
    if (stage < 3) return;

    /* ---- Stage 3..5: Power on Cliffs CX GDSC (0x3d9908c) + Complete Clocks ---- */
    IOMemoryMap *gcc_map = map_mmio(0x00100000ULL, 0x80000ULL);
    IOMemoryMap *cc_map  = map_mmio(0x03d90000ULL, 0xa000ULL);
    if (!gcc_map || !cc_map) return;
    g_keep_maps[0] = gcc_map;
    g_keep_maps[1] = cc_map;
    volatile uint8_t *g = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(gcc_map->getVirtualAddress()));
    volatile uint8_t *c = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(cc_map->getVirtualAddress()));

    mmio_w32(g, 0x52000u, mmio_r32(g, 0x52000u) | 0x18000u);
    mmio_w32(g, 0x71008u, mmio_r32(g, 0x71008u) | 0x1u);
    mmio_w32(c, 0x9004u, mmio_r32(c, 0x9004u) | 0x1u);
    mmio_w32(c, 0x900cu, mmio_r32(c, 0x900cu) | 0x1u);
    mmio_w32(c, 0x9534u, 0u);

    mmio_w32(c, 0x91a0u, 0x00000505u);
    mmio_w32(c, 0x919cu, mmio_r32(c, 0x919cu) | 0x1u);
    (void)poll_clear_mask(c, 0x919cu, 0x1u, 2000u);

    mmio_w32(c, 0x916cu, 0x00000505u);
    mmio_w32(c, 0x9168u, mmio_r32(c, 0x9168u) | 0x1u);
    (void)poll_clear_mask(c, 0x9168u, 0x1u, 2000u);

    mmio_w32(c, 0x91bcu, 0x00000505u);
    mmio_w32(c, 0x91b8u, mmio_r32(c, 0x91b8u) | 0x1u);
    (void)poll_clear_mask(c, 0x91b8u, 0x1u, 2000u);

    uint32_t cx_gdsc_pre = mmio_r32(c, 0x908cu);
    mmio_w32(c, 0x908cu, (cx_gdsc_pre & ~0x3u) | 0x800u);
    uint32_t cx_gdsc_post = poll_set_mask(c, 0x908cu, 0x80000000u, 5000u);

    mmio_w32(c, 0x90c8u, mmio_r32(c, 0x90c8u) | 0x1u);
    mmio_w32(c, 0x90dcu, mmio_r32(c, 0x90dcu) | 0x1u);
    mmio_w32(c, 0x90f0u, mmio_r32(c, 0x90f0u) | 0x1u);
    mmio_w32(c, 0x90f4u, mmio_r32(c, 0x90f4u) | 0x1u);
    mmio_w32(c, 0x90f8u, mmio_r32(c, 0x90f8u) | 0x1u);
    mmio_w32(c, 0x90e4u, mmio_r32(c, 0x90e4u) | 0x1u);
    mmio_w32(c, 0x90fcu, mmio_r32(c, 0x90fcu) | 0x1u);
    mmio_w32(c, 0x9108u, mmio_r32(c, 0x9108u) | 0x1u);
    mmio_w32(c, 0x7000u, mmio_r32(c, 0x7000u) | 0x1u);

    uint32_t smmu_after = poll_clear_mask(c, 0x7000u, 0x80000000u, 2000u);
    (void)poll_clear_mask(c, 0x90c8u, 0x80000000u, 2000u);
    (void)poll_clear_mask(c, 0x90e4u, 0x80000000u, 2000u);
    if ((cx_gdsc_post & 0x80000000u) == 0u || (smmu_after & 0x80000001u) != 0x00000001u) {
        IOLog("peridot-gpu: s5 gate fail cx=0x%x smmu=0x%x\n", cx_gdsc_post, smmu_after);
        gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S5 PWR: GATE FAIL cx=0x%x->0x%x smmu=0x%x", cx_gdsc_pre, cx_gdsc_post, smmu_after);
        gpu_hud_set(4, kGpuHudRed, hud_buf);
        gpu_hud_set(9, kGpuHudRed, "FAIL @ S5: CX GDSC or SMMU clock gate did not clear");
        return;
    }

    IOMemoryMap *smmu_map   = map_mmio(0x03da0000ULL, 0x40000ULL);
    IOMemoryMap *gmu_map    = map_mmio(0x03d68000ULL, 0x37000ULL);
    IOMemoryMap *rscc_map   = map_mmio(0x03d50000ULL, 0x10000ULL);
    IOMemoryMap *pdc_map    = map_mmio(0x0b280000ULL, 0x10000ULL);
    IOMemoryMap *gpu_map    = map_mmio(0x03d00000ULL, 0x40000ULL);
    IOMemoryMap *cxmisc_map = map_mmio(0x03d9e000ULL, 0x01000ULL);
    if (!smmu_map || !gmu_map || !rscc_map || !pdc_map || !gpu_map || !cxmisc_map) {
        gpu_hud_set(4, kGpuHudRed, "S5 PWR: MMIO map failed");
        gpu_hud_set(9, kGpuHudRed, "FAIL @ S5: map_mmio returned null");
        return;
    }
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S5 PWR: cx=0x%x->0x%x smmu=0x%x maps=6/6 OK", cx_gdsc_pre, cx_gdsc_post, smmu_after);
    gpu_hud_set(4, kGpuHudGreen, hud_buf);
    g_keep_maps[2] = smmu_map; g_keep_maps[3] = gmu_map; g_keep_maps[4] = rscc_map;
    g_keep_maps[5] = pdc_map;  g_keep_maps[6] = gpu_map; g_keep_maps[7] = cxmisc_map;

    volatile uint8_t *s_base      = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(smmu_map->getVirtualAddress()));
    volatile uint8_t *m_base      = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(gmu_map->getVirtualAddress()));
    volatile uint8_t *rscc_base   = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(rscc_map->getVirtualAddress()));
    volatile uint8_t *pdc_base    = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(pdc_map->getVirtualAddress()));
    volatile uint8_t *gpu_base    = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(gpu_map->getVirtualAddress()));
    volatile uint8_t *cxmisc_base = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(cxmisc_map->getVirtualAddress()));

    if (stage < 6 || !fw_ok || startup_status != 0) {
        gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "STOP before S6: stage=%u fw_ok=%d startup_st=%d", stage, fw_ok, startup_status);
        gpu_hud_set(9, kGpuHudYel, hud_buf);
        return;
    }

    /* ---- Stage 6: GMU 4K SMMU Context Bringup + ShengGmuColdStart + 14-OPP HFI ---- */
    g_smmu_win.base = s_base; g_smmu_win.bytes = 0x40000u;
    ArmSmmu4KIo smmu_io{&g_smmu_win, 0x40000u, smmu_r32, smmu_r64, smmu_w32, smmu_w64, smmu_bar};
    NativeAdrenoGmuContextReport ctx_rep{};
    IOReturn ctx_rc = g_gmu_ctx.bringUp(&smmu_io, /*bank=*/5u, /*asid=*/5u, /*slot=*/0u, /*sid=*/5u, nullptr, &ctx_rep);
    if (ctx_rc != kIOReturnSuccess) {
        IOLog("peridot-gpu: s6 ctx fail rc=0x%x step=%u\n", static_cast<unsigned>(ctx_rc), ctx_rep.step);
        gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S6 GMU: SMMU ctx FAIL rc=0x%x step=%u", static_cast<unsigned>(ctx_rc), ctx_rep.step);
        gpu_hud_set(5, kGpuHudRed, hud_buf);
        gpu_hud_set(9, kGpuHudRed, "FAIL @ S6: GMU 4K SMMU context bringUp failed");
        return;
    }

    NativeAdrenoGmuWindow gmu_wins[ShengGmuWindows]{};
    gmu_wins[ShengGmuCore]   = {m_base,      0x37000u};
    gmu_wins[ShengGmuRscc]   = {rscc_base,   0x10000u};
    gmu_wins[ShengGmuPdc]    = {pdc_base,    0x10000u};
    gmu_wins[ShengGmuGpu]    = {gpu_base,    0x40000u};
    gmu_wins[ShengGmuCxMisc] = {cxmisc_base, 0x01000u};

    ShengGmuIo gmu_io{};
    ShengGmuConfig gmu_cfg{};
    g_gmu_time.cookie = nullptr;
    g_gmu_time.now_us = NativeAdrenoKernelTime::now_us;
    g_gmu_time.wait_us = NativeAdrenoKernelTime::wait_us;
    ShengGmuServices gmu_svcs{};

    if (g_gmu_plat.bind(gmu_wins, &gmu_io) ||
        NativeAdrenoAssembleGmuConfig(&fw_view, &g_gmu_ctx.allocator(), SHENG_GMU_CHIP_ID, 1000u, &gmu_cfg) ||
        NativeAdrenoGmuPlatform::services(&g_gmu_time, &gmu_svcs)) {
        IOLog("peridot-gpu: s6 setup failed\n");
        gpu_hud_set(5, kGpuHudRed, "S6 GMU: platform bind / config assemble failed");
        gpu_hud_set(9, kGpuHudRed, "FAIL @ S6: gmu_plat.bind or AssembleGmuConfig failed");
        return;
    }

    NativeAdrenoGmuAllocator &ga = g_gmu_ctx.allocator();
    const NativeAdrenoMemory *pobjs[5] = {&ga.icache(), &ga.dummy(), &ga.debug(), &ga.log(), &ga.hfi()};
    ShengGmuMemory *pmems[5] = {&gmu_cfg.icache, &gmu_cfg.dummy, &gmu_cfg.debug, &gmu_cfg.log, &gmu_cfg.hfi};
    for (unsigned i = 0; i < 5; ++i) {
        const_cast<NativeAdrenoMemory *>(pobjs[i])->publishForDevice(0, pobjs[i]->bytes(), false);
        IOMemoryMap *nc = map_nc_ram(pobjs[i]->spans()[0].physical, pobjs[i]->bytes());
        if (!nc) return;
        g_keep_maps[8 + i] = nc;
        pmems[i]->cpu = reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>(nc->getVirtualAddress()));
    }

    g_gmu_dev.io = gmu_io;
    g_gmu_dev.services = gmu_svcs;
    ShengGmuStartupLimits limits{200u, 100u, 500000ULL, 2000000ULL};
    ShengGmuStartupResult cold_res{};
    ShengGmuStatus cold_st = ShengGmuColdStart(&g_gmu_dev, &gmu_cfg, &g_startup, &limits, &cold_res);
    uint32_t s6_gfsr = mmio_r32(s_base, 0x48u);
    IOLog("peridot-gpu: s6 cold st=%d ph=%u fw_rdy=%u hfi_rdy=%u proto=%d(stg=%u cmds=%u) gfsr=0x%x\n",
          static_cast<int>(cold_st), cold_res.load.phase,
          cold_res.load.firmware_ready_observed, cold_res.load.hfi_ready_observed,
          static_cast<int>(cold_res.protocol_status), cold_res.protocol.stage,
          cold_res.protocol.published_commands, s6_gfsr);
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S6 GMU: st=%d ph=%u fw=%u hfi=%u pr=%d(%u/%u) gfsr=0x%x",
             static_cast<int>(cold_st), cold_res.load.phase,
             cold_res.load.firmware_ready_observed, cold_res.load.hfi_ready_observed,
             static_cast<int>(cold_res.protocol_status), cold_res.protocol.stage,
             cold_res.protocol.published_commands, s6_gfsr);
    gpu_hud_set(5, (cold_st == ShengGmuSuccess) ? kGpuHudGreen : kGpuHudRed, hud_buf);

    if (stage < 7 || cold_st != ShengGmuSuccess) {
        gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "STOP @ S6: cold_st=%d ph=%u proto=%d",
                 static_cast<int>(cold_st), cold_res.load.phase, static_cast<int>(cold_res.protocol_status));
        gpu_hud_set(9, (cold_st == ShengGmuSuccess) ? kGpuHudYel : kGpuHudRed, hud_buf);
        return;
    }

    /* ---- Stage 7: HFI GX_BW_PERF_VOTE + Non-Legacy OOB_GPU_SET + GPU 4K SMMU + SQE + CP_ME_INIT + PM4 ---- */
    const uint32_t sptprac_off = 0x1f8d0u * 4u - SHENG_GMU_CORE_GPU_DELTA;                    /* 0x16340 */
    const uint32_t g2h_clr_off = 0x1f991u * 4u - SHENG_GMU_CORE_GPU_DELTA;                    /* 0x16644 */
    const uint32_t g2h_inf_off = REG_GMU_GMU2HOST_INTR_INFO * 4u - SHENG_GMU_CORE_GPU_DELTA;  /* 0x16648 */
    const uint32_t h2g_set_off = REG_GMU_HOST2GMU_INTR_SET * 4u - SHENG_GMU_CORE_GPU_DELTA;   /* 0x16650 */

    /* Clear stale HFI interrupts before GX vote & OOB */
    mmio_w32(m_base, g2h_clr_off, 0xffffffffu);

    uint32_t gx_pre  = mmio_r32(c, 0x9034u);       /* official DTB gpu_cc_gx_gdsc = 0x3d99034 */
    uint32_t spt_pre = mmio_r32(m_base, sptprac_off);

    /* 7a-1 (f226): Send HFI_H2F_MSG_GX_BW_PERF_VOTE (id=30): default OPP[11]=1000MHz / BW[6]=16.5GB/s
     * (+36% GPU clk, +33% DDR BW vs f225 OPP[6]=736MHz/BW[4]=12.4GB/s; safe below 1114MHz top bin).
     * Runtime overrides: peridot-gpu-opp=<1..13>, peridot-gpu-bw=<1..6>. Automatic fallback ladder. */
    static const uint16_t kPeridotOppMhz[14] = {
        0u, 255u, 353u, 500u, 633u, 684u, 736u, 835u, 900u, 950u, 975u, 1000u, 1050u, 1114u
    };
    uint32_t req_opp = 11u;
    uint32_t req_bw  = 6u;
    uint32_t arg_v   = 0u;
    if (PE_parse_boot_argn("peridot-gpu-opp", &arg_v, sizeof(arg_v)) && arg_v >= 1u && arg_v <= 13u) {
        req_opp = arg_v;
    }
    if (PE_parse_boot_argn("peridot-gpu-bw", &arg_v, sizeof(arg_v)) && arg_v >= 1u && arg_v <= 6u) {
        req_bw = arg_v;
    }
    const uint32_t ladder[4][2] = {
        {req_opp, req_bw},
        {9u, 6u},   /* 950 MHz, 16.5 GB/s */
        {6u, 4u},   /* 736 MHz, 12.4 GB/s (f225 baseline) */
        {1u, 1u},   /* 255 MHz, 2.1 GB/s */
    };
    uint32_t vote_rep[16]{};
    size_t vote_rep_words = 0;
    uint32_t vote_fw_err = 0;
    AdrenoHfiStatus vote_st = static_cast<AdrenoHfiStatus>(-1);
    uint32_t voted_opp = 0u, voted_bw = 0u;
    for (unsigned li = 0u; li < 4u; ++li) {
        const uint32_t opp = ladder[li][0], bw = ladder[li][1];
        if (li > 0u && opp == ladder[li - 1u][0] && bw == ladder[li - 1u][1]) continue;
        uint32_t vote_req[3] = {1u, opp, bw};
        vote_rep_words = 0;
        vote_fw_err = 0;
        vote_st = AdrenoHfiExchange(&g_gmu_dev.hfi, /*HFI_H2F_MSG_GX_BW_PERF_VOTE=*/30u,
                                    vote_req, 3u, 5000u, hfi_wait_100us,
                                    vote_rep, 16u, &vote_rep_words, &vote_fw_err);
        if (static_cast<int>(vote_st) == 0 && vote_fw_err == 0u) {
            voted_opp = opp;
            voted_bw = bw;
            break;
        }
    }
    native_gpu_opp_info[0] = voted_opp;
    native_gpu_opp_info[1] = voted_bw;
    if (voted_opp >= 1u) {
        g_pm_gpu_active_opp = voted_opp;
        g_pm_gpu_active_bw  = voted_bw;
        g_pm_gpu_cur_opp    = voted_opp;
        g_pm_gpu_cur_bw     = voted_bw;
        __atomic_store_n(&g_pm_gpu_ready, 1u, __ATOMIC_RELEASE);
    }
    native_gpu_opp_info[2] = (voted_opp < 14u) ? (uint32_t)kPeridotOppMhz[voted_opp] : 0u;
    native_gpu_opp_info[3] = vote_fw_err;

    /* 7a-2: Non-legacy (A7xx) GMU_OOB_GPU_SET: set_new=30, ack_new=31, clear_new=31 */
    mmio_w32(m_base, g2h_clr_off, 1u << 31);
    mmio_w32(m_base, h2g_set_off, 1u << 30);
    uint32_t oob_ack = poll_set_mask(m_base, g2h_inf_off, 1u << 31, 50000u);
    if (oob_ack & (1u << 31)) {
        mmio_w32(m_base, g2h_clr_off, 1u << 31);
    }

    /* Wait briefly for GX GDSC & clock to settle (A7XX SPTPRAC bit0=GX_GDSC_OFF, bit1=GX_CLK_OFF) */
    uint32_t spt_post = poll_clear_mask(m_base, sptprac_off, 0x3u, 20000u);
    uint32_t gx_post  = mmio_r32(c, 0x9034u);
    const bool gx_awake = ((oob_ack & (1u << 31)) != 0u && (spt_post & 0x3u) == 0u);
    IOLog("peridot-gpu: s7 vote=%d(err=0x%x) opp=%u(%uMHz) bw=%u oob=0x%x spt=0x%x->0x%x gx=0x%x->0x%x\n",
          static_cast<int>(vote_st), vote_fw_err, voted_opp, native_gpu_opp_info[2], voted_bw,
          oob_ack, spt_pre, spt_post, gx_pre, gx_post);
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S7a GX: v=%d(e=%x) oob=%x spt=%x->%x gx=%x->%x",
             static_cast<int>(vote_st), vote_fw_err, oob_ack, spt_pre, spt_post, gx_pre, gx_post);
    gpu_hud_set(6, gx_awake ? kGpuHudGreen : kGpuHudRed, hud_buf);

    /* Safety gate: NEVER touch GX MMIO (gpu_base) unless GX rail & clock are confirmed ON */
    if (!gx_awake) {
        IOLog("peridot-gpu: s7 GX not awake (skipping GX MMIO to avoid SError)\n");
        gpu_hud_set(9, kGpuHudRed, "FAIL @ S7a: GX rail/clock not awake (safe skip MMIO)");
        return;
    }

    uint32_t rbbm_st = gpu_r32(gpu_base, A740_RBBM_STATUS);
    uint32_t trust   = gpu_r32(gpu_base, A740_RBBM_SECVID_TRUST_CNTL);
    IOLog("peridot-gpu: s7 gx_alive rbbm=0x%x trust=0x%x\n", rbbm_st, trust);

    /* f221: Enable multi-chunk write-combined GPU BO pool before bringUp() so user BOs
     * skip per-page pmap_set_cache_attributes + scattered SMMU spans + per-submit WC reassert.
     * Default 1024 MiB on peridot's 6 GiB XNU DRAM; boot-arg peridot-gpu-pool=<MiB> overrides (0=off). */
    uint32_t pool_mib = 1024u;
    (void)PE_parse_boot_argn("peridot-gpu-pool", &pool_mib, sizeof(pool_mib));
    if (pool_mib > 2048u) pool_mib = 2048u;
    native_adreno_pool_mib = pool_mib;

    /* 7b: Build GPU 4K SMMU context: bank=0, asid=1, slot=1, user sid=0 ONLY
     * (sid1=0xffff skips secure SID 2 whose SMR write triggers external abort in NS VM) */
    const unsigned gpu_slots[2] = {1u, 2u};
    const uint16_t gpu_sids[2]  = {0u, 0xffffu};
    NativeAdrenoGmuContextReport gpu_ctx_rep{};
    IOReturn gctx_rc = g_gpu_ctx.bringUp(&smmu_io, /*bank=*/0u, /*asid=*/1u, gpu_slots, gpu_sids, nullptr, &gpu_ctx_rep);
    IOLog("peridot-gpu: s7 pool cfg=%uMiB got=%uMiB ch=%u st=0x%x wc=0x%x\n",
          native_adreno_pool_mib, native_adreno_pool_stats[0], native_adreno_pool_chunks,
          native_adreno_pool_status, native_adreno_pool_wc);
    IOLog("peridot-gpu: s7 gctx rc=0x%x step=%u ttbr0=0x%llx smr=0x%x s2cr=0x%x sctlr=0x%x\n",
          static_cast<unsigned>(gctx_rc), gpu_ctx_rep.step,
          static_cast<unsigned long long>(gpu_ctx_rep.ttbr0),
          gpu_ctx_rep.smr, gpu_ctx_rep.s2cr, gpu_ctx_rep.sctlr);
    if (gctx_rc != kIOReturnSuccess) {
        gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S7b CTX: rbbm=%x tr=%x gctx FAIL=0x%x(st=%u)",
                 rbbm_st, trust, static_cast<unsigned>(gctx_rc), gpu_ctx_rep.step);
        gpu_hud_set(7, kGpuHudRed, hud_buf);
        gpu_hud_set(9, kGpuHudRed, "FAIL @ S7b: GPU 4K SMMU context bringUp failed");
        return;
    }

    volatile uint8_t *gbuf_nc[GpuBufferCount]{};
    for (unsigned i = 0; i < GpuBufferCount; ++i) {
        const NativeAdrenoMemory &bm = g_gpu_ctx.buffer(i);
        const_cast<NativeAdrenoMemory &>(bm).publishForDevice(0, bm.bytes(), false);
        IOMemoryMap *nc = map_nc_ram(bm.spans()[0].physical, bm.bytes());
        if (!nc) {
            IOLog("peridot-gpu: s7 gpu nc map fail idx=%u\n", i);
            return;
        }
        g_keep_maps[13 + i] = nc;
        gbuf_nc[i] = reinterpret_cast<volatile uint8_t *>(static_cast<uintptr_t>(nc->getVirtualAddress()));
        volatile uint32_t *w = reinterpret_cast<volatile uint32_t *>(gbuf_nc[i]);
        for (size_t k = 0; k < bm.bytes() / 4u; ++k) w[k] = 0;
    }

    /* 7c: Load gen71100_sqe.fw (skipping first 4-byte header dword) into GpuSqeIova (0x100000) */
    if (!reinterpret_cast<uintptr_t>(native_adreno_sqe_firmware_image) || sqe_sz <= 4u || (sqe_sz - 4u) > GpuSqeBytes) {
        IOLog("peridot-gpu: s7 bad sqe image sz=%llu\n", static_cast<unsigned long long>(sqe_sz));
        return;
    }
    const size_t sqe_payload = static_cast<size_t>(sqe_sz - 4u);
    const uint8_t *sqe_src = native_adreno_sqe_firmware_image + 4u;
    volatile uint32_t *sqe_dst = reinterpret_cast<volatile uint32_t *>(gbuf_nc[0]);
    for (size_t off = 0; off < sqe_payload; off += 4u) {
        uint32_t word = static_cast<uint32_t>(sqe_src[off]) |
                        (static_cast<uint32_t>(sqe_src[off + 1]) << 8) |
                        (static_cast<uint32_t>(sqe_src[off + 2]) << 16) |
                        (static_cast<uint32_t>(sqe_src[off + 3]) << 24);
        sqe_dst[off / 4u] = word;
    }
    __asm__ volatile("dsb sy" ::: "memory");

    /* 7d: A7XX GPU register hw_init (aligned with Linux mainline a6xx_gpu.c A7XX path) */
    gpu_w32(gpu_base, A740_RBBM_GBIF_CLIENT_QOS_CNTL, 0x2120212u);
    gpu_w32(gpu_base, A740_UCHE_GBIF_GX_CONFIG, 0x10240e0u);
    gpu_w32(gpu_base, A740_RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffffu);
    gpu_w64(gpu_base, A740_UCHE_TRAP_BASE, 0x0001fffffffff000ULL);
    gpu_w64(gpu_base, A740_UCHE_WRITE_THRU_BASE, 0x0001fffffffff000ULL);
    gpu_w32(gpu_base, A740_RBBM_PERFCTR_CNTL, 0x1u);
    gpu_w32(gpu_base, A740_RBBM_INTERFACE_HANG_INT_CNTL, (1u << 30) | 0xcfffffu);
    gpu_w32(gpu_base, A740_UCHE_CLIENT_PF, 0x84u);
    gpu_w32(gpu_base, A740_UCHE_CMDQ_CONFIG, 0x6690eu);
    gpu_w64(gpu_base, A740_UCHE_GMEM_RANGE_MIN, 0x01000000ULL);
    gpu_w64(gpu_base, A740_UCHE_GMEM_RANGE_MAX, 0x01000000ULL + 0x180000ULL - 1ULL);
    gpu_w32(gpu_base, A740_UCHE_CACHE_WAYS, 1u << 23);
    gpu_w32(gpu_base, A740_CP_AHB_CNTL, 0x1u);
    gpu_w32(gpu_base, A740_CP_APRIV_CNTL, 0x6fu);
    gpu_w32(gpu_base, A740_CP_BV_APRIV_CNTL, 0x0fu);
    gpu_w32(gpu_base, A740_CP_LPAC_APRIV_CNTL, 0x0fu);
    gpu_w32(gpu_base, A740_RB_CMP_DBG_ECO_CNTL, gpu_r32(gpu_base, A740_RB_CMP_DBG_ECO_CNTL) | (1u << 11));
    gpu_w32(gpu_base, A740_RBBM_CLOCK_CNTL, 0x0u);
    for (unsigned i = 0; i < NATIVE_ADRENO_A740_HWCG_COUNT; ++i) {
        gpu_w32(gpu_base, NativeAdrenoA740Hwcg[i][0], NativeAdrenoA740Hwcg[i][1]);
    }
    gpu_w32(gpu_base, A740_CP_PROTECT_CNTL, 0x7u);
    for (unsigned i = 0; i < NATIVE_ADRENO_A740_PROTECT_COUNT; ++i) {
        gpu_w32(gpu_base, A740_CP_PROTECT + NativeAdrenoA740Protect[i][0], NativeAdrenoA740Protect[i][1]);
    }
    gpu_w32(gpu_base, A740_RBBM_INT_CLEAR_CMD, 0xffffffffu);
    IOLog("peridot-gpu: s7 hwinit ok sqe=%zu\n", sqe_payload);
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S7b CTX: rbbm=%x tr=%x gctx=0(b0) sqe=%zu hw=OK",
             rbbm_st, trust, sqe_payload);
    gpu_hud_set(7, kGpuHudGreen, hud_buf);

    /* Attach ring + build pwrup_reglist + program SQE base & release SQE reset */
    g_gpu_win.base = gpu_base; g_gpu_win.bytes = 0x40000u;
    NativeAdrenoRingIo cp_io{&g_gpu_win, gpu_reg_w32, gpu_reg_r32, gpu_reg_bar, nullptr, nullptr};
    NativeAdrenoRingCache ring_cache{nullptr, nc_publish, nc_acquire};

    IOReturn ring_rc = g_gpu_ring.attach(&cp_io, &ring_cache,
                                         const_cast<uint8_t *>(gbuf_nc[1]), GpuRingBytes, GpuRingIova,
                                         const_cast<uint8_t *>(gbuf_nc[2]), GpuPageBytes, GpuMemptrsIova);
    gpu_w64(gpu_base, A740_CP_BV_RB_RPTR_ADDR, GpuMemptrsIova + 8ULL);

    size_t pwrup_written = 0;
    IOReturn pwrup_rc = NativeAdrenoPwrupList::buildA7xx(gpu_reg_r32, &g_gpu_win,
                                                         reinterpret_cast<uint8_t *>(g_state->pwrup_stage_buf),
                                                         GpuPageBytes, &pwrup_written);
    if (pwrup_rc == kIOReturnSuccess) {
        volatile uint32_t *pw_dst = reinterpret_cast<volatile uint32_t *>(gbuf_nc[3]);
        const size_t pw_words = (pwrup_written + 3u) / 4u;
        for (size_t i = 0; i < pw_words; ++i) pw_dst[i] = g_state->pwrup_stage_buf[i];
    }
    __asm__ volatile("dsb sy" ::: "memory");

    gpu_w64(gpu_base, A740_CP_SQE_INSTR_BASE, GpuSqeIova);
    gpu_w32(gpu_base, A740_CP_SQE_CNTL, 0x1u);

    uint32_t start_fence = 0, obs1 = 0;
    NativeAdrenoRingFence w1 = NativeAdrenoRingFenceArgument;
    IOReturn cp_rc = kIOReturnError;
    NativeAdrenoRingClock rclk{nullptr, ring_now_us, ring_idle_us};

    if (ring_rc == kIOReturnSuccess && pwrup_rc == kIOReturnSuccess) {
        NativeAdrenoCpInitConfig cp_cfg{GpuSqeIova, GpuPwrupIova, /*sqe_base_programmed=*/1u};
        cp_rc = g_cp_init.run(&cp_io, &g_gpu_ring, &cp_cfg, &start_fence);
        if (cp_rc == kIOReturnSuccess) {
            w1 = g_gpu_ring.wait(start_fence, &rclk, 500000u, &obs1);
        }
    }

    /* 7e: Hardware execution proof! PM4 CP_MEM_WRITE (0x3d) -> 0xA735CAFE @ GpuScratchIova (0x302000) */
    uint32_t mw_fence = 0, obs2 = 0, scratch_val = 0;
    NativeAdrenoRingFence w2 = NativeAdrenoRingFenceArgument;
    IOReturn mw_rc = kIOReturnNotReady;
    if (w1 == NativeAdrenoRingFenceComplete) {
        uint32_t hdr = 0;
        if (AdrenoPM4Type7(/*CP_MEM_WRITE=*/0x3du, 3u, &hdr) == AdrenoPM4Success) {
            uint32_t pkt[4] = {
                hdr,
                static_cast<uint32_t>(GpuScratchIova),
                static_cast<uint32_t>(GpuScratchIova >> 32),
                0xA735CAFEu
            };
            mw_rc = g_gpu_ring.submit(pkt, 4u, &mw_fence);
            if (mw_rc == kIOReturnSuccess) {
                w2 = g_gpu_ring.wait(mw_fence, &rclk, 500000u, &obs2);
                __asm__ volatile("dsb sy" ::: "memory");
                scratch_val = *reinterpret_cast<volatile uint32_t *>(gbuf_nc[4]);
            }
        }
    }

    uint32_t cb0_fsr = mmio_r32(s_base, 0x20058u);
    uint64_t cb0_far = mmio_r64(s_base, 0x20060u);
    IOLog("peridot-gpu: s7 ring=0x%x pwrup=0x%x(%zu) cp=0x%x w1=%d(f=%u/%u) mw=0x%x w2=%d(f=%u/%u) scratch=0x%08x\n",
          static_cast<unsigned>(ring_rc), static_cast<unsigned>(pwrup_rc), pwrup_written,
          static_cast<unsigned>(cp_rc), static_cast<int>(w1), start_fence, obs1,
          static_cast<unsigned>(mw_rc), static_cast<int>(w2), mw_fence, obs2, scratch_val);

    const bool s7_pass = (w1 == NativeAdrenoRingFenceComplete && w2 == NativeAdrenoRingFenceComplete && scratch_val == 0xA735CAFEu);
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S7c PM4: rg=%x cp=%x w1=%d(%u/%u) w2=%d(%u/%u) scr=0x%08x",
             static_cast<unsigned>(ring_rc), static_cast<unsigned>(cp_rc),
             static_cast<int>(w1), start_fence, obs1,
             static_cast<int>(w2), mw_fence, obs2, scratch_val);
    gpu_hud_set(8, s7_pass ? kGpuHudGreen : kGpuHudRed, hud_buf);

    if (w1 != NativeAdrenoRingFenceComplete || w2 != NativeAdrenoRingFenceComplete) {
        uint32_t st[NativeAdrenoRingStallWords]{};
        (void)g_gpu_ring.stallState(st);
        IOLog("peridot-gpu: s7 diag rbbm=0x%x int0=0x%x hwf=0x%x cpst=0x%x prot=0x%x r/w=%u/%u cb0_fsr=0x%x far=0x%llx\n",
              st[0], st[4], st[5], st[6], st[7], st[8], st[9], cb0_fsr, static_cast<unsigned long long>(cb0_far));
        gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "DIAG: rbbm=%x int0=%x hwf=%x cp=%x rw=%u/%u fsr=%x",
                 st[0], st[4], st[5], st[6], st[8], st[9], cb0_fsr);
        gpu_hud_set(9, kGpuHudRed, hud_buf);
    } else {
        gpu_w32(gpu_base, A740_RBBM_INT_CLEAR_CMD, 0xffffffffu);
        __asm__ volatile("dsb sy" ::: "memory");
        (void)g_gpu_irq.attach(&cp_io);
        uint32_t programmed_mask = 0;
        IOReturn mask_rc = g_gpu_irq.programMask(&programmed_mask);
        uint32_t raw_mask_rb = 0;
        (void)gpu_reg_r32(&g_gpu_win, 0x0038u, &raw_mask_rb);
        native_gpu_irq[6] = raw_mask_rb;
        uint32_t irq_enable = 1u;
        (void)PE_parse_boot_argn("peridot-gpu-irq", &irq_enable, sizeof(irq_enable));
        uint32_t pause_arg = 0u;
        if (PE_parse_boot_argn("gpu-pause-us", &pause_arg, sizeof(pause_arg)) &&
            pause_arg >= 50u && pause_arg <= 20000u) {
            g_gpu_pause_us = pause_arg;
        }
        native_gpu_idle_stats[3] = g_gpu_pause_us;
        if (irq_enable != 0u && mask_rc == kIOReturnSuccess && armcpu_spi_attach != nullptr) {
            /* SM8635 kgsl_3d0_irq = GIC SPI 300 (0x12c) LEVEL_HIGH -> INTID 332 */
            uint32_t irq_rb = 0u;
            uint64_t irq_router = 0u;
            int irc = armcpu_spi_attach(332u, false, peridot_gpu_irq, &g_gpu_irq, &irq_rb, &irq_router);
            native_gpu_irq[5] = irq_rb;
            if (irc == 0) {
                g_gpu_irq_attached = true;
                native_gpu_irq[0] = 1u;
                IOLog("peridot-gpu: GIC SPI 300 (INTID 332) attached! mask_rc=0x%x mask=0x%x raw=0x%x rb=0x%x router=0x%llx pause_us=%u\n",
                      static_cast<uint32_t>(mask_rc), programmed_mask, raw_mask_rb, irq_rb,
                      static_cast<unsigned long long>(irq_router), g_gpu_pause_us);
            } else {
                native_gpu_irq[0] = 3u;
                IOLog("peridot-gpu: GIC SPI 300 attach failed rc=%d\n", irc);
            }
        } else {
            gpu_w32(gpu_base, 0x0038u, 0u);
            native_gpu_irq[0] = (mask_rc != kIOReturnSuccess) ? 5u : 2u;
            IOLog("peridot-gpu: GIC SPI 300 skipped en=%u mask_rc=0x%x raw=0x%x\n",
                  irq_enable, static_cast<uint32_t>(mask_rc), raw_mask_rb);
        }
        uint32_t end_gfsr = mmio_r32(s_base, 0x48u);
        IOLog("peridot-gpu: s7 SUCCESS! Adreno 735 HW CP/SQE/PM4 verified! cb0_fsr=0x%x gfsr=0x%x\n",
              cb0_fsr, end_gfsr);
        gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "%s Adreno 735 CP/SQE/PM4 scr=0x%08x cb0=%x gfsr=%x",
                 s7_pass ? "PASS!" : "MISMATCH!", scratch_val, cb0_fsr, end_gfsr);
        gpu_hud_set(9, s7_pass ? kGpuHudGreen : kGpuHudYel, hud_buf);
    }

    if (stage < 8 || w1 != NativeAdrenoRingFenceComplete || w2 != NativeAdrenoRingFenceComplete) return;

    /* ---- Stage 8: ZAP + Timer + NativeAdrenoSubmit (IB1 HW Proof) + native_adreno_publish + AGXAccelerator ---- */
    (void)peridot_load_zap_shader(gpu_base, g_gpu_ring, rclk);

    NativeAdrenoTimer::setGmuBaseDelta(SHENG_GMU_CORE_GPU_DELTA);
    g_state->gmu_time_win = {m_base, 0x37000u};
    g_state->time_io = {&g_state->gmu_time_win, gmu_time_r32};
    IOReturn tm_rc = g_state->gpu_timer.attach(&g_state->time_io, NativeAdrenoTimeGmu);
    uint64_t t0 = 0, t1 = 0;
    if (tm_rc == kIOReturnSuccess) {
        (void)g_state->gpu_timer.read(&t0);
        IODelay(200);
        (void)g_state->gpu_timer.read(&t1);
    }

    /* 8b: Attach NativeAdrenoSubmit and execute a real Secondary IB1 writing 0xA7358888 to GpuScratchIova */
    NativeAdrenoVm *vm = g_gpu_ctx.vm();
    IOReturn sub_att = g_state->gpu_submit.attach(vm, &g_gpu_ring);
    IOReturn ib_alloc = kIOReturnError, ib_map_rc = kIOReturnError, ib_sub_rc = kIOReturnError, ib_wait_rc = kIOReturnError;
    uint64_t ib_handle = 0;
    uint32_t ib_fence = 0, ib_val = 0;
    if (sub_att == kIOReturnSuccess && vm) {
        ib_alloc = g_state->ib_mem.allocate(GpuPageBytes, 40u, true, GpuPageBytes);
        if (ib_alloc == kIOReturnSuccess) {
            uint32_t *ib_w = reinterpret_cast<uint32_t *>(g_state->ib_mem.mapping());
            if (ib_w) {
                bzero(ib_w, GpuPageBytes);
                uint32_t mw_hdr = 0;
                (void)AdrenoPM4Type7(/*CP_MEM_WRITE=*/0x3du, 3u, &mw_hdr);
                ib_w[0] = mw_hdr;
                ib_w[1] = static_cast<uint32_t>(GpuScratchIova);
                ib_w[2] = static_cast<uint32_t>(GpuScratchIova >> 32);
                ib_w[3] = 0xA7358888u;
                (void)g_state->ib_mem.publishForDevice(0, GpuPageBytes, false);
                ib_map_rc = vm->map(&g_state->ib_mem, 0u, 0x20000000ULL, 3u, 0u, 2u, &ib_handle);
                if (ib_map_rc == kIOReturnSuccess) {
                    NativeAdrenoSubmitBuffer sb{ib_handle, 0x20000000ULL, 16u};
                    ib_sub_rc = g_state->gpu_submit.submit(&sb, 1u, 0u, &ib_fence);
                    if (ib_sub_rc == kIOReturnSuccess) {
                        ib_wait_rc = g_state->gpu_submit.wait(ib_fence, &rclk, 500000u);
                        __asm__ volatile("dsb sy" ::: "memory");
                        ib_val = *reinterpret_cast<volatile uint32_t *>(gbuf_nc[4]);
                    }
                    if (ib_wait_rc == kIOReturnSuccess) {
                        (void)vm->unmap(ib_handle);
                    }
                }
            }
        }
    }

    if (ib_wait_rc != kIOReturnSuccess) {
        uint32_t st[NativeAdrenoRingStallWords]{};
        (void)g_gpu_ring.stallState(st);
        uint32_t cb0_fsr8 = mmio_r32(s_base, 0x20058u);
        uint64_t cb0_far8 = mmio_r64(s_base, 0x20060u);
        volatile uint32_t *mp = reinterpret_cast<volatile uint32_t *>(gbuf_nc[2]);
        IOLog("peridot-gpu: s8 diag rbbm=0x%x int0=0x%x hwf=0x%x cpst=0x%x prot=0x%x r/w=%u/%u cb0_fsr=0x%x far=0x%llx\n",
              st[0], st[4], st[5], st[6], st[7], st[8], st[9], cb0_fsr8, static_cast<unsigned long long>(cb0_far8));
        IOLog("peridot-gpu: s8 diag2 ib1=0x%llx(%u) bv_r=%u bv_ib1=0x%llx(%u) mp=[%u,%u,%u,%u]\n",
              (static_cast<unsigned long long>(st[11]) << 32) | st[10], st[12],
              st[16],
              (static_cast<unsigned long long>(st[18]) << 32) | st[17], st[19],
              mp[0], mp[1], mp[2], mp[3]);
    }

    /* 8b2: Hardware bidirectional IO-coherence probe (f147): prove A735 behind dma-coherent SMMU
     * snoops CPU dirty cache lines (CPU->GPU) AND invalidates/updates CPU cache lines on GPU writes
     * (GPU->CPU) with zero software cache maintenance, avoiding ~60 ms/frame publishMapped/acquireImported.
     * Opt-out escape hatch: boot-arg peridot-gpu-nocoh=1. */
    uint32_t nocoh_arg = 0u;
    (void)PE_parse_boot_argn("peridot-gpu-nocoh", &nocoh_arg, sizeof(nocoh_arg));
    uint32_t coh_ok = 0u, coh_c2g = 0u, coh_g2c = 0u;
    if (nocoh_arg == 0u && sub_att == kIOReturnSuccess && ib_wait_rc == kIOReturnSuccess &&
        ib_val == 0xA7358888u && vm && g_state->ib_mem.mapping()) {
        constexpr uint64_t CohIova = 0x20004000ULL;
        if (g_state->coh_mem.allocate(GpuPageBytes, 40u, true, GpuPageBytes) == kIOReturnSuccess) {
            volatile uint32_t *coh_w = reinterpret_cast<volatile uint32_t *>(g_state->coh_mem.mapping());
            uint32_t *ib_w = reinterpret_cast<uint32_t *>(g_state->ib_mem.mapping());
            if (coh_w && ib_w) {
                /* Seed DRAM with sentinel values that differ from the dirty CPU cache values below. */
                coh_w[0] = 0x11111111u;
                coh_w[1] = 0x22222222u;
                (void)g_state->coh_mem.publishForDevice(0, GpuPageBytes, true);
                *reinterpret_cast<volatile uint32_t *>(gbuf_nc[4]) = 0u;
                __asm__ volatile("dsb sy" ::: "memory");

                uint64_t coh_handle = 0u, ib2_handle = 0u;
                /* Map coh_mem as Write-Back (1) + Inner-Shareable (3) + RW (3). */
                if (vm->map(&g_state->coh_mem, 0u, CohIova, 3u, 1u, 3u, &coh_handle) == kIOReturnSuccess) {
                    bzero(ib_w, GpuPageBytes);
                    uint32_t m2m_hdr = 0u, mw_hdr = 0u;
                    (void)AdrenoPM4Type7(/*CP_MEM_TO_MEM=*/0x73u, 5u, &m2m_hdr);
                    (void)AdrenoPM4Type7(/*CP_MEM_WRITE=*/0x3du, 3u, &mw_hdr);
                    /* Pkt 1: GPU reads CohIova[0] (WB+ISH) -> writes GpuScratchIova (NC) */
                    ib_w[0] = m2m_hdr;
                    ib_w[1] = 0u;
                    ib_w[2] = static_cast<uint32_t>(GpuScratchIova);
                    ib_w[3] = static_cast<uint32_t>(GpuScratchIova >> 32);
                    ib_w[4] = static_cast<uint32_t>(CohIova);
                    ib_w[5] = static_cast<uint32_t>(CohIova >> 32);
                    /* Pkt 2: GPU writes 0xC04E0002 -> CohIova[1] (WB+ISH) */
                    ib_w[6] = mw_hdr;
                    ib_w[7] = static_cast<uint32_t>(CohIova + 4ULL);
                    ib_w[8] = static_cast<uint32_t>((CohIova + 4ULL) >> 32);
                    ib_w[9] = 0xC04E0002u;
                    (void)g_state->ib_mem.publishForDevice(0, GpuPageBytes, false);

                    if (vm->map(&g_state->ib_mem, 0u, 0x20000000ULL, 3u, 0u, 2u, &ib2_handle) == kIOReturnSuccess) {
                        /* Suppress software publishMapped/acquireImported on coh_mem during the probe
                         * so we prove genuine hardware snooping with zero false positives. */
                        native_adreno_io_coherent = 1u;
                        /* Write dirty CPU cache lines with NO dc cvac / dc civac! */
                        coh_w[0] = 0xC04E0001u;
                        coh_w[1] = 0xDEAD0002u;
                        __asm__ volatile("dsb ishst" ::: "memory");

                        NativeAdrenoSubmitBuffer sb2{ib2_handle, 0x20000000ULL, 40u};
                        uint32_t coh_fence = 0u;
                        IOReturn csub = g_state->gpu_submit.submit(&sb2, 1u, 0u, &coh_fence);
                        IOReturn cwait = (csub == kIOReturnSuccess)
                                             ? g_state->gpu_submit.wait(coh_fence, &rclk, 500000u)
                                             : csub;
                        __asm__ volatile("dsb ish" ::: "memory");
                        if (cwait == kIOReturnSuccess) {
                            coh_c2g = *reinterpret_cast<volatile uint32_t *>(gbuf_nc[4]);
                            coh_g2c = coh_w[1];
                            if (coh_c2g == 0xC04E0001u && coh_g2c == 0xC04E0002u) {
                                coh_ok = 1u;
                            }
                        }
                        native_adreno_io_coherent = coh_ok;
                        /* Restore GpuScratchIova to 0xA7358888 for any downstream observer */
                        *reinterpret_cast<volatile uint32_t *>(gbuf_nc[4]) = 0xA7358888u;
                        __asm__ volatile("dsb sy" ::: "memory");
                        if (cwait == kIOReturnSuccess) {
                            (void)vm->unmap(ib2_handle);
                        }
                    }
                    (void)vm->unmap(coh_handle);
                }
            }
        }
    }
    native_adreno_io_coherent = coh_ok;
    IOLog("peridot-gpu: s8b2 io_coherent=%u (nocoh=%u c2g=0x%08x g2c=0x%08x)\n",
          coh_ok, nocoh_arg, coh_c2g, coh_g2c);

    /* 8c: Populate Adreno 735 (gen71100) ABI DeviceInfo and publish NativeAdrenoGpu */
    g_state->dev_info = {};
    g_state->dev_info.chip_id          = SHENG_GMU_CHIP_ID;
    g_state->dev_info.gmem_bytes       = 0x180000u;
    g_state->dev_info.gmem_base        = 0x01000000ULL;
    g_state->dev_info.uche_trap_base   = 0x0001fffffffff000ULL;
    /* PERIDOT_F374_GPU_VA_12G: 12 GiB GPU SMMU aperture (0x08000000..0x300000000) */
    g_state->dev_info.va_start         = 0x08000000ULL;
    g_state->dev_info.va_size          = 0x2f8000000ULL;
    g_state->dev_info.highest_bank_bit = 16u;
    g_state->dev_info.ubwc_swizzle     = 3u;
    g_state->dev_info.macrotile_mode   = 0u;
    g_state->dev_info.ubwc_version     = 4u;
    g_state->dev_info.flags            = NativeAdrenoDeviceClientIova;
    g_state->ring_clk = rclk;

    IOReturn pub_rc = kIOReturnNotReady;
    if (sub_att == kIOReturnSuccess && ib_wait_rc == kIOReturnSuccess && ib_val == 0xA7358888u) {
        pub_rc = native_adreno_publish(vm, &g_state->gpu_submit, &g_gpu_ring,
                                       &g_state->ring_clk,
                                       (tm_rc == kIOReturnSuccess) ? &g_state->gpu_timer : nullptr,
                                       &g_state->dev_info, 36u, 40u);
    }

    /* 8d: Instantiate & publish AGXAccelerator : IOAcceleratorES (gated by peridot-gpu-agx=1 until NativeAdrenoMetal.bundle is staged) */
    int agx_pub = 0;
    if (agx_enable == 1u && pub_rc == kIOReturnSuccess && agx_meta_ok) {
        IOService *acc = native_adreno_accelerator_allocate();
        if (acc && acc->init()) {
            acc->setName("AGXAccelerator");
            acc->setProperty("IOClass", "AGXAccelerator");
            acc->setProperty("MetalPluginName", "NativeAdrenoMetal");
            acc->setProperty("MetalPluginClassName", "NativeAdrenoMetalDevice");
            acc->setProperty("model", "Adreno 735");
            acc->setProperty("NativeSandboxGrantProcess", "*");
            if (acc->attach(IOService::getPlatform())) {
                acc->registerService();
                g_state->agx_service = acc;
                agx_pub = 1;
            } else {
                acc->release();
            }
        } else if (acc) {
            acc->release();
        }
    }

    IOLog("peridot-gpu: s8 tm=0x%x(dt=%llu) sub=0x%x/0x%x/0x%x/0x%x(f=%u ib=0x%08x) pub=0x%x agx=%d\n",
          static_cast<unsigned>(tm_rc), static_cast<unsigned long long>(t1 - t0),
          static_cast<unsigned>(sub_att), static_cast<unsigned>(ib_map_rc),
          static_cast<unsigned>(ib_sub_rc), static_cast<unsigned>(ib_wait_rc),
          ib_fence, ib_val, static_cast<unsigned>(pub_rc), agx_pub);
    const bool s8_ib_ok = (sub_att == kIOReturnSuccess && ib_wait_rc == kIOReturnSuccess && ib_val == 0xA7358888u);
    gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "S8b IB1: tm=%x(dt=%llu) sub=%x/%x/%x/%x ib=0x%08x pub=%x coh=%u",
                     static_cast<unsigned>(tm_rc), static_cast<unsigned long long>(t1 - t0),
                     static_cast<unsigned>(sub_att), static_cast<unsigned>(ib_map_rc),
                     static_cast<unsigned>(ib_sub_rc), static_cast<unsigned>(ib_wait_rc),
                     ib_val, static_cast<unsigned>(pub_rc), coh_ok);
    gpu_hud_set(9, (s8_ib_ok && pub_rc == kIOReturnSuccess) ? kGpuHudGreen : kGpuHudRed, hud_buf);
    if (pub_rc == kIOReturnSuccess) {
        gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "PASS! S8 IB1=0x%08x NativeAdrenoGpu=OK agx=%d(gate=%u)",
                         ib_val, agx_pub, agx_enable);
        /* L9 already has S8b result */ (void)hud_buf;
    } else {
        uint32_t cb0_fsr8 = mmio_r32(s_base, 0x20058u);
        gpu_hud_snprintf(hud_buf, sizeof(hud_buf), "FAIL @ S8: ib=0x%08x wrc=0x%x pub=0x%x cb0_fsr=0x%x",
                         ib_val, static_cast<unsigned>(ib_wait_rc), static_cast<unsigned>(pub_rc), cb0_fsr8);
        gpu_hud_set(9, kGpuHudRed, hud_buf);
    }
    if (pub_rc == kIOReturnSuccess && agx_pub == 1) {
        IOLog("peridot-gpu: s8 SUCCESS! NativeAdrenoGpu + AGXAccelerator published (IB1=0x%08x)\n", ib_val);
    }
}

extern "C" __attribute__((weak))
int boot_log_export_put(uint32_t, uint32_t, uint32_t, const void *, uint32_t) {
    return -1;
}
