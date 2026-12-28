// SPDX-License-Identifier: BSD-2-Clause-Patent
// Late probe for the offline AppleKeyStoreState stand-in (offline-key-events=1 + sheng-aks=1).
#include <IOKit/IOService.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

extern kmod_info_t g_kernel_kmod_info;
extern "C" void native_keyevents_static_init(void) __asm__("__GLOBAL__sub_I_NativeKeyStoreEvents.cpp");
extern "C" IOService *native_keyevents_allocate(void);

extern "C" {
volatile uint32_t native_aks_stage = 0;
volatile uint32_t native_aks_opens = 0;
volatile uint32_t native_aks_calls = 0;
volatile uint32_t native_aks_refused = 0;
volatile int32_t  native_aks_last_rc = 0;
volatile uint32_t native_aks_last_sel = 0;
}

static IOService *activeKeyStore = nullptr;

extern "C" bool native_aks_state_enabled(void) {
    unsigned enabled = 0;
    PE_parse_boot_argn("sheng-aks", &enabled, sizeof(enabled));
    return enabled == 1;
}

extern "C" uint32_t native_aks_lock_state(void) {
    // 0 = unlocked, no passcode.
    return 0;
}

extern "C" void native_aks_opened(void) {
    __atomic_fetch_add(&native_aks_opens, 1, __ATOMIC_RELAXED);
}

extern "C" void native_aks_call(uint32_t selector, int32_t result) {
    __atomic_fetch_add(&native_aks_calls, 1, __ATOMIC_RELAXED);
    native_aks_last_sel = selector;
    native_aks_last_rc = result;
}

extern "C" void native_keyevents_open_refused(void) {
    __atomic_fetch_add(&native_aks_refused, 1, __ATOMIC_RELAXED);
}

extern "C" void native_keystore_probe(void) {
    if (native_aks_stage) return;
    unsigned enabled = 0;
    PE_parse_boot_argn("offline-key-events", &enabled, sizeof(enabled));
    if (enabled != 1) { native_aks_stage = 1; return; }
    native_aks_stage = 2;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { native_aks_stage = 3; return; }
    native_keyevents_static_init();
    OSMetaClass::postModLoad(handle);
    native_aks_stage = 4;
    IOService *parent = IOService::getResourceService();
    IOService *svc = native_keyevents_allocate();
    bool attached = false, started = false;
    if (svc && parent && svc->init()) {
        attached = svc->attach(parent);
        if (attached) started = svc->start(parent);
    }
    if (started) {
        activeKeyStore = svc;
        native_aks_stage = 10;
    } else {
        native_aks_stage = 5;
        if (attached) svc->detach(parent);
        OSSafeReleaseNULL(svc);
    }
}
