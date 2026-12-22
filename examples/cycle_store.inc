/* Optional one-use cycle record. No erase or provisioning path here.
 * Only a future explicitly reserved layout can pass these checks.
 * Caller serializes flash operations. Never invoked from an interrupt. */
#include <stdbool.h>
#ifdef INSTALL
#error Cycle storage and installer must be separate
#endif
#define DM_SEAL 0x314c5943u
#define DM_SECTOR 0x32f000u
#define DM_PROGRAM 0x310000u

static bool consume_seal(void) {
    const uint32_t zero[4] = {0,0,0,0};
    if (__builtin_setjmp(fail_env)) {
        sfc_spiread(0);
        return false;
    }
    sfc_init();
    sfc_write(0, DM_SECTOR, zero, sizeof zero);
    sfc_spiread(0);
    for (unsigned i=0;i<sizeof zero;i+=4)
        if (MEM4(BASE+DM_SECTOR+i)!=0) return false;
    return true;
}

/* Save/restore the interrupt mask even on a flash timeout. */
__attribute__((target("arm"), noinline))
static unsigned cycle_cpsr(void) {
    unsigned value;
    __asm__ volatile("mrs %0,cpsr" : "=r"(value));
    return value;
}

bool f317_acquire_cycle(void) {
    unsigned control = cycle_cpsr() & 0xdfu;
    if ((control & 31u)!=31u || (BASE!=0 && BASE!=0x30000000u) ||
        sys_data.chip_id!=0x6530c000 || sys_data.lcd_id!=0x7565) return false;
    set_cpsr_c(0xdf);
    bool ok = false;
    unsigned header=BASE+DM_PROGRAM+4080, slot=BASE+DM_SECTOR;
    if (MEM4(header)==TAG && MEM4(header+4)==DM_SEAL &&
        MEM4(header+8)==DM_SECTOR && MEM4(header+12)==~DM_SECTOR &&
        MEM4(slot)==DM_SEAL && MEM4(slot+4)==~DM_SEAL &&
        MEM4(slot+8)==DM_SECTOR && MEM4(slot+12)==~DM_SECTOR) {
        ok=true;
        for (unsigned i=16;i<4096;i+=4)
            if (MEM4(slot+i)!=UINT32_MAX) {ok=false; break;}
        if (ok) ok=consume_seal();
    }
    set_cpsr_c(control);
    return ok;
}

/* Manual rearm: erase the reserved sector and provision a fresh seal.
 * Caller must first verify external power, pack presence and voltage /
 * temperature range. Only the reserved sector is erased. */
bool f317_rearm_cycle(void) {
    unsigned control = cycle_cpsr() & 0xdfu;
    if ((control & 31u)!=31u || (BASE!=0 && BASE!=0x30000000u) ||
        sys_data.chip_id!=0x6530c000 || sys_data.lcd_id!=0x7565) return false;
    set_cpsr_c(0xdf);
    volatile bool ok = false;
    unsigned header=BASE+DM_PROGRAM+4080;
    if (__builtin_setjmp(fail_env)) {
        sfc_spiread(0);
        set_cpsr_c(control);
        return false;
    }
    if (MEM4(header)==TAG && MEM4(header+4)==DM_SEAL &&
        MEM4(header+8)==DM_SECTOR && MEM4(header+12)==~DM_SECTOR) {
        static const unsigned seal[4]={DM_SEAL,~DM_SEAL,DM_SECTOR,~DM_SECTOR};
        sfc_init();
        sfc_erase(0,DM_SECTOR,0x20,3);
        sfc_spiread(0);
        ok=true;
        for (unsigned i=0;i<4096;i+=4)
            if (MEM4(BASE+DM_SECTOR+i)!=UINT32_MAX) {ok=false; break;}
        if (ok) {
            sfc_write(0,DM_SECTOR,seal,sizeof seal);
            sfc_spiread(0);
            ok = MEM4(BASE+DM_SECTOR)==DM_SEAL &&
                 MEM4(BASE+DM_SECTOR+4)==~DM_SEAL &&
                 MEM4(BASE+DM_SECTOR+8)==DM_SECTOR &&
                 MEM4(BASE+DM_SECTOR+12)==~DM_SECTOR;
        }
    }
    set_cpsr_c(control);
    return ok;
}
