/* F317 SC6530C / 1130:c000, local ARM integration only.
 * No turn-on operation, boot image or physical current acknowledgement. */
#if !defined(DM_APP_CHARGE) || defined(INSTALL) || defined(DM_UNIT_TEST) || \
    defined(DM317_STOP_BENCH) || defined(__thumb__)
#error Only for the ARM charge link
#endif
#include "common.h"
#include "syscode.h"
#include "manager.h"

#define DM317_STOP_LINK 1
#define STOP_REG(a) MEM4(a)
#include "../src/stop_regs.inc"

/* A partial sequence is never resumed from an assumed intermediate state.
 * Preserve the first failure for inspection, including issued/checked bits. */
static bool failed;
bool f317_inhibit(void) {
    unsigned control;
    __asm__ volatile("mrs %0,cpsr" : "=r"(control) :: "memory");
    control &= 0xdfu;
    if ((control & 31u)!=31u || sys_data.chip_id!=0x6530c000u ||
        sys_data.lcd_id!=0x7565u || failed) return false;
    set_cpsr_c(0xdfu);
    stop59Reset();
    stop59.result=stop59Issue();
    bool ok=stop59.result==S59_CC_READBACK || stop59.result==S59_LOW_READBACK ||
            stop59.result==S59_ALREADY_LOW;
    if (ok) {
        /* Even a pre-existing low GPIO59 needs all three outputs and CTRL0.
         * This includes the low-at-boot case where no command was written. */
        monitorPause();
        ok=stop59.faults==0;
    }
    failed=!ok;
    set_cpsr_c(control);
    return ok;
}
