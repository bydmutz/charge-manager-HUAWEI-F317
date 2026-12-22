/* Low-battery protection logic (host side, portable).
 *
 * Pure threshold state machine fed once per fresh filtered pack
 * reading (about 1 Hz on the DM-317). The host owns everything else:
 * ADC sampling/filtering, the save prompt UI, the actual save call
 * and power-off. Reference integration (MUTZOUND DM-317):
 *   filtered <= 3400 mV persistent  -> warn "BATERIA BAJA"
 *   filtered <= 3200 mV persistent  -> LB_SAVE: prompt for a slot
 *                                      (default: current slot, ~15 s)
 *   filtered <= 3100 mV persistent  -> LB_OFF (save first if latched
 *                                      save not done yet)
 * Recovery >= 3500 mV persistent clears every counter and the latch.
 * With USB present the caller should not feed readings at all (the
 * manager is charging; under-voltage sampled on USB is meaningless).
 * Temperature faults are handled by the charge manager profile, not
 * here.
 *
 * Ni-MH 3-cell context: 3100 mV ~= 1.03 V/cell shutdown floor,
 * 3400 mV warning, 3200 mV autosave. Adjust per chemistry/board. */
#ifndef GESTOR_LOW_BATTERY_LOGIC_H
#define GESTOR_LOW_BATTERY_LOGIC_H
#include <stdbool.h>

#ifndef LB_WARN_MV
#define LB_WARN_MV 3400u
#endif
#ifndef LB_SAVE_MV
#define LB_SAVE_MV 3200u
#endif
#ifndef LB_OFF_MV
#define LB_OFF_MV 3100u
#endif
#ifndef LB_RECOVER_MV
#define LB_RECOVER_MV 3500u
#endif

typedef enum { LB_NONE, LB_WARN, LB_SAVE, LB_OFF } lb_action;

typedef struct {
    unsigned below;     /* consecutive <= LB_WARN_MV  */
    unsigned saveBelow; /* consecutive <= LB_SAVE_MV  */
    unsigned offBelow;  /* consecutive <= LB_OFF_MV   */
    unsigned above;     /* consecutive >= LB_RECOVER_MV */
    unsigned saveLatched; /* autosave already done this discharge */
} lb_state;

static inline void lb_init(lb_state *s) {
    s->below = s->saveBelow = s->offBelow = s->above = s->saveLatched = 0;
}

/* Call lb_mark_saved() after a successful autosave so the prompt
 * does not re-trigger on the same discharge. */
static inline void lb_mark_saved(lb_state *s) { s->saveLatched = 1; }

static inline lb_action lb_update(lb_state *s, unsigned filtered_mv, bool usb_present) {
    if (usb_present) {
        s->below = s->saveBelow = s->offBelow = 0;
        return LB_NONE;
    }
    s->below     = filtered_mv <= LB_WARN_MV    ? s->below + 1     : 0;
    s->saveBelow = filtered_mv <= LB_SAVE_MV    ? s->saveBelow + 1 : 0;
    s->offBelow  = filtered_mv <= LB_OFF_MV     ? s->offBelow + 1  : 0;
    s->above     = filtered_mv >= LB_RECOVER_MV ? s->above + 1     : 0;
    if (s->above >= 3) {
        s->below = s->saveBelow = s->offBelow = s->above = 0;
        s->saveLatched = 0;
        return LB_NONE;
    }
    if (s->offBelow >= 5) return LB_OFF;
    if (s->saveBelow >= 3 && !s->saveLatched) return LB_SAVE;
    if (s->below >= 3) return LB_WARN;
    return LB_NONE;
}

#endif /* GESTOR_LOW_BATTERY_LOGIC_H */
