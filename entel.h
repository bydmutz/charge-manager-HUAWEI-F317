#ifndef DM317_ENTEL_H
#define DM317_ENTEL_H
#include <stdint.h>

/* F317 decision layer. State names describe firmware observations only.
 * In particular neither retries nor trim changes authorize a power request. */
enum et_state {
    ET_INVALID, ET_IDLE, ET_LOW_VOLTAGE, ET_CC, ET_PRE_TRICKLE, ET_PRE_FAST,
    ET_PRE_CHG_END, ET_TRICKLE_CHR, ET_FAST_CHR, ET_OVER_TEM, ET_LOW_TEM,
    ET_PAUSE, ET_RECOVER, ET_DONE, ET_FATAL
};
enum et_event { ET_CONNECT, ET_REMOVE, ET_SUSPEND, ET_RESUME };
typedef struct {
    uint32_t state, previous, total, cc, high_cc, pre, first, second, fast,
        streak, hot_count, thermal_count, hot_time, restart, cursor, count,
        head, last_fast_mv, trim, paused, recover, resume;
    uint16_t recent[5], window[360];
} et_manager;
typedef struct {
    uint16_t a0, a1_temp[4], a4[10];
} et_frame;
typedef struct {
    int32_t mv, temp, a4;
} et_reading;

int et_init(et_manager *, unsigned trim);
void et_event(et_manager *, enum et_event);
int et_convert(const uint16_t table[16], const et_frame *, et_reading *);
int et_present(const uint16_t a1[5]);
int et_aux(const uint16_t a6[5]);
int et_adjust_trim(unsigned code, unsigned direction);
int et_step(et_manager *, const et_reading *);
#endif
