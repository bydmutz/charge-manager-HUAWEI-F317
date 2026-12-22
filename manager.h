#ifndef DM317_MANAGER_H
#define DM317_MANAGER_H
#include <stdint.h>
#include <stdbool.h>
#include "factory.h"

/* Single owner, one cycle per boot. Units are physical, never ADC codes. */
enum dm_phase { DM_BOOT, DM_READY, DM_ARMED, DM_STARTING, DM_RUNNING, DM_VERIFY, DM_OBSERVED, DM_FAULT };
enum dm_cmd { DM_POLL, DM_START, DM_STOP };
enum dm_stop_reason { DM_NONE, DM_MANUAL, DM_EARLY, DM_HEATING, DM_PEAK, DM_ENTEL_DONE };
enum dm_error { DM_OK, DM_INHIBIT, DM_PROFILE, DM_INTERRUPTED, DM_SENSOR, DM_GAP,
    DM_GUARD, DM_RANGE, DM_CURRENT, DM_TIMEOUT, DM_DRIVE, DM_NO_RISE,
    DM_NO_BASELINE, DM_RESIDUAL, DM_COMMAND, DM_ENTEL_BLOCK, DM_CANCELLED };
typedef struct {
    int32_t min_mv, max_mv, min_mc, max_mc;
    int32_t min_charge_ua, max_charge_ua, uncertainty_ua;
    uint32_t gap_ms, rise_ms, duration_ms;
    /* Additional early inhibits only. No defaults or full-charge inference. */
    uint32_t early_ms;
    int32_t rise_mc, drop_mv;
    /* Timing and trim must come from the verified board profile.
     * No implicit assumption about the time units of the Huawei scheduler. */
    uint32_t poll_interval_ms, decision_interval_ms, initial_trim;
    uint16_t adc_table[16]; /* filled from both copies in the unit's NOR */
} dm_profile;
typedef struct {
    uint32_t seq, at_ms;
    int32_t pack_ua, pack_mv, pack_mc; /* positive current enters pack */
    /* path_open must be independent of the command's register readback. */
    bool present, external, calibrated, protected_path, path_open, terminated;
} dm_sample;
/* Only the independently measured path can supply these fields. The clock
 * and sequence belong to the current acquisition, not to the screen. */
typedef struct {
    uint32_t seq, at_ms;
    int32_t pack_ua;
    bool calibrated, protected_path, path_open, terminated;
} dm_path_sample;
typedef struct {
    enum dm_phase phase;
    enum dm_error error;
    enum dm_stop_reason reason;
    uint32_t start_ms, stop_ms, samples_after, peak_after_ms;
    int32_t before_ua, peak_after_ua;
    bool command_ack; /* digital readback only, never evidence of zero current */
} dm_report;
typedef struct {
    dm_profile limits;
    dm_sample last;
    dm_report report;
    uint32_t poll_ms, lease_end_ms, sealed_ms;
    int32_t coolest_mc, peak_mv;
    bool seen;
    et_manager entel;
} dm_manager;

/* Zero-initialized instance. Do not clear or re-arm on reconnect. */
const dm_report *dm_tick(dm_manager *m, enum dm_cmd cmd);
const dm_report *dm_tick_adc(dm_manager *m, enum dm_cmd cmd, const et_capture *capture);
void dm_abort(dm_manager *m, enum dm_error cause);

/* One call per OEM evaluation, separate from the faster physical watchdog.
 * Returns an OEM state or -1 for rejected input. Can only veto power. */
int dm_entel_evaluate(dm_manager *m, const uint16_t table[16], const et_frame *frame,
                      const uint16_t presence[5], const uint16_t auxiliary[5]);

/* Required board services. None are supplied by the virtual GPIO bench.
 * Inhibit requests a pause. True means only that the registers matched.
 * The path and current are checked independently via f317_read_pack.
 * Session acquisition must persist an interrupted-cycle marker before power.
 * Hardware must regulate, terminate and fail off independently of CPU progress.
 * A lease expires at an absolute deadline, never relative to driver return. */
bool f317_inhibit(void);
bool f317_validated_profile(dm_profile *out);
bool f317_acquire_cycle(void);
/* Manual rearm of the one-use seal. Caller verifies external power,
 * pack presence and voltage/temperature range before calling. */
bool f317_rearm_cycle(void);
bool f317_regulated_until(uint32_t deadline_ms);
bool f317_read_path(dm_path_sample *out);
bool f317_read_pack(const dm_profile *limits, const et_capture *capture, dm_sample *out);
uint32_t sys_timer_ms(void); /* fpdoom/syscomm.c */
#endif
