#include "manager.h"

#define OBSERVE_MS 1800000u

static const dm_report *fault(dm_manager *m, enum dm_error cause) {
    dm_report *r = &m->report;
    if (r->phase != DM_FAULT) r->error = cause;
    r->phase = DM_FAULT;
    r->command_ack = f317_inhibit();
    return r;
}

void dm_abort(dm_manager *m, enum dm_error cause) {
    fault(m,cause==DM_OK ? DM_GUARD : cause);
}

static bool sane(const dm_profile *p) {
    return p->min_mv > 0 && p->max_mv > p->min_mv && p->max_mc > p->min_mc &&
        p->uncertainty_ua > 0 && p->min_charge_ua > p->uncertainty_ua &&
        (int64_t)p->max_charge_ua - p->min_charge_ua > 2LL*p->uncertainty_ua &&
        p->gap_ms && p->gap_ms < p->rise_ms && p->rise_ms < p->early_ms &&
        p->early_ms-p->rise_ms > p->gap_ms && p->early_ms < p->duration_ms &&
        p->rise_mc > 0 && p->rise_mc < (int64_t)p->max_mc-p->min_mc &&
        p->drop_mv > 0 && p->drop_mv < p->max_mv-p->min_mv &&
        p->gap_ms < OBSERVE_MS;
}

static bool in_band(const dm_profile *p, int32_t ua) {
    return (int64_t)ua - p->uncertainty_ua >= p->min_charge_ua &&
           (int64_t)ua + p->uncertainty_ua < p->max_charge_ua;
}

static const dm_report *stop(dm_manager *m, enum dm_stop_reason reason) {
    dm_report *r = &m->report;
    r->reason = reason;
    r->command_ack = f317_inhibit(); /* do not wait for a fresh sample */
    r->stop_ms = sys_timer_ms();
    if (!r->command_ack) return fault(m, DM_INHIBIT);
    if (r->phase != DM_RUNNING || r->stop_ms < m->poll_ms ||
        r->stop_ms >= m->lease_end_ms ||
        r->stop_ms - m->last.at_ms > m->limits.gap_ms ||
        !in_band(&m->limits, m->last.pack_ua)) return fault(m, DM_NO_BASELINE);
    r->before_ua = m->last.pack_ua;
    r->phase = DM_VERIFY;
    return r;
}

int dm_entel_evaluate(dm_manager *m, const uint16_t table[16], const et_frame *frame,
                      const uint16_t presence[5], const uint16_t auxiliary[5]) {
    et_reading r;
    if (!presence || !auxiliary || et_present(presence)!=1 || et_aux(auxiliary)!=0 ||
        et_convert(table,frame,&r)<0) {
        fault(m, DM_SENSOR);
        return -1;
    }
    int state=et_step(&m->entel,&r);
    if (m->report.phase==DM_FAULT) return state;
    switch (state) {
    case ET_CC: case ET_PRE_FAST: case ET_FAST_CHR: case ET_PRE_TRICKLE:
    case ET_PRE_CHG_END:
        break;
    case ET_DONE:
        if (m->report.phase!=DM_VERIFY && m->report.phase!=DM_OBSERVED)
            stop(m,DM_ENTEL_DONE);
        break;
    default:
        /* Includes automatic restart via IDLE. No path from here to START. */
        fault(m, DM_ENTEL_BLOCK);
        break;
    }
    return state;
}

const dm_report *dm_tick(dm_manager *m, enum dm_cmd cmd) {
    return dm_tick_adc(m,cmd,0);
}

const dm_report *dm_tick_adc(dm_manager *m, enum dm_cmd cmd, const et_capture *capture) {
    dm_report *r = &m->report;
    dm_profile *p = &m->limits;
    if (r->phase == DM_FAULT) return fault(m, r->error);
    if (r->phase == DM_BOOT) {
        if (!(r->command_ack = f317_inhibit())) return fault(m, DM_INHIBIT);
        if (!f317_validated_profile(p) || !sane(p) || !f317_unit_table(p->adc_table))
            return fault(m, DM_PROFILE);
        if (cmd != DM_POLL) return fault(m, DM_COMMAND);
        r->phase = DM_READY;
    }
    if (cmd == DM_STOP && r->phase != DM_VERIFY && r->phase != DM_OBSERVED)
        return stop(m, DM_MANUAL);
    if (cmd != DM_POLL && cmd != DM_STOP && !(cmd == DM_START && r->phase == DM_READY))
        return fault(m, DM_COMMAND);
    dm_sample s;
    if (!f317_read_pack(p,capture,&s) || !s.calibrated) return fault(m, DM_SENSOR);
    uint32_t now = sys_timer_ms();
    if (s.at_ms > now || now - s.at_ms >= p->gap_ms ||
        (m->seen && (m->last.seq == UINT32_MAX || s.seq != m->last.seq+1 ||
         s.at_ms <= m->last.at_ms || s.at_ms - m->last.at_ms > p->gap_ms ||
         now < m->poll_ms || now - m->poll_ms > p->gap_ms)))
        return fault(m, DM_GAP);
    if (!s.present || !s.external || !s.protected_path) return fault(m, DM_GUARD);
    if (s.pack_mv <= p->min_mv || s.pack_mv >= p->max_mv ||
        s.pack_mc <= p->min_mc || s.pack_mc >= p->max_mc) return fault(m, DM_RANGE);
    if ((int64_t)s.pack_ua + p->uncertainty_ua >= p->max_charge_ua)
        return fault(m, DM_CURRENT);

    if (r->phase == DM_VERIFY || r->phase == DM_OBSERVED) {
        if (s.at_ms <= r->stop_ms) return fault(m, DM_GAP);
        uint32_t elapsed = s.at_ms - r->stop_ms;
        if (!r->samples_after || s.pack_ua > r->peak_after_ua) {
            r->peak_after_ua = s.pack_ua;
            r->peak_after_ms = elapsed;
        }
        ++r->samples_after;
        if (!s.path_open || s.pack_ua > p->uncertainty_ua) return fault(m, DM_RESIDUAL);
        if (elapsed >= OBSERVE_MS) r->phase = DM_OBSERVED;
    } else if (r->phase == DM_READY || r->phase == DM_ARMED) {
        if (!s.path_open || s.pack_ua > p->uncertainty_ua || s.terminated)
            return fault(m, DM_RESIDUAL);
        if (cmd == DM_START) {
            if (UINT32_MAX-now < p->duration_ms) return fault(m, DM_GAP);
            if (!f317_acquire_cycle()) return fault(m, DM_INTERRUPTED);
            m->sealed_ms = sys_timer_ms();
            if (m->sealed_ms < now || m->sealed_ms-s.at_ms >= p->gap_ms)
                return fault(m, DM_GAP);
            r->phase = DM_ARMED;
        } else if (r->phase == DM_ARMED) {
            /* The flash transaction may have outlived the conditions at START. */
            if (s.at_ms <= m->sealed_ms || UINT32_MAX-now < p->duration_ms)
                return fault(m, DM_GAP);
            r->phase = DM_STARTING;
            r->start_ms = now;
            r->command_ack = false;
            m->coolest_mc = s.pack_mc;
            m->peak_mv = s.pack_mv;
        }
    } else if (r->phase == DM_STARTING || r->phase == DM_RUNNING) {
        if (now - r->start_ms >= p->duration_ms) return fault(m, DM_TIMEOUT);
        if (now >= m->lease_end_ms) return fault(m, DM_GAP);
        if (s.terminated) return fault(m, DM_NO_BASELINE); /* autonomous stop, not our edge */
        if (s.path_open || s.at_ms <= r->start_ms) return fault(m, DM_DRIVE);
        if (s.pack_mc < m->coolest_mc) m->coolest_mc = s.pack_mc;
        if (s.pack_mv > m->peak_mv) m->peak_mv = s.pack_mv;
        if (in_band(p, s.pack_ua)) r->phase = DM_RUNNING;
        else if (r->phase == DM_RUNNING || now-r->start_ms >= p->rise_ms)
            return fault(m, DM_NO_RISE);
    } else return fault(m, DM_COMMAND);

    m->last = s;
    m->seen = true;
    m->poll_ms = now;
    if (r->phase == DM_STARTING || r->phase == DM_RUNNING) {
        /* Always inhibit, even if the response is too early to prove an edge. */
        if ((int64_t)s.pack_mc - m->coolest_mc >= p->rise_mc) return stop(m, DM_HEATING);
        if (m->peak_mv - s.pack_mv >= p->drop_mv) return stop(m, DM_PEAK);
        if (now-r->start_ms >= p->early_ms-p->gap_ms) return stop(m, DM_EARLY);
        uint32_t end = r->start_ms + p->early_ms;
        if (r->phase == DM_STARTING) end = r->start_ms + p->rise_ms;
        uint32_t until = end - s.at_ms < p->gap_ms ? end : s.at_ms + p->gap_ms;
        uint32_t t = sys_timer_ms();
        if (t < now || t >= until || (m->lease_end_ms && t >= m->lease_end_ms) ||
            !f317_regulated_until(until)) return fault(m, DM_DRIVE);
        uint32_t done = sys_timer_ms();
        if (done < t || done >= until || (m->lease_end_ms && done >= m->lease_end_ms))
            return fault(m, DM_DRIVE);
        m->lease_end_ms = until;
    }
    return r;
}
