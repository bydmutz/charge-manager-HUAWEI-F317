#include "session.h"

void dm_session_boot(dm_session *s) {
    if (s->boot_checked || s->manager.report.phase!=DM_BOOT || !f317_inhibit()) {
        dm_abort(&s->manager,DM_INHIBIT);
        return;
    }
    s->boot_checked=true;
}

void dm_session_start(dm_session *s) {
    if (!s->boot_checked || s->started || s->manager.report.phase!=DM_BOOT ||
        !dm_app_ready()) {
        dm_abort(&s->manager,DM_GUARD);
        return;
    }
    s->started=true;
    dm_manager *m=&s->manager;
    if (dm_tick(m,DM_POLL)->phase!=DM_READY) return;
    const dm_profile *p=&m->limits;
    if (!p->poll_interval_ms || p->poll_interval_ms>=p->gap_ms ||
        p->decision_interval_ms<p->poll_interval_ms ||
        p->decision_interval_ms>UINT32_MAX-p->gap_ms ||
        !p->adc_table[0] || p->adc_table[15]>=1023 ||
        et_init(&m->entel,p->initial_trim)!=ET_INVALID) {
        dm_abort(m,DM_PROFILE);
        return;
    }
    et_event(&m->entel,ET_CONNECT);
    s->requested=true;
}

void dm_session_stop(dm_session *s) {
    dm_manager *m=&s->manager;
    s->requested=false;
    if (m->report.phase==DM_RUNNING || m->report.phase==DM_STARTING ||
        m->report.phase==DM_ARMED || m->report.phase==DM_READY)
        dm_tick(m,DM_STOP);
    else if (!f317_inhibit()) dm_abort(m,DM_INHIBIT);
}

static bool evaluate(dm_session *s, uint32_t now, et_capture *c) {
    dm_manager *m=&s->manager;
    const uint16_t *table=m->limits.adc_table;
    et_reading adc;
    /* Transient ADC/measure glitches (e.g. under audio load in
     * background) retry before latching a fault. */
    bool acqOk=false,measOk=false;
    for(unsigned attempt=0;attempt<3;attempt++){
        acqOk=et_acquire(c);
        if(acqOk&&et_measure(table,c,&adc)){measOk=true;break;}
    }
    if(!acqOk) {
        dm_abort(m,DM_SENSOR);
        return false;
    }
    if(!measOk) {
        dm_abort(m,DM_RANGE);
        return false;
    }
    s->last_decision_ms=now;
    s->evaluated=true;
    dm_entel_evaluate(m,table,&c->frame,c->present,c->auxiliary);
    return m->report.phase!=DM_FAULT && m->report.phase!=DM_VERIFY;
}

void dm_session_service(dm_session *s) {
    dm_manager *m=&s->manager;
    enum dm_phase phase=m->report.phase;
    if (phase==DM_FAULT) {
        if (!m->report.command_ack) dm_abort(m,DM_INHIBIT);
        return;
    }
    if (!s->started || phase==DM_BOOT) return;
    /* The display asks to unplug after the completed observation. Freeze the
     * record on removal. Earlier removal must still invalidate the run. */
    if (phase==DM_OBSERVED && !dm_app_external()) {
        s->started=false;
        return;
    }
    if (!dm_app_ready()) { dm_abort(m,DM_GUARD); return; }
    const dm_profile *p=&m->limits;
    uint32_t now=sys_timer_ms();
    if (now<m->poll_ms || now-m->poll_ms>=p->gap_ms ||
        ((phase==DM_RUNNING || phase==DM_STARTING) && now>=m->lease_end_ms)) {
        dm_abort(m,DM_GAP);
        return;
    }
    if (now-m->poll_ms<p->poll_interval_ms) return;
    /* After a stop the independent pack sensor owns the verification window.
     * A factory retry must never arm, or interrupt, this observation. */
    et_capture sample;
    const et_capture *shared=0;
    if (phase!=DM_VERIFY && phase!=DM_OBSERVED) {
        uint32_t elapsed=now-s->last_decision_ms;
        if (s->evaluated && elapsed>=p->decision_interval_ms+p->gap_ms) {
            dm_abort(m,DM_GAP);
            return;
        }
        if (!s->evaluated || elapsed>=p->decision_interval_ms) {
            if (!evaluate(s,now,&sample)) return;
            shared=&sample;
        }
        if (!dm_app_ready()) { dm_abort(m,DM_GUARD); return; }
    }
    enum dm_cmd cmd=s->requested ? DM_START : DM_POLL;
    s->requested=false;
    dm_tick_adc(m,cmd,shared);
}
