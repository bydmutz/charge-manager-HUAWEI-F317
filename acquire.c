/* Huawei sample groups shared by the decision and supervisor. */
#include "session.h"

static bool read_set(unsigned selector, uint16_t *samples, unsigned n) {
    /* Discard first conversion after switching inputs. */
    if (!dm_app_ready() || dm_app_adc(selector)>1023) return false;
    for (unsigned i=0;i<n;i++) {
        unsigned v=dm_app_adc(selector);
        if (v>1023) return false;
        samples[i]=(uint16_t)v;
    }
    return dm_app_ready();
}

bool et_acquire(et_capture *out) {
    if (!out) return false;
    uint16_t a0[20];
    et_capture c;
    c.begin_ms=sys_timer_ms();
    if (!read_set(0,a0,20) || !read_set(1,c.present,5) ||
        !read_set(1,c.frame.a1_temp,4) || !read_set(4|16,c.frame.a4,10) ||
        !read_set(6|16,c.auxiliary,5)) return false;
    c.frame.a0=a0[0];
    for (unsigned i=1;i<20;i++) if (a0[i]>c.frame.a0) c.frame.a0=a0[i];
    c.end_ms=sys_timer_ms();
    if (c.end_ms<c.begin_ms) return false;
    *out=c;
    return true;
}

bool et_measure(const uint16_t table[16], const et_capture *c, et_reading *out) {
    if (!table || !c || !out || et_present(c->present)!=1 ||
        et_aux(c->auxiliary)!=0 || c->frame.a0<table[0] || c->frame.a0>table[15])
        return false;
    /* OEM clamps at the ends. The physical supervisor rejects a disconnected
     * or out-of-table thermistor even when the average would look plausible. */
    for (unsigned i=0;i<4;i++)
        if (c->frame.a1_temp[i]<=64 || c->frame.a1_temp[i]>906) return false;
    return et_convert(table,&c->frame,out)==0;
}
