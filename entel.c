/* Independent C implementation of the Entel decision routine.
 * No MMIO, driver, persistent write or electrical setpoint. */
#include "entel.h"
#define ERR (-1000)
#include "../src/temperature.h"
#undef ERR

int et_init(et_manager *m, unsigned trim) {
    if (!m || trim>31) return -1;
    *m=(et_manager){.trim=trim};
    return ET_INVALID;
}

void et_event(et_manager *m, enum et_event event) {
    switch (event) {
    case ET_CONNECT: m->state=m->paused=m->recover=ET_IDLE; break;
    case ET_REMOVE: m->state=ET_INVALID; m->paused=m->recover=0; break;
    case ET_SUSPEND:
        if (m->state!=ET_PAUSE) { m->paused=m->state; m->state=ET_PAUSE; }
        break;
    case ET_RESUME:
        if (m->state==ET_PAUSE) { m->state=m->paused; m->paused=0; }
        break;
    }
}

int et_present(const uint16_t a1[5]) {
    int yes=1;
    for (unsigned i=0;i<5;i++) {
        if (a1[i]>1023) return -1;
        if (a1[i]==1023) yes=0;
    }
    return yes;
}
int et_aux(const uint16_t a6[5]) {
    int high=1;
    for (unsigned i=0;i<5;i++) {
        if (a6[i]>1023) return -1;
        if (a6[i]<=418) high=0;
    }
    return high;
}

/* 0x468d6 / 0x466b6. The field is two banks, not a linear counter.
 * The CC routine passes direction 1. These are register codes, not mA. */
int et_adjust_trim(unsigned code, unsigned direction) {
    if (code>31 || direction>1) return -1;
    if (direction) {
        if (code<16) return code ? (int)code-1 : 16;
        return code==31 ? 31 : (int)code+1;
    }
    if (code>=16) return code==16 ? 0 : (int)code-1;
    return code==15 ? 15 : (int)code+1;
}

int et_convert(const uint16_t table[16], const et_frame *f, et_reading *out) {
    if (!table || !f || !out || f->a0>1023) return -1;
    for (unsigned i=1;i<16;i++)
        if (table[i]<=table[i-1] || table[i]>1023) return -1;
    unsigned x=f->a0, mv=3000, sum=0, sorted[10];
    if (x==1023) mv=4500;
    else if (x>=table[0]) {
        unsigned k=1;
        while (k<15 && x>=table[k]) ++k;
        mv=2900+100*k+100*(x-table[k-1])/(table[k]-table[k-1]);
    }
    for (unsigned i=0;i<4;i++) {
        if (f->a1_temp[i]>1023) return -1;
        sum+=f->a1_temp[i];
    }
    x=sum/4;
    int temp=x>906 ? -20 : x<=64 ? 79 : diag_temp(x);
    for (unsigned i=0;i<10;i++) {
        unsigned v=f->a4[i], j=i;
        if (v>1023) return -1;
        while (j && sorted[j-1]>v) { sorted[j]=sorted[j-1]; --j; }
        sorted[j]=v;
    }
    *out=(et_reading){mv,temp,sorted[5]};
    return 0;
}

static unsigned trimmed(const et_manager *m, unsigned pos) {
    unsigned sum=0, lo=UINT32_MAX, hi=0;
    for (unsigned i=0;i<20;i++) {
        if (pos>=360) pos-=360;
        unsigned v=m->window[pos++];
        if (v<lo) lo=v;
        if (v>hi) hi=v;
        sum+=v;
    }
    /* Same 16-bit truncation as the OEM before fixed-point division.
     * Comparing the numerators gives the same ordering. */
    return (uint16_t)(sum-lo-hi);
}

static unsigned fast_step(et_manager *m, unsigned mv) {
    m->last_fast_mv=mv;
    m->fast+=10;
    m->recent[m->cursor++]=mv;
    if (m->cursor==5) m->cursor=0;
    unsigned sum=0;
    for (unsigned i=0;i<5;i++) sum+=m->recent[i];
    if (sum/5>4450) return ET_DONE;
    m->window[m->head++]=mv;
    if (m->head==360) m->head=0;
    if (m->count<360) ++m->count;
    if (m->count==360 && trimmed(m,m->head+340)<=trimmed(m,m->head)) {
        if (++m->streak==7) { m->streak=0; return ET_DONE; }
    } else m->streak=0;
    return m->fast>28800 ? ET_FATAL : ET_FAST_CHR;
}

static unsigned next(et_manager *m, unsigned mv, int t, unsigned a4) {
    unsigned s=m->state;
    switch (s) {
    case ET_IDLE:
        m->cc=m->high_cc=m->total=m->pre=m->first=m->second=m->fast=0;
        m->hot_count=m->thermal_count=m->hot_time=m->restart=m->streak=0;
        m->count=m->head=m->last_fast_mv=0;
        for (unsigned i=0;i<5;i++) m->recent[i]=0;
        if (mv<=3300) return ET_LOW_VOLTAGE;
        return mv>=4200 ? ET_PRE_TRICKLE : ET_CC;
    case ET_LOW_VOLTAGE: return mv>3300 ? ET_CC : s;
    case ET_PRE_TRICKLE:
        m->pre+=10;
        if (m->pre>=360) return ET_PRE_FAST;
        if (m->pre>=180) m->first+=mv;
        return s;
    case ET_PRE_CHG_END: return m->second<m->first+2700 ? ET_DONE : ET_FAST_CHR;
    case ET_CC: case ET_PRE_FAST: case ET_FAST_CHR:
        if (s==ET_CC && m->cc>21600) return ET_FATAL;
        if (s==ET_CC && m->high_cc>3600) { m->high_cc=0; return ET_FAST_CHR; }
        if (t>=50 || t< -10) {
            m->resume=s;
            return t>=50 ? ET_OVER_TEM : ET_LOW_TEM;
        }
        if (s==ET_FAST_CHR) return fast_step(m,mv);
        if (s==ET_PRE_FAST) {
            m->pre+=10;
            if (m->pre>=600) return ET_PRE_CHG_END;
            if (m->pre>=420) m->second+=mv;
        } else if (mv<4200) {
            if (a4>=200) m->cc+=10;
            else m->trim=(unsigned)et_adjust_trim(m->trim,1);
        } else if (a4<200 || mv>4250) {
            m->cc=m->high_cc=0;
            return ET_FAST_CHR;
        } else m->high_cc+=10;
        return s;
    case ET_OVER_TEM: case ET_LOW_TEM:
        if (m->thermal_count>=3) m->count=m->head=0;
        if (s==ET_OVER_TEM) {
            if ((m->previous==ET_FAST_CHR || m->previous==ET_PRE_FAST) &&
                ++m->hot_count>10) { m->hot_count=0; return ET_FATAL; }
            if (t>=48) {
                ++m->thermal_count;
                m->hot_time+=10;
                return m->hot_time>3600 ? ET_FATAL : s;
            }
        }
        if (t< -10 || t>=50) {
            ++m->thermal_count;
            return t< -10 ? ET_LOW_TEM : ET_OVER_TEM;
        }
        m->thermal_count=0;
        return m->resume;
    case ET_PAUSE:
        switch (m->previous) {
        case ET_FAST_CHR: case ET_OVER_TEM: case ET_LOW_TEM: case ET_CC:
        case ET_PRE_CHG_END: case ET_PRE_FAST:
            m->recover=m->paused;
            m->paused=ET_RECOVER;
            break;
        }
        return s;
    case ET_RECOVER:
        if (mv<m->last_fast_mv) return s;
        if (m->count) { --m->count; m->head=m->head ? m->head-1 : 359; }
        if (mv<4200 && m->recover==ET_FAST_CHR) m->recover=ET_CC;
        return m->recover;
    case ET_DONE: case ET_FATAL:
        if (mv<3970 && t>=-10 && t<50) {
            if (++m->restart>=3) { m->restart=0; return ET_IDLE; }
        } else m->restart=0;
        return s;
    case ET_TRICKLE_CHR: case ET_INVALID: return s;
    default: return ET_INVALID;
    }
}

int et_step(et_manager *m, const et_reading *r) {
    if (!m || !r || r->mv<0 || r->mv>65535 || r->temp< -20 || r->temp>79 ||
        r->a4<0 || r->a4>1023 || m->state>ET_FATAL || m->cursor>=5 ||
        m->head>=360 || m->count>360 || m->trim>31) return -1;
    unsigned s=m->state, out=next(m,r->mv,r->temp,r->a4);
    if (s>=ET_IDLE && s<=ET_RECOVER && out!=ET_PAUSE) {
        m->total+=10;
        if (m->total>=28800) out=ET_FATAL;
    }
    m->previous=s;
    m->state=out;
    return (int)out;
}
