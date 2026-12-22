/* One supervisor sample. Never infer charge current from A0, A4 or GPIO. */
#include "session.h"

bool f317_read_pack(const dm_profile *p, const et_capture *capture, dm_sample *out) {
    if (!p || !out || !p->gap_ms || !dm_app_ready()) return false;
    et_capture local;
    et_reading adc;
    if (!capture) {
        /* Fresh-capture path only: retry transient acquire/measure
         * glitches. A caller-supplied capture is never replaced. */
        bool measOk=false;
        for(unsigned attempt=0;attempt<3;attempt++){
            if(et_acquire(&local) && et_measure(p->adc_table,&local,&adc)){measOk=true;break;}
        }
        if(!measOk) return false;
        capture=&local;
    }else if (!et_measure(p->adc_table,capture,&adc)) return false;
    uint32_t now=sys_timer_ms();
    if (capture->end_ms<capture->begin_ms || now<capture->end_ms ||
        now-capture->begin_ms>=p->gap_ms) return false;
    dm_path_sample path={0};
    if (!f317_read_path(&path) || !path.calibrated || !dm_app_ready()) return false;
    uint32_t done=sys_timer_ms();
    if (done<now || done-capture->begin_ms>=p->gap_ms ||
        path.at_ms<now || path.at_ms>done) return false;
    *out=(dm_sample){
        .seq=path.seq, .at_ms=path.at_ms, .pack_ua=path.pack_ua,
        .pack_mv=adc.mv, .pack_mc=adc.temp*1000,
        .present=true, .external=true, .calibrated=path.calibrated,
        .protected_path=path.protected_path, .path_open=path.path_open,
        .terminated=path.terminated
    };
    return true;
}
