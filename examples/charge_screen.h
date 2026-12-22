/* Charge integration target only. No simulated board services. */
#if defined(INSTALL) || defined(DM_UNIT_TEST) || defined(DM317_STOP_BENCH)
#error Incompatible with the installer or test drivers
#endif
#include "session.h"
static dm_session chargeSession;
static bool chargeOpen;
static bool chargeBoardId(void){
    return sys_data.chip_id==0x6530c000 && sys_data.lcd_id==0x7565 &&
        adi_read(0x82001000)==0x1130 && adi_read(0x82001004)==0xc000;
}
bool dm_app_external(void){return (eic_read()&4)!=0;}
bool dm_app_ready(void){
    /* Background operation: external power and board identity are the
     * only gates. Music playback/saving no longer block the cycle; the
     * supervisor faults safe (inhibit) on sampling gaps. */
    return chargeBoardId() && dm_app_external();
}
unsigned dm_app_adc(unsigned selector){
    if(selector!=0 && selector!=1 && selector!=20 && selector!=22)return ERR;
    return read_one(selector);
}
static void chargeBoot(void){
    if(chargeBoardId()) dm_session_boot(&chargeSession);
    else {
        chargeSession.manager.report.phase=DM_FAULT;
        chargeSession.manager.report.error=DM_GUARD;
    }
}
static void chargeKey(int k){
    const dm_report *r=&chargeSession.manager.report;
    if(k==13 && r->phase==DM_BOOT && dm_app_ready()){
        dm_session_start(&chargeSession);
    }else if((k==9 || k==8 || k=='#') && r->phase==DM_FAULT && r->error==DM_INTERRUPTED && dm_app_external()){
        /* Manual rearm: only with external power and a fresh in-range
         * pack measurement. Erases/reprovisions the reserved sector. */
        et_capture cap;et_reading rd;
        dm_manager *m=&chargeSession.manager;
        if(dm_app_external() && et_acquire(&cap) &&
           et_measure(m->limits.adc_table,&cap,&rd) &&
           rd.mv>=3300 && rd.mv<=4400 && rd.temp>=0 && rd.temp<=40 &&
           f317_rearm_cycle()){
            memset(&chargeSession,0,sizeof chargeSession);
            dm_session_boot(&chargeSession);
        }
    }else if(k==8 && (r->phase==DM_READY || r->phase==DM_STARTING || r->phase==DM_RUNNING)){
        chargeOpen=false; /* close screen only; cycle continues in background */
    }else if(k==9 || k=='#' || k==8){
        if(r->phase==DM_BOOT || r->phase==DM_FAULT || r->phase==DM_OBSERVED){
            if(r->phase!=DM_BOOT && dm_app_external())return;
            chargeOpen=false;
#ifndef DM_MANAGER_ONLY
            energyReset(E_WAIT);
#endif
        }else if(r->phase==DM_VERIFY){
            dm_abort(&chargeSession.manager,DM_CANCELLED);
        }else if(chargeSession.boot_checked)dm_session_stop(&chargeSession);
    }
}
/* Background auto-start: plugging USB starts a cycle (with one
 * automatic seal rearm if the previous cycle consumed it), like the
 * stock firmware. Called from the app loop while the gestor screen
 * is closed. Once per plug session (flags reset on unplug). */
static bool autoTried,autoRearmed;
static bool chargeTryRearm(void){
    et_capture cap;et_reading rd;
    dm_manager *m=&chargeSession.manager;
    return dm_app_external() && et_acquire(&cap) &&
           et_measure(m->limits.adc_table,&cap,&rd) &&
           rd.mv>=3300 && rd.mv<=4400 && rd.temp>=0 && rd.temp<=40 &&
           f317_rearm_cycle();
}
static void chargeResetSession(void){
    memset(&chargeSession,0,sizeof chargeSession);
    chargeBoot();
}
static void chargeAutoService(void){
    if(!dm_app_external()){
        autoTried=false;autoRearmed=false;
        if(chargeSession.boot_checked &&
           chargeSession.manager.report.phase==DM_FAULT)
            chargeResetSession();
        if(chargeSession.boot_checked)dm_session_service(&chargeSession);
        return;
    }
    dm_report *r=&chargeSession.manager.report;
    if(chargeSession.boot_checked && !chargeSession.started){
        if(!autoRearmed && r->phase==DM_FAULT && r->error==DM_INTERRUPTED){
            if(chargeTryRearm()){
                chargeResetSession();
                if(chargeSession.boot_checked)dm_session_start(&chargeSession);
            }
            autoRearmed=true;autoTried=true;
        }else if(!autoTried && (r->phase==DM_BOOT || r->phase==DM_OBSERVED || r->phase==DM_FAULT)){
            if(r->phase!=DM_BOOT)chargeResetSession();
            if(chargeSession.boot_checked)dm_session_start(&chargeSession);
            autoTried=true;
        }
    }
    if(chargeSession.boot_checked)dm_session_service(&chargeSession);
}
static void signedCurrent(int y,int32_t ua){
    if(ua<0)box(51,y+3,4,1,1);
    num(57,y,ua<0 ? 0u-(unsigned)ua : (unsigned)ua);
}
static void drawCharge(void){
    static const char *phase[]={"ESPERA","LISTO","CONTROL","INICIO","EN CURSO",
                                 "COMPROBAR","FIN REG","BLOQUEO"};
    dm_manager *m=&chargeSession.manager;
    const dm_report *r=&m->report;
    memset(screen,255,sizeof screen);
    box(0,0,128,9,1);
    label(2,1,"GESTOR",1);label(58,1,phase[r->phase],1);
    if(r->phase==DM_BOOT){
        label(2,16,dm_app_ready()?"OK SOLICITAR":"SIN CONDICIONES",0);
        label(2,30,"CARGA NO INICIADA",0);
    }else if(r->phase==DM_FAULT){
        label(2,14,"ERROR",0);num(43,14,r->error);
        label(2,26,r->command_ack?"REGISTROS OK":"SIN CONFIRMACION",0);
        if(r->error==DM_INTERRUPTED)label(2,38,"9 REARMAR SELLO",0);
        else label(2,38,"CORTE SIN VERIFICAR",0);
    }else if(r->phase==DM_VERIFY || r->phase==DM_OBSERVED){
        label(2,12,"PRE UA",0);signedCurrent(12,r->before_ua);
        label(2,22,"MAX UA",0);
        if(r->samples_after)signedCurrent(22,r->peak_after_ua);
        else label(58,22,"S D",0);
        label(2,32,"SEG",0);num(32,32,r->samples_after?(m->last.at_ms-r->stop_ms)/1000:0);
        label(2,42,"MUESTRAS",0);num(57,42,r->samples_after);
    }else{
        /* Big battery animation: fill by PACK MV (3300-4450 mV scale)
         * with a pulsing tip segment while RUNNING. */
        unsigned mv=(unsigned)m->last.pack_mv;
        unsigned pct=mv<=3300?0:(mv>=4450?100:(mv-3300)*100/1150);
        unsigned fw=pct*84/100;
        if(r->phase==DM_RUNNING && fw<88 && (sys_timer_ms()/500u)%2==0)fw++;
        box(14,12,92,2,1);box(14,30,92,2,1);
        box(14,12,2,20,1);box(104,12,2,20,1);box(106,17,6,9,1);
        if(fw)box(16,14,fw,16,1);
        label(2,34,"UA",0);signedCurrent(34,m->last.pack_ua);
        label(2,45,"MV",0);num(20,45,mv);
        label(74,45,"ENTEL",0);num(112,45,m->entel.state);
    }
    if(r->phase==DM_FAULT && r->error==DM_INTERRUPTED && dm_app_external())foot("9 REARMAR SELLO");
    else if((r->phase==DM_FAULT || r->phase==DM_OBSERVED) && dm_app_external())foot("RETIRAR USB");
    else if(r->phase==DM_VERIFY)foot("DER CANCELAR REG");
    else if(r->phase>=DM_READY && r->phase<=DM_RUNNING)foot("IZQ SIGUE 9 PARA");
    else foot("DER ATRAS");
}
