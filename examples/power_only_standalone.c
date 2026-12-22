/* Dedicated ARM link target. No project loader, audio engine or installer. */
#if !defined(DM_MANAGER_ONLY) || !defined(DM_APP_CHARGE) || defined(INSTALL)
#error Standalone manager only
#endif
#include "syscode.h"
#include <string.h>
#include "font.h"
#include "display.h"
#include "adc_read.h"
#include "charge_screen.h"

extern int keypad_read_pb(void);
/* The platform power-off callback has no audio hardware to quiesce here. */
void I_ShutdownSound(void) {}

int main(int argc,char **argv){
    (void)argc; (void)argv;
    chargeOpen=true;
    chargeBoot();
    sys_data.framebuf=screen;
    f317_text=1;
    sys_start();
    unsigned last=sys_timer_ms()-100;
    while(chargeOpen){
        if(chargeSession.boot_checked){
            if(keypad_read_pb())dm_session_stop(&chargeSession);
            dm_session_service(&chargeSession);
        }
        int k,e=sys_event(&k);
        if(e==EVENT_KEYDOWN)chargeKey(k);
        if(e==EVENT_QUIT && chargeSession.boot_checked)dm_session_stop(&chargeSession);
        unsigned now=sys_timer_ms();
        if(now-last>=100){
            drawCharge();
            sys_start_refresh();
            last=now;
        }
    }
    memset(screen,255,sizeof screen);
    label(2,18,"GESTOR CERRADO",0);
    foot("RETIRAR USB");
    sys_start_refresh();
    for(;;)sys_wait_ms(100);
}
