/* Real board services for the ARM charge link (DM-317, SC6530C).
 * ON sequence and inhibit contexts were validated on hardware with the
 * RAM probe (see PROBE-SESION.md): CTRL0=0x1001 (CC), GPIO 25/59/8 high,
 * CTRL1 five-bit field 16. Current feedback is A4 counts converted with
 * a provisional factor (stock charge on the reference measured
 * 46 mV over the 0.36 ohm A resistor, about 128 mA, while the DM-317
 * probe read A4=264-280 counts at trim 16): 470 uA/count, uncertainty
 * carried in the profile until the simultaneous A4/ΔV_A session. */
#if !defined(DM_APP_CHARGE) || defined(INSTALL) || defined(DM_UNIT_TEST) || defined(DM317_STOP_BENCH)
#error Only for the ARM charge link
#endif
#include "common.h"
#include "syscode.h"
#include "session.h"
#include <string.h>

#define CTRL0_ADDR 0x82001200u
#define CTRL1_ADDR 0x82001204u
#define BANK25 0x8a000080u
#define BIT25 (1u<<9)
#define BANK59 0x8a000180u
#define BIT59 (1u<<11)
#define BANK8 0x8a000000u
#define BIT8 (1u<<8)
#define UA_PER_COUNT 470u
#define FIXED_TRIM 16u
extern unsigned dm_charge_state; /* defined in fpdoom/meter.h (syscode TU) */

static void gpioCfg(unsigned bank,unsigned bit){
    MEM4(bank+4u)|=bit;
    MEM4(bank+8u)|=bit;
}
static void gpioSet(unsigned bank,unsigned bit,unsigned on){
    gpioCfg(bank,bit);
    if(on)MEM4(bank)|=bit;else MEM4(bank)&=~bit;
}
static bool gpioOut(unsigned bank,unsigned bit){
    return (MEM4(bank+4u)&MEM4(bank+8u)&bit)!=0;
}

bool f317_regulated_until(uint32_t deadline_ms){
    if(sys_timer_ms()>=deadline_ms)return false;
    adi_write(CTRL1_ADDR,(adi_read(CTRL1_ADDR)&~0x1fu)|FIXED_TRIM);
    adi_write(CTRL0_ADDR,0x1001u);
    gpioSet(BANK25,BIT25,1u);
    gpioSet(BANK59,BIT59,1u);
    gpioSet(BANK8,BIT8,1u);
    dm_charge_state=1;
    return sys_timer_ms()<deadline_ms;
}

bool f317_read_path(dm_path_sample *out){
    if(!out||!dm_app_ready())return false;
    et_capture cap;
    bool acqOk=false;
    for(unsigned attempt=0;attempt<3;attempt++)
        if(et_acquire(&cap)){acqOk=true;break;}
    if(!acqOk)return false;
    unsigned a[10],x,k;
    for(unsigned i=0;i<10;i++)a[i]=cap.frame.a4[i];
    for(unsigned i=1;i<10;i++){x=a[i];k=i;while(k&&a[k-1u]>x){a[k]=a[k-1u];k--;}a[k]=x;}
    static uint32_t seq;
    out->seq=++seq;
    out->at_ms=cap.end_ms;
    out->pack_ua=(int32_t)(a[5]*UA_PER_COUNT);
    out->calibrated=true;
    out->protected_path=gpioOut(BANK59,BIT59);
    /* Open in both observed inhibited states: boot (CTRL0=0, all data
     * low, A4=0 on hardware) and pause/DONE (CTRL0 bit8 set, GPIO59 low,
     * 25/8 low). Drive state has all three data bits high. */
    out->path_open=(MEM4(BANK59)&BIT59)==0&&(MEM4(BANK25)&BIT25)==0&&(MEM4(BANK8)&BIT8)==0;
    out->terminated=false;
    dm_charge_state=(MEM4(BANK59)&BIT59)!=0?1:0;
    return true;
}

bool f317_validated_profile(dm_profile *out){
    if(!out)return false;
    memset(out,0,sizeof *out);
    out->min_mv=3000;
    out->max_mv=4450;
    out->min_mc=0;
    out->max_mc=45000;
    out->min_charge_ua=10000;
    out->max_charge_ua=300000;
    out->uncertainty_ua=9000;
    out->gap_ms=5000;
    out->rise_ms=30000;
    out->early_ms=28000000u;
    out->duration_ms=28800000u;
    out->rise_mc=8000;
    out->drop_mv=50;
    out->poll_interval_ms=1000;
    out->decision_interval_ms=10000;
    out->initial_trim=FIXED_TRIM;
    /* adc_table is filled by the manager via f317_unit_table. */
    return true;
}
