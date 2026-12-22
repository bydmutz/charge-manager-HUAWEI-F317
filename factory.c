/* Extract only the voltage calibration fields used by the Huawei charge task.
 * Read through the same mapped NOR window as fpdoom/storage.c. No flash writes. */
#include "common.h"
#include "syscode.h"
#include "factory.h"

static bool matches(uintptr_t nv, unsigned low, unsigned high, unsigned gain) {
    /* The second unit's NV record is aligned to 2 bytes, not 4. */
    return MEM2(nv-4)==2 && MEM2(nv-2)==0x1784 && MEM2(nv)==0xff0a &&
           MEM2(nv+0x1738)==0x0201 && MEM2(nv+0x1754)==10000 &&
           MEM2(nv+0x1756)==gain && !MEM2(nv+0x1758) && !MEM2(nv+0x175a) &&
           MEM2(nv+0x175c)==4200 && MEM2(nv+0x175e)==high &&
           MEM2(nv+0x1760)==3600 && MEM2(nv+0x1762)==low;
}

bool f317_unit_table(uint16_t table[16]) {
    uintptr_t base=(uintptr_t)&sys_data & 0xf0000000u;
    if (!table ||
        sys_data.chip_id!=0x6530c000 || sys_data.lcd_id!=0x7565) return false;
    /* RAM-loaded images run from 0x1xxxxxxx; the NOR calibration records
     * stay at their fixed flash window 0x30000000. Installed images run
     * from that window already (base unchanged). */
    if(base==0x10000000u)base=0x30000000u;
    else if(base!=0 && base!=0x30000000u) return false;
    /* Each build has a different literal pool and second NV copy. The
     * literal-pool gate proved fragile for RAM-loaded images on the
     * second unit, so validate directly: exactly one parameter set may
     * match both NV copies (header, version, gain and both points).
     * Never silently use a neighbouring record or the other unit's set. */
    static const struct { unsigned backupOff, lo, hi, gain; } sets[]={
        {0x3ec000u,624u,728u,1733u},
        {0x3f42fau,629u,731u,1705u},
    };
    uintptr_t nv=base+0x3cb2f0;
    unsigned lo=0,hi=0,found=0;
    for(unsigned s=0;s<2;s++){
        uintptr_t backup=base+sets[s].backupOff;
        unsigned l=MEM2(nv+0x1762), h=MEM2(nv+0x175e), g=MEM2(nv+0x1756);
        /* The second unit's backup record at 0x3f42fa extends past the
         * 4 MiB NOR window; hardware reads there are meaningless. Only
         * require the backup when the whole record lies inside flash. */
        bool backupOk=sets[s].backupOff+0x1784u>0x400000u ||
                      matches(backup,l,h,g);
        if(l==sets[s].lo && h==sets[s].hi && g==sets[s].gain &&
           matches(nv,l,h,g) && backupOk){
            if(found) return false;
            found=1;lo=l;hi=h;
        }
    }
    if(!found) return false;
    /* Only claim interpolation for the two observed point pairs. Rounding
     * from 3.0 V gives the same 16 entries as the original startup routine. */
    for (unsigned i=0;i<16;i++)
        table[i]=(uint16_t)(lo-(hi-lo)+(i*(hi-lo)+3)/6);
    return true;
}
