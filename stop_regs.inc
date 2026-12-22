/* SC6530C stop primitives. The caller supplies the register accessor.
 * FAST_CHR -> DONE clears only 59. CC -> OVER_TEM uses four bus operations.
 * Register readback cannot confirm pad voltage, battery current or safety. */
#if !defined(STOP_REG) || defined(INSTALL) || defined(__thumb__) || \
    (defined(DM317_STOP_BENCH) == defined(DM317_STOP_LINK))
#error Requires exactly one ARM stop backend
#endif
enum {
    S59_IDLE, S59_ALREADY_LOW, S59_LOW_READBACK, S59_BAD_READBACK,
    S59_WRONG_CHIP, S59_NOT_OUTPUT, S59_CONTEXT, S59_BUS_ERROR, S59_NOT_EXCLUSIVE,
    S59_CC_READBACK, S59_LOW_OTHER_HIGH, S59_CC_PARTIAL
};
enum { S59_HIGH_AGAIN=1, S59_CONFIG_LOST=2, S59_25_HIGH=4, S59_8_HIGH=8,
       S59_CTRL_CHANGED=16, S59_CTRL_UNKNOWN=32 };
static volatile struct {
    unsigned result,ms,before,after,ctrl0,faults;
    unsigned issued,checked,ctrlAfter;
} stop59;
enum { BANK59=0x8a000180u, BIT59=1u<<11 };
enum { BANK25=0x8a000080u, BIT25=1u<<9, BANK8=0x8a000000u, BIT8=1u<<8 };
enum { OP25=1, OPCTRL=2, OP59=4, OP8=8, ALL_OPS=15 };
static void stop59Reset(void){
    stop59.issued=stop59.checked=0;
    stop59.ctrlAfter=~0u;
    stop59.result=S59_IDLE;
    stop59.ms=stop59.before=stop59.after=stop59.ctrl0=~0u;
    stop59.faults=0;
}
static int stopOutput(unsigned bank,unsigned bit){
    return (STOP_REG(bank+4)&STOP_REG(bank+8)&bit)!=0;
}
/* The OEM can already be back in CC with 25 high while 59 still reads low. */
static unsigned otherOutputs(void){
    unsigned flags=0;
    if(!stopOutput(0x8a000080u,1u<<9))flags|=S59_CONFIG_LOST;
    else if(STOP_REG(0x8a000080u)&(1u<<9))flags|=S59_25_HIGH;
    if(!stopOutput(0x8a000000u,1u<<8))flags|=S59_CONFIG_LOST;
    else if(STOP_REG(0x8a000000u)&(1u<<8))flags|=S59_8_HIGH;
    return flags;
}
static unsigned alreadyLow(void){
    unsigned flags=otherOutputs();
    stop59.faults|=flags;
    if(flags&S59_CONFIG_LOST)return S59_NOT_OUTPUT;
    return flags?S59_LOW_OTHER_HIGH:S59_ALREADY_LOW;
}
/* SC6530 ADI read command only, with bounded waits and address echo. */
static int stopReadAdi(unsigned offset,volatile unsigned *dest){
    for(unsigned i=0;i<256;i++){
        if(!(STOP_REG(0x82000020u)&0x100u))continue;
        STOP_REG(0x82000018u)=offset;
        for(unsigned j=0;j<256;j++){
            unsigned v=STOP_REG(0x8200001cu);
            if(v>>31)continue;
            if(((v>>16)&0x1fffu)!=offset)return 0;
            *dest=v&0xffffu;
            return 1;
        }
        break;
    }
    return 0;
}
static int stopReadCtrl(volatile unsigned *dest){
    return stopReadAdi(0x200u,dest);
}
/* Two selector encodings are present in both dumps. Keep the original
 * selector unchanged, including across the final multi-register readback. */
static int inCc(unsigned ctrl) {
    return ctrl==0x1001u || ctrl==0x1011u;
}
static int inPause(unsigned ctrl) {
    return ctrl==0x1101u || ctrl==0x1111u;
}
static int clearOutput(unsigned bank,unsigned bit,unsigned op){
    if(!stopOutput(bank,bit))return 0;
    unsigned before=STOP_REG(bank);
    if(!(before&bit))return 0;
    STOP_REG(bank)=before&~bit;
    stop59.issued|=op;
    unsigned after=STOP_REG(bank);
    if(op==OP59)stop59.after=after;
    if(!stopOutput(bank,bit) || (after&bit))return 0;
    stop59.checked|=op;
    return 1;
}
static int pauseCtrl(void){
    unsigned current;
    if(!stopReadCtrl(&current) || current!=stop59.ctrl0 || !inCc(current))return 0;
    for(unsigned i=0;i<256;i++){
        if(STOP_REG(0x82000020u)&0x200u)continue;
        STOP_REG(0x82001200u)=current|0x100u;
        stop59.issued|=OPCTRL;
        if(!stopReadCtrl(&stop59.ctrlAfter) || stop59.ctrlAfter!=(current|0x100u))return 0;
        stop59.checked|=OPCTRL;
        return 1;
    }
    return 0;
}
static void monitorPause(void){
    stop59.faults|=otherOutputs();
    if(!stopOutput(BANK59,BIT59))stop59.faults|=S59_CONFIG_LOST;
    else if(STOP_REG(BANK59)&BIT59)stop59.faults|=S59_HIGH_AGAIN;
    unsigned current;
    if(!stopReadCtrl(&current))stop59.faults|=S59_CTRL_UNKNOWN;
    else if(!inPause(current) || current!=(stop59.ctrl0|0x100u)){
        /* Boot baseline (CTRL0=0, all data low) observed on DM-317 and
         * 091D: unchanged zero is still inhibited, not a changed pause. */
        if(!(stop59.ctrl0==0&&current==0))stop59.faults|=S59_CTRL_CHANGED;
    }
}
static unsigned issueCcPause(void){
    if(!stopOutput(BANK25,BIT25) || !stopOutput(BANK8,BIT8) ||
       !stopOutput(BANK59,BIT59) || !(STOP_REG(BANK25)&BIT25) ||
       !(STOP_REG(BANK8)&BIT8) || !(STOP_REG(BANK59)&BIT59))return S59_CONTEXT;
    /* Stop on first disagreement. Preserve partial progress, never undo or retry. */
    if(!clearOutput(BANK25,BIT25,OP25) || !pauseCtrl() ||
       !clearOutput(BANK59,BIT59,OP59) || !clearOutput(BANK8,BIT8,OP8))
        return S59_CC_PARTIAL;
    monitorPause();
    return stop59.checked==ALL_OPS && !stop59.faults ? S59_CC_READBACK : S59_CC_PARTIAL;
}
static unsigned stop59Issue(void){
    unsigned psr;
    __asm__ volatile("mrs %0, cpsr":"=r"(psr)::"memory");
    /* Shared bank. The standalone harness runs in SVC, the app in SYS. */
#ifdef DM317_STOP_BENCH
    if((psr&0xdfu)!=0xd3u)return S59_NOT_EXCLUSIVE;
#else
    if((psr&0xdfu)!=0xdfu)return S59_NOT_EXCLUSIVE;
#endif
    if(STOP_REG(0x205003fcu)!=0x6530c000u)return S59_WRONG_CHIP;
#ifdef DM317_STOP_LINK
    unsigned hi,lo;
    if(!stopReadAdi(0,&hi) || !stopReadAdi(4,&lo))return S59_BUS_ERROR;
    if(hi!=0x1130 || lo!=0xc000)return S59_WRONG_CHIP;
#endif
    if(!stopOutput(BANK59,BIT59))return S59_NOT_OUTPUT;
    stop59.before=STOP_REG(BANK59);
    if(!(stop59.before&BIT59)){
#ifdef DM317_STOP_LINK
        if(!stopReadCtrl(&stop59.ctrl0))return S59_BUS_ERROR;
        if(!inPause(stop59.ctrl0)&&stop59.ctrl0!=0)return S59_CONTEXT;
#endif
        return alreadyLow();
    }
    if(!stopReadCtrl(&stop59.ctrl0))return S59_BUS_ERROR;
    if(inCc(stop59.ctrl0))return issueCcPause();
    if(!inPause(stop59.ctrl0) || otherOutputs())return S59_CONTEXT;
    return clearOutput(BANK59,BIT59,OP59)?S59_LOW_READBACK:S59_BAD_READBACK;
}
#ifdef DM317_STOP_BENCH
static void stop59Request(unsigned ms){
    if(stop59.result!=S59_IDLE)return;
    stop59.ms=ms;
    stop59.result=stop59Issue();
}
static void stop59Monitor(void){
    if(stop59.result==S59_CC_READBACK || stop59.result==S59_CC_PARTIAL){
        monitorPause();
        return;
    }
    if(stop59.result!=S59_LOW_READBACK && stop59.result!=S59_ALREADY_LOW &&
       stop59.result!=S59_LOW_OTHER_HIGH)return;
    stop59.faults|=otherOutputs();
    if(!stopOutput(BANK59,BIT59))stop59.faults|=S59_CONFIG_LOST;
    else if(STOP_REG(BANK59)&BIT59)stop59.faults|=S59_HIGH_AGAIN;
}
#endif
#undef STOP_REG
