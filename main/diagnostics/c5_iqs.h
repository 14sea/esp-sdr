/* C5IQS <ms> <rate> <dec> <bits> [shift]: continuous decimated I/Q on the ESP32-C5.
 * Local experiment (branch c5-ring-bank2), included from ring_probe.h; needs its
 * bank-2 set-up (heap reservation, ROM-area save buffer, bank-0 stack).
 *
 * RF banks 1 (ring at 0x40830000) and 2 (0x40850000) alternate every C5IQS_L pairs;
 * the dump engine's write index runs on without a gap (RINGROT). While RF fills one
 * bank, the CPU reads the unit just finished in the other, decimates it with a
 * second-order CIC and writes IQS1 frames (docs/iq-stream.md) straight into the USB
 * Serial/JTAG FIFO. Everything runs from IRAM on the bank-0 stack with interrupts
 * masked and no ROM calls: RF owns bank 2 half of the time, and bank 2 holds the
 * heap, the task stacks and the ROM runtime data (saved before, restored after).
 *
 * Unit boundaries: see c5iqs_run. Input rates 4/8/10 MS/s keep up (about 15 CPU
 * cycles per input pair); 20 MS/s and above end with status 3 after one unit.
 * Status: 0 ok, 2 boundary not found, 3 switch later than the sentinel window. */
#include "hal/usb_serial_jtag_ll.h"
#define C5IQS_RING 16384u
#define C5IQS_L 8192u
#define C5IQS_W 1024u
#define C5IQS_G 32u         /* window starts this many pairs before the expected exit */
#define C5IQS_SENT 0xa5c33c5au
#define C5IQS_FRAME 256u
#define C5IQS_TXQ 8192u   /* 2048 dropped 47 of 58593 frames in 60 s (host/USB jitter) */
#define C5IQS_HDR 24u
static volatile uint32_t *const DRAM_ATTR c5b[2]={(volatile uint32_t *)0x40830000u,(volatile uint32_t *)0x40850000u};
static const DRAM_ATTR uint32_t c5sel[2]={0x10200u,0x10400u};
static const DRAM_ATTR uint32_t c5crc_nib[16]={
    0x00000000u,0x1db71064u,0x3b6e20c8u,0x26d930acu,0x76dc4190u,0x6b6b51f4u,0x4db26158u,0x5005713cu,
    0xedb88320u,0xf00f9344u,0xd6d6a3e8u,0xcb61b38cu,0x9b64c2b0u,0x86d3d2d4u,0xa00ae278u,0xbdbdf21cu};
static uint8_t c5txq[C5IQS_TXQ];
static uint8_t c5frame[C5IQS_HDR+C5IQS_FRAME*4u+4u];
static struct {
    /* arguments */
    uint32_t ms,dec,bits,shift;
    /* results */
    uint32_t status,units,frames,drops,late_max,stopped_by_host;
    uint64_t pairs,elapsed_cycles;
    /* state */
    uint32_t txq_head,txq_tail,seq,nframe,gain;
    uint64_t out_index,frame_first;
    int32_t i1,i2,q1,q2,ci,cq,di,dq;
    uint32_t phase;
} c5q;
static inline uint32_t IRAM_ATTR c5crc(uint32_t crc,const uint8_t *p,unsigned n) {
    for(unsigned k=0;k<n;k++){crc^=p[k];crc=(crc>>4)^c5crc_nib[crc&15u];crc=(crc>>4)^c5crc_nib[crc&15u];}
    return crc;
}
static void IRAM_ATTR c5q_pump(void) {
    while(c5q.txq_tail!=c5q.txq_head && usb_serial_jtag_ll_txfifo_writable()) {
        uint32_t off=c5q.txq_tail&(C5IQS_TXQ-1u),n=c5q.txq_head-c5q.txq_tail;
        if(n>C5IQS_TXQ-off)n=C5IQS_TXQ-off;
        if(n>64u)n=64u;
        int w=usb_serial_jtag_ll_write_txfifo(c5txq+off,n);
        usb_serial_jtag_ll_txfifo_flush();
        if(w<=0)break;
        c5q.txq_tail+=(uint32_t)w;
    }
}
static void IRAM_ATTR c5q_emit(void) {
    unsigned bps=c5q.bits/8u,n=C5IQS_HDR+c5q.nframe*2u*bps;
    uint8_t *h=c5frame;
    h[0]='I';h[1]='Q';h[2]='S';h[3]='1';
    for(unsigned k=0;k<4;k++)h[4+k]=(uint8_t)(c5q.seq>>(8*k));
    for(unsigned k=0;k<8;k++)h[8+k]=(uint8_t)(c5q.frame_first>>(8*k));
    h[16]=(uint8_t)c5q.nframe;h[17]=(uint8_t)(c5q.nframe>>8);
    h[18]=(uint8_t)c5q.bits;h[19]=0;                                  /* flags: none (drops show as index jumps) */
    h[20]=(uint8_t)c5q.dec;h[21]=(uint8_t)(c5q.dec>>8);
    h[22]=(uint8_t)c5q.gain;h[23]=(uint8_t)c5q.shift;
    uint32_t crc=~c5crc(0xffffffffu,c5frame,n);
    for(unsigned k=0;k<4;k++)c5frame[n+k]=(uint8_t)(crc>>(8*k));
    n+=4u;
    c5q.seq++;
    if(C5IQS_TXQ-(c5q.txq_head-c5q.txq_tail)<n){c5q.drops++;return;}
    for(unsigned k=0;k<n;k++)c5txq[(c5q.txq_head+k)&(C5IQS_TXQ-1u)]=c5frame[k];
    c5q.txq_head+=n;c5q.frames++;
}
static inline int32_t IRAM_ATTR c5q_sat(int32_t v,int32_t lim){return v>lim?lim:(v<-lim-1?-lim-1:v);}
/* Write-index bookkeeping: c5abs counts pairs written since the start. It must be
 * polled at least once per ring (16384 pairs) or a wrap is lost, so c5q_process
 * polls every 256 input pairs (first version polled only between units and lost
 * wraps at 20 MS/s). */
static uint64_t c5abs,c5cycles;
static uint32_t c5pos_last,c5c_last;
static inline void IRAM_ATTR c5q_tick(void) {
    uint32_t pos=REG_READ(0x600a9008)&(C5IQS_RING-1u);
    c5abs+=(pos-c5pos_last)&(C5IQS_RING-1u);c5pos_last=pos;
    uint32_t c=esp_cpu_get_cycle_count();c5cycles+=(uint32_t)(c-c5c_last);c5c_last=c;
}
/* Comb stages and output of one decimated sample (once per dec input pairs). */
static void IRAM_ATTR c5q_comb(int32_t i2,int32_t q2,uint32_t w) {
    const unsigned sh=c5q.shift;const int32_t lim=c5q.bits==8u?127:32767;
    int32_t ci=i2-c5q.ci,cq=q2-c5q.cq;c5q.ci=i2;c5q.cq=q2;
    int32_t yi=ci-c5q.di,yq=cq-c5q.dq;c5q.di=ci;c5q.dq=cq;
    if(sh){yi=(yi+(1<<(sh-1)))>>sh;yq=(yq+(1<<(sh-1)))>>sh;}
    yi=c5q_sat(yi,lim);yq=c5q_sat(yq,lim);
    if(!c5q.nframe){c5q.frame_first=c5q.out_index;c5q.gain=(w>>20)&0x7fu;}
    uint8_t *d=c5frame+C5IQS_HDR;
    if(c5q.bits==8u){d[2*c5q.nframe]=(uint8_t)yi;d[2*c5q.nframe+1]=(uint8_t)yq;}
    else{unsigned o=4u*c5q.nframe;d[o]=(uint8_t)yi;d[o+1]=(uint8_t)(yi>>8);d[o+2]=(uint8_t)yq;d[o+3]=(uint8_t)(yq>>8);}
    c5q.out_index++;
    if(++c5q.nframe==C5IQS_FRAME){c5q_emit();c5q.nframe=0;}
}
/* Decimate ring indices [a,b) of bank k. Integrators live in registers; the bank is
 * released (RF writes the other one), so plain loads are fine. */
static void IRAM_ATTR c5q_process(unsigned k,uint64_t a,uint64_t b) {
    const uint32_t *p=(const uint32_t *)c5b[k];
    const uint32_t dec=c5q.dec;
    int32_t i1=c5q.i1,i2=c5q.i2,q1=c5q.q1,q2=c5q.q2;uint32_t phase=c5q.phase;
    uint32_t pos=(uint32_t)a&(C5IQS_RING-1u),n=(uint32_t)(b-a);
    while(n) {
        uint32_t m=n<256u?n:256u;
        if(m>C5IQS_RING-pos)m=C5IQS_RING-pos;
        const uint32_t *src=p+pos;
        for(uint32_t j=0;j<m;j++) {
            uint32_t w=src[j];
            i1+=((int32_t)(w<<22))>>22;i2+=i1;
            q1+=((int32_t)(w<<12))>>22;q2+=q1;
            if(++phase==dec){phase=0;c5q_comb(i2,q2,w);}
        }
        pos=(pos+m)&(C5IQS_RING-1u);n-=m;
        c5q_tick();c5q_pump();
    }
    c5q.i1=i1;c5q.i2=i2;c5q.q1=q1;c5q.q2=q2;c5q.phase=phase;
}
static void IRAM_ATTR c5q_fill(unsigned k,uint64_t from) {
    volatile uint32_t *p=c5b[k];
    uint32_t pos=(uint32_t)from&(C5IQS_RING-1u);
    for(uint32_t j=0;j<C5IQS_W;j++)p[(pos+j)&(C5IQS_RING-1u)]=C5IQS_SENT;
}
/* Unit boundaries: a bank entered at e is left at about e+L. Its end window
 * [e+L-G, e+L-G+W) is filled with sentinels while the bank is free: right after its
 * previous unit has been processed, for the exit one unit ahead. At the switch only
 * the bank-select write remains (first version filled at the switch and missed the
 * window at 40/80 MS/s). The first sentinel left in the window is the boundary. */
static void IRAM_ATTR c5iqs_run(void) {
    for(unsigned j=0;j<B2_TAIL_WORDS;j++)b2_tail_save[j]=B2_TAIL[j];
    const uint32_t cr=0x600a9004,own_reg=SRAM_OWNER_REG;
    const uint64_t limit=(uint64_t)c5q.ms*CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ*1000u;
    uint32_t owner=REG_READ(own_reg),base=owner&~0xf00u;
    uint64_t wstart[2]={C5IQS_L-C5IQS_G,2u*C5IQS_L-C5IQS_G};
    c5q_fill(0,wstart[0]);c5q_fill(1,wstart[1]);
    unsigned cur=0;uint64_t a_cur=0,a_prev=0;bool have_prev=false;
    c5abs=0;c5pos_last=0;c5cycles=0;
    REG_WRITE(cr,0);REG_WRITE(own_reg,base|c5sel[0]);(void)REG_READ(own_reg);
    uint32_t ctrl=C5IQS_RING|BIT(17);
    REG_WRITE(cr,ctrl|BIT(18));REG_WRITE(cr,ctrl);
    c5c_last=esp_cpu_get_cycle_count();
    REG_WRITE(cr,ctrl|BIT(31));
    for(;;) {
        if(have_prev) {
            unsigned pb=cur^1u;
            c5q_process(pb,a_prev,a_cur);c5q.units++;
            wstart[pb]=a_cur+2u*C5IQS_L-C5IQS_G;
            c5q_fill(pb,wstart[pb]);
        }
        bool stop=false;
        for(;;) {
            c5q_tick();
            if(c5abs>=a_cur+C5IQS_L)break;
            c5q_pump();
            if(usb_serial_jtag_ll_rxfifo_data_available()){c5q.stopped_by_host=1;stop=true;break;}
            if(limit && c5cycles>=limit){stop=true;break;}
        }
        if(stop)break;
        uint64_t p=c5abs;
        uint32_t late=(uint32_t)(p-(a_cur+C5IQS_L));
        if(late>c5q.late_max)c5q.late_max=late;
        if(p+64u>=wstart[cur]+C5IQS_W){c5q.status=3;break;}          /* too late: window passed */
        REG_WRITE(own_reg,base|c5sel[cur^1u]);(void)REG_READ(own_reg);
        const uint32_t *q=(const uint32_t *)c5b[cur];uint64_t b=0;bool found=false;
        for(uint32_t j=0;j<C5IQS_W;j++)if(q[(uint32_t)(wstart[cur]+j)&(C5IQS_RING-1u)]==C5IQS_SENT){b=wstart[cur]+j;found=true;break;}
        if(!found || b<a_cur+C5IQS_L || b<p){c5q.status=2;break;}
        a_prev=a_cur;a_cur=b;cur^=1u;have_prev=true;
    }
    REG_WRITE(cr,0);REG_WRITE(own_reg,owner);(void)REG_READ(own_reg);
    c5q_tick();
    c5q.pairs=c5abs;c5q.elapsed_cycles=c5cycles;
    c5q.nframe=0;   /* a partial last frame is not sent */
    for(uint32_t guard=0;c5q.txq_tail!=c5q.txq_head && guard<20000000u;guard++)c5q_pump();
    for(unsigned j=0;j<B2_TAIL_WORDS;j++)B2_TAIL[j]=b2_tail_save[j];
}
static bool c5iqs_command(const char *line) {
    unsigned ms,rate,dec,bits,shift; char extra;
    int k=sscanf(line,"C5IQS %u %u %u %u %u %c",&ms,&rate,&dec,&bits,&shift,&extra);
    if(k!=4 && k!=5)return false;
    if(rate>5 || dec<1 || dec>256 || (dec&(dec-1)) || (bits!=8 && bits!=16) || ms>600000u){reply("ERR args\n");return true;}
    unsigned lg=0;while((1u<<lg)<dec)lg++;
    if(k==4)shift=2u*lg;               /* CIC2 gain is dec^2: back to the 10-bit ADC scale */
    if(shift>31u){reply("ERR args\n");return true;}
    const uint32_t *data;unsigned elapsed;
    if(!spectrum_acquire(256,rate,&data,&elapsed))return true;   /* sets the dump engine's rate */
    /* The warm-up snapshot restores its analog filter; hold the requested
     * setting for the whole stream, then restore the calibrated values. */
    unsigned analog_saved[2];
    rx_analog_apply(analog_saved);
    memset(&c5q,0,sizeof(c5q));c5q.ms=ms;c5q.dec=dec;c5q.bits=bits;c5q.shift=shift;
    unsigned fs[6]={80000000u,40000000u,20000000u,10000000u,8000000u,4000000u};
    char t[160];
    snprintf(t,sizeof(t),"IQS %u %u %u %u 0 %u\n",fs[rate],dec,bits,shift,frequency_mhz);
    reply(t);   /* burst_serial writes the FIFO synchronously: frames follow in order */
    unsigned irq=portSET_INTERRUPT_MASK_FROM_ISR();
    esp_hw_stack_guard_monitor_stop();
    b2_call_on_stack(b2_stack+sizeof(b2_stack)/sizeof(b2_stack[0]),c5iqs_run);
    esp_hw_stack_guard_monitor_start();
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    rx_analog_restore(analog_saved);
    uint8_t junk;while(usb_serial_jtag_ll_rxfifo_data_available())usb_serial_jtag_ll_read_rxfifo(&junk,1);
    snprintf(t,sizeof(t),"IQSEND %lu 0 %lu %llu %llu %lu 0 %lu %lu 0 0 %lu\n",(unsigned long)c5q.status,(unsigned long)c5q.units,
        (unsigned long long)c5q.pairs,(unsigned long long)(c5q.elapsed_cycles/CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ),
        (unsigned long)c5q.late_max,(unsigned long)c5q.frames,(unsigned long)c5q.drops,(unsigned long)c5q.stopped_by_host);
    reply(t);
    return true;
}
