/* Bounded ring-mode investigation, never enabled in distributed firmware.
 * Uses only the existing reserved capture aperture. No additional SRAM banks
 * are handed to RF. The writer is stopped before returning to the scheduler. */
#ifdef RING_PROBE
#include "esp_cpu.h"
#if CONFIG_IDF_TARGET_ESP32C5
/* RINGHALF <rate> <write>: local experiment (branch c5-ring-half-experiment).
 * The C5 ring writer fills the upper 64 KiB of RF bank 1 (IQ_BUFFER, 0x40830000);
 * the lower 64 KiB (0x40820000) is reserved for RF but unused. Question: while
 * RF owns bank 1, can the CPU still read (and with <write>=1, write) the lower
 * half? Only bank 1 is touched; banks 0 and 2 (code, heap, ROM data) never are.
 * Interrupts are masked for 1 ms, as in RINGPROBE. */
#define HALF_LO ((volatile uint32_t *)0x40820000u)
#define HALF_HI ((volatile uint32_t *)0x40830000u)
#define HALF_WORDS 16384u
#define HALF_MARK(j) (0xC0DE0000u|(j))
static bool ring_half_command(const char *line) {
    unsigned rate,write; char extra;
    if(sscanf(line,"RINGHALF %u %u %c",&rate,&write,&extra)!=2)return false;
    if(rate>5 || write>1){reply("ERR args\n");return true;}
    const uint32_t *data;unsigned elapsed;
    if(!spectrum_acquire(256,rate,&data,&elapsed))return true;   /* sets up the dump engine */
    const uint32_t cr=0x600a9004,wr=0x600a9008,own_reg=SRAM_OWNER_REG;
    for(unsigned j=0;j<HALF_WORDS;j++){HALF_LO[j]=HALF_MARK(j);HALF_HI[j]=0xa5c33c5au;}
    uint32_t lo_during[6],hi_during[4];
    unsigned irq=portSET_INTERRUPT_MASK_FROM_ISR();
    uint32_t owner=REG_READ(own_reg),select=(owner&~0xf00u)|0x10200u;
    REG_WRITE(cr,0);REG_WRITE(own_reg,select);(void)REG_READ(own_reg);
    uint32_t ctrl=16384u|BIT(17);
    REG_WRITE(cr,ctrl|BIT(18));REG_WRITE(cr,ctrl);
    unsigned start=esp_cpu_get_cycle_count();
    REG_WRITE(cr,ctrl|BIT(31));
    while(esp_cpu_get_cycle_count()-start<CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ*200u){}
    for(unsigned j=0;j<4;j++){lo_during[j]=HALF_LO[j];hi_during[j]=HALF_HI[j];}
    lo_during[4]=HALF_LO[8000];lo_during[5]=HALF_LO[HALF_WORDS-1];
    if(write)HALF_LO[100]=0x12345678u;
    unsigned idx_mid=REG_READ(wr)&0x1ffffu;
    while(esp_cpu_get_cycle_count()-start<CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ*1000u){}
    unsigned idx_end=REG_READ(wr)&0x1ffffu;
    REG_WRITE(cr,0);REG_WRITE(own_reg,owner);(void)REG_READ(own_reg);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    unsigned lo_ok=0,lo_changed=0,lo_first=HALF_WORDS,hi_changed=0;
    const unsigned at[6]={0,1,2,3,8000,HALF_WORDS-1};
    for(unsigned j=0;j<6;j++)if(lo_during[j]==HALF_MARK(at[j]))lo_ok++;
    for(unsigned j=0;j<HALF_WORDS;j++){
        if(!(write && j==100) && HALF_LO[j]!=HALF_MARK(j)){lo_changed++;if(lo_first==HALF_WORDS)lo_first=j;}
        if(HALF_HI[j]!=0xa5c33c5au)hi_changed++;
    }
    char t[200];
    snprintf(t,sizeof(t),"RINGHALF %u %u lo_ok_during %u/6 lo_changed %u first %u hi_changed %u write_kept %u idx %u %u\n",
        rate,write,lo_ok,lo_changed,lo_first,hi_changed,write?(unsigned)(HALF_LO[100]==0x12345678u):2u,idx_mid,idx_end);
    reply(t);
    snprintf(t,sizeof(t),"RINGHALFW lo %08lx %08lx %08lx %08lx %08lx %08lx hi %08lx %08lx %08lx %08lx\n",
        (unsigned long)lo_during[0],(unsigned long)lo_during[1],(unsigned long)lo_during[2],(unsigned long)lo_during[3],
        (unsigned long)lo_during[4],(unsigned long)lo_during[5],
        (unsigned long)hi_during[0],(unsigned long)hi_during[1],(unsigned long)hi_during[2],(unsigned long)hi_during[3]);
    reply(t);
    return true;
}
/* MEMINFO: where the heap and this task's stack live, per 64 KiB of SRAM.
 * Read-only. Needed before handing RF bank 2 (0x40840000-0x4085ffff) to the ring:
 * RF writes its upper half, and the CPU cannot touch the whole bank while RF owns it. */
#include "esp_heap_caps.h"
#define MEM_RANGES 5
static const uint32_t mem_lo[MEM_RANGES]={0x40800000u,0x40820000u,0x40840000u,0x40850000u,0x4085c5a0u};
static const uint32_t mem_hi[MEM_RANGES]={0x40820000u,0x40840000u,0x40850000u,0x4085c5a0u,0x40860000u};
typedef struct {uint32_t used[MEM_RANGES],free_[MEM_RANGES],blocks[MEM_RANGES],top_used;} mem_walk_t;
static bool mem_walk_cb(walker_heap_into_t heap,walker_block_info_t b,void *user) {
    mem_walk_t *w=user;uint32_t a=(uint32_t)b.ptr;
    for(unsigned r=0;r<MEM_RANGES;r++)if(a>=mem_lo[r]&&a<mem_hi[r]){
        if(b.used){w->used[r]+=b.size;w->blocks[r]++;if(a+b.size>w->top_used)w->top_used=a+b.size;}
        else w->free_[r]+=b.size;
    }
    return true;
}
static bool mem_info_command(const char *line) {
    if(strcmp(line,"MEMINFO"))return false;
    mem_walk_t w={0};heap_caps_walk_all(mem_walk_cb,&w);
    uint32_t sp;__asm__ volatile("mv %0, sp":"=r"(sp));
    char t[240];
    snprintf(t,sizeof(t),"MEMINFO free %u min %u largest %u sp %08lx stack_hwm %u top_used %08lx\n",
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),(unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
        (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),(unsigned long)sp,
        (unsigned)uxTaskGetStackHighWaterMark(NULL),(unsigned long)w.top_used);
    reply(t);
    for(unsigned r=0;r<MEM_RANGES;r++){
        snprintf(t,sizeof(t),"MEMRANGE %08lx-%08lx used %lu blocks %lu free %lu\n",(unsigned long)mem_lo[r],(unsigned long)mem_hi[r],
            (unsigned long)w.used[r],(unsigned long)w.blocks[r],(unsigned long)w.free_[r]);
        reply(t);
    }
    return true;
}
/* RINGB2 <rate> <pairs> <bank_bits>: first hand-over of RF bank 2 to the dump engine.
 *   - Heap is kept out of 0x40850000-0x4085f000 (reservation below). It ends below
 *     the ROM's dram0_rtos_reserved_start (0x4085f4f8 on rev v1.2), so no overlap.
 *   - 0x4085f000-0x40860000 (ROM runtime data + a small heap tail) is saved to bank 0
 *     and restored; so are the first 1 KiB of both candidate write targets
 *     (bank-2 start 0x40840000, live heap, and +0x10000 = 0x40850000).
 *   - Interrupts are masked first, then the stack moves to bank 0: while RF owns
 *     bank 2 the CPU cannot touch it, and this task's stack lives there.
 *   - Everything inside runs from IRAM with bank-0 data only; no ROM calls.
 * Use <pairs>=256 until the write target is known. */
#include "heap_memory_layout.h"
extern void esp_hw_stack_guard_monitor_start(void);   /* esp_private/hw_stack_guard.h */
extern void esp_hw_stack_guard_monitor_stop(void);
SOC_RESERVE_MEMORY_REGION(0x40850000, 0x4085f000, c5_ring_bank2);
#define B2_LO ((volatile uint32_t *)0x40840000u)
#define B2_HI ((volatile uint32_t *)0x40850000u)
#define B2_HI_WORDS ((0x4085f000u-0x40850000u)/4u)
#define B2_TAIL ((volatile uint32_t *)0x4085f000u)
#define B2_TAIL_WORDS 1024u
#define B2_HEAD_WORDS 64u      /* was 256: bank-0 space for C5IQS; RINGB2 showed RF never writes there */
typedef struct {
    uint32_t pairs,bits,idx_mid,idx_end,lo_sum_before,lo_sum_after,lo_sum_during,during[4],hi_during[4];
    uint32_t hi_changed,hi_first,hi_last,tail_changed,lohead_changed,lohead_first;
} b2_result_t;
static b2_result_t b2;
/* The stack and the ROM-area copy sit in LP SRAM (0x50000000, 16 KiB, otherwise
 * unused), not in bank-0 BSS: the CPU keeps access to it whichever RF bank is
 * owned. Idea from hpux735's fix/c5-continuous-capture (02ba318). Not retained
 * data: every command writes before it reads. */
static RTC_NOINIT_ATTR uint32_t b2_tail_save[B2_TAIL_WORDS];
static uint32_t b2_lohead_save[B2_HEAD_WORDS];
static uint32_t b2_hihead_save[B2_HEAD_WORDS];
#define B2_STACK_WORDS 1024u /* 4 KiB; was 2 KiB in bank 0 */
static RTC_NOINIT_ATTR uint32_t b2_stack[B2_STACK_WORDS] __attribute__((aligned(16)));
_Static_assert(sizeof(b2_tail_save) + sizeof(b2_stack) <= 0x3fe0, "LP SRAM is 16 KiB less the reserved tail");
static uint32_t IRAM_ATTR b2_sum_lo(void) {
    uint32_t h=2166136261u;
    for(unsigned j=0;j<16384u;j++)h=(h^B2_LO[j])*16777619u;
    return h;
}
static void IRAM_ATTR b2_run(void) {
    b2.lo_sum_before=b2_sum_lo();
    for(unsigned j=0;j<B2_TAIL_WORDS;j++)b2_tail_save[j]=B2_TAIL[j];
    for(unsigned j=0;j<B2_HEAD_WORDS;j++){b2_lohead_save[j]=B2_LO[j];b2_hihead_save[j]=B2_HI[j];}
    for(unsigned j=0;j<B2_HI_WORDS;j++)B2_HI[j]=0xa5c33c5au;   /* reserved: ours */
    const uint32_t cr=0x600a9004,wr=0x600a9008,own_reg=SRAM_OWNER_REG;
    uint32_t owner=REG_READ(own_reg),select=(owner&~0xf00u)|b2.bits;
    REG_WRITE(cr,0);REG_WRITE(own_reg,select);(void)REG_READ(own_reg);
    uint32_t ctrl=b2.pairs|BIT(17);
    REG_WRITE(cr,ctrl|BIT(18));REG_WRITE(cr,ctrl);
    unsigned start=esp_cpu_get_cycle_count();
    REG_WRITE(cr,ctrl|BIT(31));
    while(esp_cpu_get_cycle_count()-start<CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ*200u){}
    for(unsigned j=0;j<4;j++){b2.during[j]=B2_LO[j];b2.hi_during[j]=B2_HI[j];}
    b2.lo_sum_during=b2_sum_lo();   /* whole lower half while RF owns bank 2 */
    b2.idx_mid=REG_READ(wr)&0x1ffffu;
    while(esp_cpu_get_cycle_count()-start<CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ*1000u){}
    b2.idx_end=REG_READ(wr)&0x1ffffu;
    REG_WRITE(cr,0);REG_WRITE(own_reg,owner);(void)REG_READ(own_reg);
    b2.hi_changed=0;b2.hi_first=~0u;b2.hi_last=0;
    for(unsigned j=0;j<B2_HI_WORDS;j++)if(B2_HI[j]!=0xa5c33c5au){b2.hi_changed++;if(b2.hi_first==~0u)b2.hi_first=j;b2.hi_last=j;}
    b2.tail_changed=0;
    for(unsigned j=0;j<B2_TAIL_WORDS;j++)if(B2_TAIL[j]!=b2_tail_save[j])b2.tail_changed++;
    b2.lohead_changed=0;b2.lohead_first=~0u;
    for(unsigned j=0;j<B2_HEAD_WORDS;j++)if(B2_LO[j]!=b2_lohead_save[j]){b2.lohead_changed++;if(b2.lohead_first==~0u)b2.lohead_first=j;}
    for(unsigned j=0;j<B2_TAIL_WORDS;j++)B2_TAIL[j]=b2_tail_save[j];
    for(unsigned j=0;j<B2_HEAD_WORDS;j++)B2_LO[j]=b2_lohead_save[j];
    b2.lo_sum_after=b2_sum_lo();
}
/* RINGROT <rate> <k1> <k2> <kend>: switch the running writer bank1 -> bank2 at ring
 * index k1, back to bank1 at k2, stop at kend (all < 16384, no wrap). Gapless
 * switching shows as complementary written ranges: bank1 [0,a)+[b,end), bank2 [a,b). */
#define ROT_B1 ((volatile uint32_t *)0x40830000u)
#define ROT_SEGS 4
typedef struct {uint32_t first[ROT_SEGS],last[ROT_SEGS],n,count;} rot_segs_t;
static struct {
    uint32_t k1,k2,kend,sw1_before,sw1_after,sw2_before,sw2_after,idx_end,tail_changed,lo_sum_before,lo_sum_after,timeout;
    rot_segs_t s1,s2;
} rot;
static void IRAM_ATTR rot_segments(volatile uint32_t *p,unsigned words,rot_segs_t *s) {
    s->n=0;s->count=0;bool in=false;
    for(unsigned j=0;j<words;j++){
        bool c=p[j]!=0xa5c33c5au;
        if(c){s->count++;if(!in){if(s->n<ROT_SEGS)s->first[s->n]=j;in=true;}}
        else if(in){if(s->n<ROT_SEGS)s->last[s->n]=j-1;s->n++;in=false;}
    }
    if(in){if(s->n<ROT_SEGS)s->last[s->n]=words-1;s->n++;}
}
static uint32_t IRAM_ATTR rot_wait(uint32_t target,unsigned start) {
    uint32_t i;
    do{i=REG_READ(0x600a9008)&0x1ffffu;}
    while(i<target && esp_cpu_get_cycle_count()-start<CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ*20000u);
    if(i<target)rot.timeout++;
    return i;
}
static void IRAM_ATTR rot_run(void) {
    rot.lo_sum_before=b2_sum_lo();
    for(unsigned j=0;j<B2_TAIL_WORDS;j++)b2_tail_save[j]=B2_TAIL[j];
    for(unsigned j=0;j<16384u;j++)ROT_B1[j]=0xa5c33c5au;
    for(unsigned j=0;j<B2_HI_WORDS;j++)B2_HI[j]=0xa5c33c5au;
    const uint32_t cr=0x600a9004,own_reg=SRAM_OWNER_REG;
    uint32_t owner=REG_READ(own_reg),base=owner&~0xf00u;
    REG_WRITE(cr,0);REG_WRITE(own_reg,base|0x10200u);(void)REG_READ(own_reg);
    uint32_t ctrl=16384u|BIT(17);
    REG_WRITE(cr,ctrl|BIT(18));REG_WRITE(cr,ctrl);
    unsigned start=esp_cpu_get_cycle_count();
    REG_WRITE(cr,ctrl|BIT(31));
    rot.sw1_before=rot_wait(rot.k1,start);
    REG_WRITE(own_reg,base|0x10400u);(void)REG_READ(own_reg);
    rot.sw1_after=REG_READ(0x600a9008)&0x1ffffu;
    rot.sw2_before=rot_wait(rot.k2,start);
    REG_WRITE(own_reg,base|0x10200u);(void)REG_READ(own_reg);
    rot.sw2_after=REG_READ(0x600a9008)&0x1ffffu;
    rot.idx_end=rot_wait(rot.kend,start);
    REG_WRITE(cr,0);REG_WRITE(own_reg,owner);(void)REG_READ(own_reg);
    rot_segments(ROT_B1,16384u,&rot.s1);
    rot_segments(B2_HI,B2_HI_WORDS,&rot.s2);
    rot.tail_changed=0;
    for(unsigned j=0;j<B2_TAIL_WORDS;j++)if(B2_TAIL[j]!=b2_tail_save[j])rot.tail_changed++;
    for(unsigned j=0;j<B2_TAIL_WORDS;j++)B2_TAIL[j]=b2_tail_save[j];
    rot.lo_sum_after=b2_sum_lo();
}
static void rot_print(const char *name,const rot_segs_t *s) {
    char t[200];int n=snprintf(t,sizeof(t),"RINGROT %s count %lu segs %lu",name,(unsigned long)s->count,(unsigned long)s->n);
    for(unsigned i=0;i<s->n && i<ROT_SEGS;i++)n+=snprintf(t+n,sizeof(t)-n," [%lu,%lu]",(unsigned long)s->first[i],(unsigned long)s->last[i]);
    snprintf(t+n,sizeof(t)-n,"\n");reply(t);
}
/* Call fn on a bank-0 stack. Caller-saved registers are clobbered by the call. */
static void IRAM_ATTR b2_call_on_stack(uint32_t *top,void (*fn)(void)) {
    __asm__ volatile(
        "mv s1, sp\n"
        "mv sp, %0\n"
        "jalr ra, %1, 0\n"
        "mv sp, s1\n"
        :: "r"(top),"r"(fn)
        : "s1","ra","t0","t1","t2","t3","t4","t5","t6","a0","a1","a2","a3","a4","a5","a6","a7","memory");
}
static bool ring_b2_command(const char *line) {
    unsigned rate,pairs,bits; char extra;
    if(sscanf(line,"RINGB2 %u %u %x %c",&rate,&pairs,&bits,&extra)!=3)return false;
    if(rate>5 || (pairs!=256 && pairs!=16384) || (bits&~0x1ff00u)){reply("ERR args\n");return true;}
    const uint32_t *data;unsigned elapsed;
    if(!spectrum_acquire(256,rate,&data,&elapsed))return true;   /* sets up the dump engine */
    memset(&b2,0,sizeof(b2));b2.pairs=pairs;b2.bits=bits;
    unsigned irq=portSET_INTERRUPT_MASK_FROM_ISR();
    /* The hardware stack guard bounds sp to this task's stack (in bank 2):
     * pause it while sp is on the bank-0 stack (first try faulted here). */
    esp_hw_stack_guard_monitor_stop();
    b2_call_on_stack(b2_stack+sizeof(b2_stack)/sizeof(b2_stack[0]),b2_run);
    esp_hw_stack_guard_monitor_start();
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    char t[240];
    snprintf(t,sizeof(t),"RINGB2 %u %u %lx idx %lu %lu hi_changed %lu first %ld last %lu tail_changed %lu lohead_changed %lu first %ld lo_sum %s\n",
        rate,pairs,(unsigned long)bits,(unsigned long)b2.idx_mid,(unsigned long)b2.idx_end,(unsigned long)b2.hi_changed,
        (long)(int32_t)b2.hi_first,(unsigned long)b2.hi_last,(unsigned long)b2.tail_changed,(unsigned long)b2.lohead_changed,
        (long)(int32_t)b2.lohead_first,b2.lo_sum_before==b2.lo_sum_after?"same":"CHANGED");
    reply(t);
    snprintf(t,sizeof(t),"RINGB2W lo_during %08lx %08lx (saved %08lx %08lx) lo_sum_during %s hi_during %08lx %08lx heap_ok %d\n",
        (unsigned long)b2.during[0],(unsigned long)b2.during[1],(unsigned long)b2_lohead_save[0],(unsigned long)b2_lohead_save[1],
        b2.lo_sum_during==b2.lo_sum_before?"same":"DIFFERENT",(unsigned long)b2.hi_during[0],(unsigned long)b2.hi_during[1],
        (int)heap_caps_check_integrity_all(false));
    reply(t);
    return true;
}
static bool ring_rot_command(const char *line) {
    unsigned rate,k1,k2,kend; char extra;
    if(sscanf(line,"RINGROT %u %u %u %u %c",&rate,&k1,&k2,&kend,&extra)!=4)return false;
    if(rate>5 || !(k1<k2 && k2<kend && kend<16384u)){reply("ERR args\n");return true;}
    const uint32_t *data;unsigned elapsed;
    if(!spectrum_acquire(256,rate,&data,&elapsed))return true;
    memset(&rot,0,sizeof(rot));rot.k1=k1;rot.k2=k2;rot.kend=kend;
    unsigned irq=portSET_INTERRUPT_MASK_FROM_ISR();
    esp_hw_stack_guard_monitor_stop();
    b2_call_on_stack(b2_stack+sizeof(b2_stack)/sizeof(b2_stack[0]),rot_run);
    esp_hw_stack_guard_monitor_start();
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    char t[200];
    snprintf(t,sizeof(t),"RINGROT %u switch1 %lu->%lu switch2 %lu->%lu end %lu timeout %lu tail_changed %lu lo_sum %s heap_ok %d\n",rate,
        (unsigned long)rot.sw1_before,(unsigned long)rot.sw1_after,(unsigned long)rot.sw2_before,(unsigned long)rot.sw2_after,
        (unsigned long)rot.idx_end,(unsigned long)rot.timeout,(unsigned long)rot.tail_changed,
        rot.lo_sum_before==rot.lo_sum_after?"same":"CHANGED",(int)heap_caps_check_integrity_all(false));
    reply(t);
    rot_print("bank1",&rot.s1);rot_print("bank2",&rot.s2);
    return true;
}
#include "c5_iqs.h"
/* TRIGPROBE <mode> <rate> [n]: local experiment, 2026-11-14 (RESEARCH.md §57.2).
 * Calls the vendor adctrig(n-1, mode, 0, rate*2, 0,0,0,0,0), i.e. upstream's call
 * except for the 2nd argument. Upstream uses mode 0, the only mode that pulses the
 * software trigger; the others start the writer and poll the done bit for up to
 * 1,000,000 ticks of 0x600ad800 (probably us), presumably waiting for a hardware
 * event. adctrig restores SRAM ownership itself. Refused: 5 and 6 (they call
 * trig_tx_frame, i.e. transmit, in the wait loop) and 12 (starts BLE RX). The
 * registers that some modes change and mode 0 does not rewrite are restored.
 * Reply: "TRIGPROBE mode rate n elapsed_us ctrl cfg filled first_unfilled tail_ok"
 * (ctrl = 0x600a9004 and cfg = 0x600a9008 read right after adctrig returns), then
 * the buffer as an unpacked DATA capture, sentinel words included. */
static bool trig_probe_command(const char *line) {
    unsigned mode, rate, n = IQ_WORDS;
    char x;
    int f = sscanf(line, "TRIGPROBE %u %u %u %c", &mode, &rate, &n, &x);
    if (f != 2 && f != 3) return false;
    if (mode > 15 || mode == 5 || mode == 6 || mode == 12 || rate > 5 || n < 16 || n > IQ_WORDS) {
        reply("ERR args\n");
        return true;
    }
    prepare_rx();
    for (unsigned j = 0; j < n; j++) IQ_BUFFER[j] = 0xa5a0055au;
    for (unsigned j = 0; j < 4; j++) IQ_BUFFER[n + j] = 0x5a5aa5a5u ^ j;
    unsigned analog_saved[2];
    rx_analog_apply(analog_saved);
    uint32_t owner = REG_READ(SRAM_OWNER_REG);
    uint32_t s4e38 = REG_READ(0x600a4e38), s20b4 = REG_READ(0x600a20b4), s20ac = REG_READ(0x600a20ac),
             s9c04 = REG_READ(0x600a9c04);
    int64_t t0 = esp_timer_get_time();
    adctrig(n - 1, mode, 0, rate * 2, 0, 0, 0, 0, 0);
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - t0);
    uint32_t ctrl = REG_READ(0x600a9004), cfg = REG_READ(0x600a9008);
    REG_WRITE(0x600a9004, 0);
    REG_WRITE(0x600a4e38, s4e38);
    REG_WRITE(0x600a20b4, s20b4);
    REG_WRITE(0x600a20ac, s20ac);
    REG_WRITE(0x600a9c04, s9c04);
    REG_WRITE(SRAM_OWNER_REG, owner);
    rx_analog_restore(analog_saved);
    unsigned filled = 0, first = n, tail = 0;
    for (unsigned j = 0; j < n; j++) {
        if (IQ_BUFFER[j] != 0xa5a0055au)
            filled++;
        else if (first == n)
            first = j;
    }
    for (unsigned j = 0; j < 4; j++) tail += IQ_BUFFER[n + j] == (0x5a5aa5a5u ^ j);
    char t[160];
    snprintf(t, sizeof(t), "TRIGPROBE %u %u %u %lu %08lx %08lx %u %u %u\n", mode, rate, n, (unsigned long)elapsed,
             (unsigned long)ctrl, (unsigned long)cfg, filled, first, tail);
    reply(t);
    burst_send_capture(n, 0, elapsed);
    return true;
}
/* RINGTRIG <field> <rate> <n> [sw_us] [timeout_ms]: local experiment, item (a) of
 * TODO "ESP-SDR 快照觸發" (RESEARCH.md §58). Ring writer (CTRL bit 17, length n)
 * with the trigger select 0x600a9008[20:17] = <field>, i.e. adctrig mode 6's
 * register setup without its trig_tx_frame calls: nothing here transmits.
 * Question: does the ring stop some fixed number of samples after the trigger,
 * so that the samples before it survive? With sw_us > 0 the software trigger
 * (CTRL bit 19) is pulsed sw_us after start instead of waiting for an event
 * (the control: post-trigger length with a known trigger index).
 * Poll for done (CTRL bit 18) up to timeout_ms (default 1000, as adctrig), then
 * watch the write index for 500 us more to see whether the writer stopped.
 * Interrupts stay enabled, as in adctrig: only bank 1 is handed to RF, and
 * nothing outside this command touches bank 1 meanwhile.
 * Reply: "RINGTRIG field rate n sw_us done_us done idx_pulse0 idx_pulse1
 *         idx_done idx_late moved_late ctrl_done cfg_done filled"
 * (idx_* = write index 0x600a9008[16:0]; ~0 = not reached), then the ring as an
 * unpacked DATA capture in memory order; the oldest sample sits at idx_late if
 * the ring has wrapped. */
static bool ring_trig_command(const char *line) {
    unsigned field, rate, n, sw_us = 0, timeout_ms = 1000;
    char x;
    int f = sscanf(line, "RINGTRIG %u %u %u %u %u %c", &field, &rate, &n, &sw_us, &timeout_ms, &x);
    if (f < 3 || f > 5) return false;
    if (field > 15 || rate > 5 || n < 256 || n > 16384u || sw_us > 100000u || timeout_ms < 1 || timeout_ms > 2000) {
        reply("ERR args\n");
        return true;
    }
    const uint32_t *data;
    unsigned elapsed;
    if (!spectrum_acquire(256, rate, &data, &elapsed)) return true; /* rate, packing, analog setup */
    unsigned analog_saved[2];
    rx_analog_apply(analog_saved);
    volatile uint32_t *buf = (volatile uint32_t *)IQ_BUFFER;
    for (unsigned j = 0; j < 16384u; j++) buf[j] = 0xa5a0055au;
    const uint32_t cr = 0x600a9004, wr = 0x600a9008, own_reg = SRAM_OWNER_REG;
    uint32_t owner = REG_READ(own_reg), cfg_saved = REG_READ(wr);
    REG_WRITE(cr, 0);
    REG_WRITE(wr, (cfg_saved & ~0x001e0000u) | (field << 17));
    REG_WRITE(own_reg, (owner & ~0xf00u) | 0x10200u);
    (void)REG_READ(own_reg);
    uint32_t ctrl = n | BIT(17);
    REG_WRITE(cr, ctrl | BIT(18));
    REG_WRITE(cr, ctrl);
    const uint32_t none = ~0u;
    uint32_t idx_p0 = none, idx_p1 = none, idx_done = none, idx_late = none, ctrl_done = 0, cfg_done = 0;
    unsigned moved_late = 0;
    bool done = false;
    int64_t t0 = esp_timer_get_time(), t_done = -1;
    REG_WRITE(cr, ctrl | BIT(31));
    bool pulsed = sw_us == 0;
    while (esp_timer_get_time() - t0 < (int64_t)timeout_ms * 1000) {
        if (!pulsed && esp_timer_get_time() - t0 >= sw_us) {
            idx_p0 = REG_READ(wr) & 0x1ffffu;
            REG_WRITE(cr, ctrl | BIT(31) | BIT(19));
            REG_WRITE(cr, ctrl | BIT(31));
            idx_p1 = REG_READ(wr) & 0x1ffffu;
            pulsed = true;
        }
        uint32_t c = REG_READ(cr);
        if (c & BIT(18)) {
            t_done = esp_timer_get_time();
            cfg_done = REG_READ(wr);
            ctrl_done = c;
            idx_done = cfg_done & 0x1ffffu;
            done = true;
            break;
        }
    }
    if (done) {
        uint32_t prev = idx_done;
        while (esp_timer_get_time() - t_done < 500) {
            uint32_t i = REG_READ(wr) & 0x1ffffu;
            if (i != prev) moved_late++;
            prev = i;
        }
        idx_late = prev;
    } else
        idx_late = REG_READ(wr) & 0x1ffffu;
    REG_WRITE(cr, 0);
    REG_WRITE(wr, cfg_saved);
    REG_WRITE(own_reg, owner);
    (void)REG_READ(own_reg);
    rx_analog_restore(analog_saved);
    unsigned filled = 0;
    for (unsigned j = 0; j < n; j++) filled += buf[j] != 0xa5a0055au;
    char t[200];
    snprintf(t, sizeof(t), "RINGTRIG %u %u %u %u %ld %d %ld %ld %ld %ld %u %08lx %08lx %u\n", field, rate, n, sw_us,
             done ? (long)(t_done - t0) : -1L, (int)done, (long)(int32_t)idx_p0, (long)(int32_t)idx_p1,
             (long)(int32_t)idx_done, (long)(int32_t)idx_late, moved_late, (unsigned long)ctrl_done,
             (unsigned long)cfg_done, filled);
    reply(t);
    burst_send_capture(n, 0, done ? (uint32_t)(t_done - t0) : 0);
    return true;
}
/* BLETRIG <how> <ble_ch> <aa_hex> <rate> [n] [timeout_ms]: local experiment, item (b)
 * of TODO "ESP-SDR 快照觸發" (RESEARCH.md §59). adctrig mode 12 sets the dump up for
 * the BLE path (0x600a20b4 bit 0, 0x600a20ac[31:29] = 2, 0x600a9c04 bit 21 cleared,
 * trigger select 9, packing 11/8/21/20) and calls ble_rx_start(), which only starts
 * the BLE test-mode receiver: access address, whitening and the RX DMA pointer stay
 * whatever they were. So first ble_rx_init(ble_ch, 0) (libbttestmode: LE 1M,
 * whitening ble_ch|64, CRC init 0x555555, AA from the global AA, DMA pointer to its
 * own 320-byte buffer). The frequency is the SDR's (FREQ beforehand), not ble_ch.
 *   how 0: vendor adctrig(n-1, 12, 0, rate*2, 0...) (finite, starts at the trigger)
 *   how 1: ring writer with mode 12's register setup (like RINGTRIG), ble_rx_start
 *          after the writer starts, poll done up to timeout_ms
 * Receive only. Refused if 0x600a1550 != 0 (ble_rx_init would assert).
 * Reply: "BLETRIG how ch aa done_us done idx_late ble_status bb110 bb10c bb130 bb134 filled"
 *        "BLERX <first 48 bytes of the BLE receive buffer, hex>"
 *        then the dump as an unpacked DATA capture (ring: memory order). */
extern uint32_t AA;
extern uint8_t rx_en_flag;
extern uint8_t ble_radio_rx_buffer[];
#include "esp_private/esp_modem_clock.h"
extern void ble_rx_init(unsigned ch, unsigned phy);
extern void ble_rx_start(unsigned, unsigned);
/* ESP-SDR never starts the BT controller, so the BLE baseband had no clock
 * (first BLETRIG run, 2026-11-14: all its registers read 0, the DMA pointer too).
 * Enable it once the way esp_bt_controller_init does (bt.c). */
static void ble_clock_once(void) {
    static bool bt_clock_on;
    if (!bt_clock_on) {
        modem_clock_module_enable(PERIPH_BT_MODULE);
        modem_clock_module_mac_reset(PERIPH_BT_MODULE);
        bt_clock_on = true;
    }
}
/* BLEPOKE <addr_hex> <val_hex> | BLEPOKE CLEAR: up to 4 register overrides inside the
 * BLE baseband block (0x600a1000-0x600a1fff only), applied right after ble_rx_init
 * in BLELISTEN and BLESNAP. For finding the whitening switch (§60.3). */
static uint32_t ble_poke_addr[4], ble_poke_val[4];
static unsigned ble_pokes;
/* The test-mode library leaves 0x600a1518 = 0x000300ff: DTM packets are not
 * whitened, so the baseband read the raw length byte, received to that (wrong)
 * end and failed CRC (§60.3). The controller's default (ble_hal_esp.c.o,
 * ble_radio_default_pkt_cfg) is 0x020300ff: bit 25 turns de-whitening on (§61.2). */
#define BLE_PKT_CFG2_WHITEN 0x020300ffu
static void ble_apply_pokes(void) {
    REG_WRITE(0x600a1518, BLE_PKT_CFG2_WHITEN);
    for (unsigned j = 0; j < ble_pokes; j++) REG_WRITE(ble_poke_addr[j], ble_poke_val[j]);
}
static bool ble_poke_command(const char *line) {
    unsigned a, v;
    char x;
    if (!strcmp(line, "BLEPOKE CLEAR")) {
        ble_pokes = 0;
        reply("OK\n");
        return true;
    }
    if (sscanf(line, "BLEPOKE %x %x %c", &a, &v, &x) != 2) return false;
    if (a < 0x600a1000u || a > 0x600a1ffcu || (a & 3) || ble_pokes >= 4) {
        reply("ERR args\n");
        return true;
    }
    ble_poke_addr[ble_pokes] = a;
    ble_poke_val[ble_pokes++] = v;
    reply("OK\n");
    return true;
}
static bool ble_trig_command(const char *line) {
    unsigned how, ch, aa, rate, n = 16384u, timeout_ms = 1000;
    char x;
    int f = sscanf(line, "BLETRIG %u %u %x %u %u %u %c", &how, &ch, &aa, &rate, &n, &timeout_ms, &x);
    if (f < 4 || f > 6) return false;
    if (how > 1 || ch > 39 || rate > 5 || n < 256 || n > (how ? 16384u : IQ_WORDS) || timeout_ms < 1 ||
        timeout_ms > 2000) {
        reply("ERR args\n");
        return true;
    }
    if (REG_READ(0x600a1550) != 0) {
        reply("ERR ble_busy\n");
        return true;
    }
    ble_clock_once();
    const uint32_t *data;
    unsigned elapsed;
    if (!spectrum_acquire(256, rate, &data, &elapsed)) return true; /* rate, packing, analog setup */
    unsigned analog_saved[2];
    rx_analog_apply(analog_saved);
    uint32_t aa_saved = AA;
    AA = aa;
    ble_rx_init(ch, 1); /* PHY table entry 0 is all zeros (§59.6) */
    ble_apply_pokes();
    {
        uint32_t ptr = REG_READ(0x600a1834), aa_lo = REG_READ(0x600a151c), wh = REG_READ(0x600a1554);
        /* the pointer register keeps only the low 17 bits (offset in HP SRAM) */
        if (ptr != (((uint32_t)ble_radio_rx_buffer + 3u) & 0x1ffffu) || aa_lo != (aa << 8)) {
            AA = aa_saved;
            rx_analog_restore(analog_saved);
            char t[120];
            snprintf(t, sizeof(t), "ERR ble_init ptr %08lx aa %08lx wh %08lx\n", (unsigned long)ptr,
                     (unsigned long)aa_lo, (unsigned long)wh);
            reply(t);
            return true;
        }
    }
    /* BLE setup may rewrite analog state. Keep the original backup while
     * reapplying the requested filter for the actual capture. */
    unsigned analog_after_ble[2];
    rx_analog_apply(analog_after_ble);
    volatile uint32_t *buf = (volatile uint32_t *)IQ_BUFFER;
    for (unsigned j = 0; j < 16384u; j++) buf[j] = 0xa5a0055au;
    const uint32_t cr = 0x600a9004, wr = 0x600a9008, own_reg = SRAM_OWNER_REG;
    uint32_t owner = REG_READ(own_reg), cfg_saved = REG_READ(wr), pack_saved = REG_READ(0x600a9018);
    uint32_t s4e38 = REG_READ(0x600a4e38), s20b4 = REG_READ(0x600a20b4), s20ac = REG_READ(0x600a20ac),
             s9c04 = REG_READ(0x600a9c04);
    bool done = false;
    int64_t t0 = esp_timer_get_time(), t_done = -1;
    uint32_t idx_late = ~0u;
    if (how == 0) {
        adctrig(n - 1, 12, 0, rate * 2, 0, 0, 0, 0, 0);
        t_done = esp_timer_get_time(); /* adctrig clears the start bit and with it the done bit */
        done = true;                   /* returned; a timeout shows as elapsed ~1 s and an unfilled buffer */
        idx_late = REG_READ(wr) & 0x1ffffu;
    } else {
        REG_WRITE(cr, 0);
        REG_WRITE(0x600a9018, (pack_saved & ~0x00ffffffu) | (11u << 18) | (8u << 12) | (21u << 6) | 20u | BIT(24));
        REG_WRITE(0x600a9c04, s9c04 & ~BIT(21));
        REG_WRITE(0x600a20b4, s20b4 | 1u);
        REG_WRITE(0x600a20ac, (s20ac & 0x1fffffffu) | (2u << 29));
        REG_WRITE(wr, (cfg_saved & ~0x001e0000u) | (9u << 17));
        REG_WRITE(own_reg, (owner & ~0xf00u) | 0x10200u);
        (void)REG_READ(own_reg);
        uint32_t ctrl = n | BIT(17);
        REG_WRITE(cr, ctrl | BIT(18));
        REG_WRITE(cr, ctrl);
        t0 = esp_timer_get_time();
        REG_WRITE(cr, ctrl | BIT(31));
        ble_rx_start(0, 0);
        while (esp_timer_get_time() - t0 < (int64_t)timeout_ms * 1000) {
            if (REG_READ(cr) & BIT(18)) {
                t_done = esp_timer_get_time();
                done = true;
                break;
            }
        }
        idx_late = REG_READ(wr) & 0x1ffffu;
    }
    uint32_t bb110 = REG_READ(0x600a1110), bb10c = REG_READ(0x600a110c), bb130 = REG_READ(0x600a1130),
             bb134 = REG_READ(0x600a1134);
    REG_WRITE(0x600a1010, 1); /* BLE RX stop, as ble_rx_stop */
    rx_en_flag = 0;
    REG_WRITE(cr, 0);
    REG_WRITE(wr, cfg_saved);
    REG_WRITE(0x600a9018, pack_saved);
    REG_WRITE(0x600a4e38, s4e38);
    REG_WRITE(0x600a20b4, s20b4);
    REG_WRITE(0x600a20ac, s20ac);
    REG_WRITE(0x600a9c04, s9c04);
    REG_WRITE(own_reg, owner);
    (void)REG_READ(own_reg);
    REG_WRITE(0x600a1110, 0);
    REG_WRITE(0x600a110c, 0);
    REG_WRITE(0x600a1100, 0);
    REG_WRITE(0x600a1130, 0);
    AA = aa_saved;
    rx_analog_restore(analog_saved);
    unsigned filled = 0;
    for (unsigned j = 0; j < n; j++) filled += buf[j] != 0xa5a0055au;
    char t[200];
    snprintf(t, sizeof(t), "BLETRIG %u %u %08x %ld %d %ld %08lx %08lx %08lx %08lx %u\n", how, ch, aa,
             done ? (long)(t_done - t0) : -1L, (int)done, (long)(int32_t)idx_late, (unsigned long)bb110,
             (unsigned long)bb10c, (unsigned long)bb130, (unsigned long)bb134, filled);
    reply(t);
    const uint8_t *rx = ble_radio_rx_buffer; /* never via the register: it read 0 once */
    int k = snprintf(t, sizeof(t), "BLERX ");
    for (unsigned j = 0; j < 48; j++) k += snprintf(t + k, sizeof(t) - k, "%02x", rx[j]);
    snprintf(t + k, sizeof(t) - k, "\n");
    reply(t);
    burst_send_capture(n, 0, done ? (uint32_t)(t_done - t0) : 0);
    return true;
}
/* BLELISTEN <ble_ch> <aa_hex> <ms> [vendor]: local experiment (RESEARCH.md §59.4 step 1).
 * BLE test-mode receiver only, no dump: can the BLE baseband decode packets at all
 * while ESP-SDR has tuned the radio (FREQ beforehand)? vendor=1 first runs the
 * test-mode ble_rx() preamble (phy_chip_set_chan(14,0), phy_bt_track_pll_cap,
 * rx_sens_opt_2404(1, MHz)); the next SDR capture recalibrates/retunes.
 * Loop for <ms>: ble_rx_start, poll 0x600a1110 == 1 (as ble_rx_check_status), record
 * the status words and the buffer, clear, restart. Receive only.
 * phy = index into the library's PHY tables (RADIO_MODE_DEFINE/PACKAGE_CFG_DEFINE);
 * entry 0 is all zeros, 1-4 are real (radio modes 3-6; 1 is presumably LE 1M).
 * Reply: "BLEPKT t_us s130 s134 s10c s100 cfo rssi <first 40 bytes of the buffer>" per
 * event (at most 200; cfo = 0x600a1548 signed byte, rssi = 0x600a20b0, as
 * ble_rx_a_frame sums them), then "BLELISTEN ch aa ms events starts phy cfg". */
extern void ble_rx_ptr_set(void);
extern void phy_bt_track_pll_cap(void);
extern void rx_sens_opt_2404(unsigned, unsigned);
static bool ble_listen_command(const char *line) {
    unsigned ch, aa, ms, vendor = 0, phy = 1;
    char x;
    int f = sscanf(line, "BLELISTEN %u %x %u %u %u %c", &ch, &aa, &ms, &vendor, &phy, &x);
    if (f < 3 || f > 5) return false;
    if (ch > 39 || ms < 1 || ms > 60000u || vendor > 1 || phy > 4) {
        reply("ERR args\n");
        return true;
    }
    ble_clock_once();
    if (REG_READ(0x600a1550) != 0) {
        reply("ERR ble_busy\n");
        return true;
    }
    prepare_rx();
    unsigned analog_saved[2];
    rx_analog_apply(analog_saved);
    if (vendor) {
        phy_chip_set_chan(14, 0);
        phy_bt_track_pll_cap();
        rx_sens_opt_2404(1, frequency_mhz);
        rx_ready = false;
    }
    uint32_t aa_saved = AA;
    AA = aa;
    ble_rx_init(ch, phy);
    ble_apply_pokes();
    uint32_t ptr = REG_READ(0x600a1834), aa_lo = REG_READ(0x600a151c);
    if (ptr != (((uint32_t)ble_radio_rx_buffer + 3u) & 0x1ffffu) || aa_lo != (aa << 8)) {
        AA = aa_saved;
        rx_analog_restore(analog_saved);
        char t[100];
        snprintf(t, sizeof(t), "ERR ble_init ptr %08lx aa %08lx\n", (unsigned long)ptr, (unsigned long)aa_lo);
        reply(t);
        return true;
    }
    /* Where does the BLE RX DMA write? The pointer register keeps 17 bits (one
     * 128 KiB bank). The same offset in bank 1 is IQ_BUFFER and in bank 2 lies in
     * the c5_ring_bank2 reservation (0x40850000-0x4085f000): both ours, so mark
     * them and look for writes afterwards. */
    const uint32_t off = ((uint32_t)ble_radio_rx_buffer) & 0x1ffffu;
    volatile uint8_t *cand1 = (volatile uint8_t *)(0x40820000u + off), *cand2 = (volatile uint8_t *)(0x40840000u + off);
    bool cand2_ok = (uint32_t)cand2 >= 0x40850000u && (uint32_t)cand2 + 320u <= 0x4085f000u;
    bool cand1_ok = (uint32_t)cand1 >= 0x40830000u && (uint32_t)cand1 + 320u <= 0x40840000u;
    for (unsigned j = 0; j < 320; j++) {
        if (cand1_ok) cand1[j] = 0xa5;
        if (cand2_ok) cand2[j] = 0xa5;
    }
    unsigned events = 0, starts = 0, ok_events = 0;
    int64_t t0 = esp_timer_get_time();
    char t[200];
    while (esp_timer_get_time() - t0 < (int64_t)ms * 1000) {
        memset(ble_radio_rx_buffer, 0x55, 320);
        ble_rx_ptr_set();
        ble_rx_start(0, 0);
        starts++;
        while (REG_READ(0x600a1110) != 1 && esp_timer_get_time() - t0 < (int64_t)ms * 1000) {}
        if (REG_READ(0x600a1110) != 1) break;
        int64_t te = esp_timer_get_time() - t0;
        uint32_t s130 = REG_READ(0x600a1130), s134 = REG_READ(0x600a1134), s10c = REG_READ(0x600a110c),
                 s100 = REG_READ(0x600a1100), cfo = REG_READ(0x600a1548), rssi = REG_READ(0x600a20b0);
        REG_WRITE(0x600a110c, 0);
        REG_WRITE(0x600a1110, 0);
        REG_WRITE(0x600a1100, 0);
        REG_WRITE(0x600a1130, 0);
        events++;
        if (s130 && !s134) ok_events++;
        if (events <= 200) {
            int k = snprintf(t, sizeof(t), "BLEPKT %lld %08lx %08lx %08lx %08lx %d %08lx ", (long long)te,
                             (unsigned long)s130, (unsigned long)s134, (unsigned long)s10c, (unsigned long)s100,
                             (int)(int8_t)cfo, (unsigned long)rssi);
            for (unsigned j = 0; j < 40; j++) k += snprintf(t + k, sizeof(t) - k, "%02x", ble_radio_rx_buffer[j]);
            snprintf(t + k, sizeof(t) - k, "\n");
            reply(t);
        }
    }
    REG_WRITE(0x600a1010, 1);
    rx_en_flag = 0;
    REG_WRITE(0x600a110c, 0);
    REG_WRITE(0x600a1110, 0);
    REG_WRITE(0x600a1100, 0);
    REG_WRITE(0x600a1130, 0);
    AA = aa_saved;
    rx_analog_restore(analog_saved);
    {
        unsigned c0 = 0, c1 = 0, c2 = 0;
        for (unsigned j = 0; j < 320; j++) {
            c0 += ble_radio_rx_buffer[j] != 0x55;
            if (cand1_ok) c1 += cand1[j] != 0xa5;
            if (cand2_ok) c2 += cand2[j] != 0xa5;
        }
        int k = snprintf(t, sizeof(t), "BLEDMA bank0 %u bank1 %d bank2 %d ", c0, cand1_ok ? (int)c1 : -1,
                         cand2_ok ? (int)c2 : -1);
        volatile uint8_t *show = c1 ? cand1 : c2 ? cand2 : (volatile uint8_t *)ble_radio_rx_buffer;
        for (unsigned j = 0; j < 48; j++) k += snprintf(t + k, sizeof(t) - k, "%02x", show[j]);
        snprintf(t + k, sizeof(t) - k, "\n");
        reply(t);
    }
    snprintf(t, sizeof(t), "BLELISTEN %u %08x %u %u %u phy %u cfg %08lx %08lx ok %u\n", ch, aa, ms, events, starts, phy,
             (unsigned long)REG_READ(0x600a1510), (unsigned long)REG_READ(0x600a1514), ok_events);
    reply(t);
    return true;
}
/* BLESNAP <ble_ch> <aa_hex> <rate> [n] [timeout_ms] [delay_us]: local experiment
 * (RESEARCH.md §59.4 step 2, §60). Ring writer on the raw I/Q source (trigger select
 * 15, no hardware trigger: runs until stopped) while the BLE test-mode receiver
 * (LE 1M, access address aa) runs; the CPU polls 0x600a1110 and, delay_us after
 * it reads 1 (access address matched, §59.5), pulses the software trigger: the
 * writer stops on the spot (§58), so the ring ends at that moment.
 * Interrupts are masked while polling (timeout_ms <= 500). Receive only.
 * Reply: "BLESNAP ch aa rate n got wait_us idx_pulse idx_late cfo rssi s134 polls"
 * then the ring as an unpacked DATA capture in memory order. */
static bool ble_snap_command(const char *line) {
    unsigned ch, aa, rate, n = 16384u, timeout_ms = 200, delay_us = 0;
    char x;
    int f = sscanf(line, "BLESNAP %u %x %u %u %u %u %c", &ch, &aa, &rate, &n, &timeout_ms, &delay_us, &x);
    if (f < 3 || f > 6) return false;
    if (ch > 39 || rate > 5 || n < 256 || n > 16384u || timeout_ms < 1 || timeout_ms > 500 || delay_us > 5000) {
        reply("ERR args\n");
        return true;
    }
    ble_clock_once();
    if (REG_READ(0x600a1550) != 0) {
        reply("ERR ble_busy\n");
        return true;
    }
    const uint32_t *data;
    unsigned elapsed;
    if (!spectrum_acquire(256, rate, &data, &elapsed)) return true; /* rate, raw packing, analog setup */
    unsigned analog_saved[2];
    rx_analog_apply(analog_saved);
    uint32_t aa_saved = AA;
    AA = aa;
    ble_rx_init(ch, 1);
    ble_apply_pokes();
    uint32_t ptr = REG_READ(0x600a1834), aa_lo = REG_READ(0x600a151c);
    if (ptr != (((uint32_t)ble_radio_rx_buffer + 3u) & 0x1ffffu) || aa_lo != (aa << 8)) {
        AA = aa_saved;
        rx_analog_restore(analog_saved);
        reply("ERR ble_init\n");
        return true;
    }
    unsigned analog_after_ble[2];
    rx_analog_apply(analog_after_ble);
    volatile uint32_t *buf = (volatile uint32_t *)IQ_BUFFER;
    for (unsigned j = 0; j < 16384u; j++) buf[j] = 0xa5a0055au;
    const uint32_t cr = 0x600a9004, wr = 0x600a9008, own_reg = SRAM_OWNER_REG;
    uint32_t owner = REG_READ(own_reg), cfg_saved = REG_READ(wr);
    REG_WRITE(0x600a110c, 0);
    REG_WRITE(0x600a1110, 0);
    REG_WRITE(0x600a1100, 0);
    REG_WRITE(0x600a1130, 0);
    unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
    REG_WRITE(cr, 0);
    REG_WRITE(wr, (cfg_saved & ~0x001e0000u) | (15u << 17));
    REG_WRITE(own_reg, (owner & ~0xf00u) | 0x10200u);
    (void)REG_READ(own_reg);
    uint32_t ctrl = n | BIT(17);
    REG_WRITE(cr, ctrl | BIT(18));
    REG_WRITE(cr, ctrl);
    REG_WRITE(cr, ctrl | BIT(31));
    ble_rx_start(0, 0);
    int64_t t0 = esp_timer_get_time(), te = -1;
    unsigned polls = 0;
    bool got = false;
    uint32_t idx_pulse = ~0u, cfo = 0, rssi = 0, s134 = 0;
    while (esp_timer_get_time() - t0 < (int64_t)timeout_ms * 1000) {
        polls++;
        if (REG_READ(0x600a1110) == 1) {
            if (delay_us) esp_rom_delay_us(delay_us);
            idx_pulse = REG_READ(wr) & 0x1ffffu;
            REG_WRITE(cr, ctrl | BIT(31) | BIT(19));
            REG_WRITE(cr, ctrl | BIT(31));
            te = esp_timer_get_time() - t0;
            got = true;
            cfo = REG_READ(0x600a1548);
            rssi = REG_READ(0x600a20b0);
            s134 = REG_READ(0x600a1134);
            break;
        }
    }
    esp_rom_delay_us(20);
    uint32_t idx_late = REG_READ(wr) & 0x1ffffu;
    REG_WRITE(cr, 0);
    REG_WRITE(wr, cfg_saved);
    REG_WRITE(own_reg, owner);
    (void)REG_READ(own_reg);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    REG_WRITE(0x600a1010, 1);
    rx_en_flag = 0;
    REG_WRITE(0x600a110c, 0);
    REG_WRITE(0x600a1110, 0);
    REG_WRITE(0x600a1100, 0);
    REG_WRITE(0x600a1130, 0);
    AA = aa_saved;
    rx_analog_restore(analog_saved);
    char t[200];
    snprintf(t, sizeof(t), "BLESNAP %u %08x %u %u %d %lld %ld %ld %d %08lx %lu %u\n", ch, aa, rate, n, (int)got,
             (long long)te, (long)(int32_t)idx_pulse, (long)(int32_t)idx_late, (int)(int8_t)cfo, (unsigned long)rssi,
             (unsigned long)s134, polls);
    reply(t);
    burst_send_capture(n, 0, got ? (uint32_t)te : 0);
    return true;
}
#endif
static bool ring_probe_command(const char *line) {
    unsigned rate;
    char extra;
#if CONFIG_IDF_TARGET_ESP32C5
    if(ring_half_command(line))return true;
    if(mem_info_command(line))return true;
    if(ring_b2_command(line))return true;
    if(ring_rot_command(line))return true;
    if(c5iqs_command(line))return true;
    if(trig_probe_command(line))return true;
    if(ring_trig_command(line))return true;
    if(ble_trig_command(line))return true;
    if(ble_listen_command(line))return true;
    if(ble_snap_command(line))return true;
    if(ble_poke_command(line))return true;
    {unsigned v;char x;
     if(sscanf(line,"DIRECT %u %c",&v,&x)==1&&v<2){c5_direct_capture=v;reply("OK\n");return true;}
     if(!strcmp(line,"BTCLK")){ble_clock_once();reply("OK\n");return true;}   /* §63: does the BT clock remove adctrig's stall? */
     if(!strcmp(line,"DIRECT?")){reply(c5_direct_capture?"DIRECT 1\n":"DIRECT 0\n");return true;}
     /* DIRECTPROBE <rate> [n]: one DIRECT capture with the write index timed (µs from
      * the start bit): start trig first_move idx_full done first_idx idx_end polls */
     unsigned rate,n=IQ_WORDS;int f=sscanf(line,"DIRECTPROBE %u %u %c",&rate,&n,&x);
     if(f==1||f==2){
        if(rate>5||n<16||n>IQ_WORDS){reply("ERR args\n");return true;}
        bool was=c5_direct_capture;c5_direct_capture=true;direct_probe=true;
        const uint32_t *data;unsigned el;bool ok=spectrum_acquire(n,rate,&data,&el);
        direct_probe=false;c5_direct_capture=was;
        char t[200];snprintf(t,sizeof(t),"DIRECTPROBE %u %u ok %d elapsed %u start %lu trig %lu move %ld full %ld done %lu idx %lu %lu polls %lu\n",
            rate,n,(int)ok,el,(unsigned long)dp.start,(unsigned long)dp.trig,(long)(int32_t)dp.move,(long)(int32_t)dp.full,
            (unsigned long)dp.done,(unsigned long)dp.first_idx,(unsigned long)dp.idx_end,(unsigned long)dp.polls);
        reply(t);
        {int k=snprintf(t,sizeof(t),"DIRECTSTEPS");for(unsigned j=0;j<10;j++)k+=snprintf(t+k,sizeof(t)-k," %lu",(unsigned long)dp.step[j]);snprintf(t+k,sizeof(t)-k,"\n");}
        reply(t);return true;}}
    {int off;char x;
     if(sscanf(line,"FOFS %d %c",&off,&x)==1){
        if(off<-2000||off>2000){reply("ERR args\n");return true;}
        c5_fofs=off;rx_ready=false;prepare_rx();reply("OK\n");return true;}
     if(!strcmp(line,"FOFS?")){char t[32];snprintf(t,sizeof(t),"FOFS %d\n",c5_fofs);reply(t);return true;}}
    {unsigned addr,count;char x;
     /* REGS? <hex address> <count>: read up to 16 modem registers (0x600a0000-0x600affff). Read only.
      * The receiver's analog gain can be read back this way: at 5 GHz the word at 0x600a08a8
      * follows the forced index (03ad4514 for 40..42); at 2.4 GHz 0x600a0894/0898 do. */
     if(sscanf(line,"REGS? %x %u %c",&addr,&count,&x)==2){
        if((addr&3u)||addr<0x600a0000u||!count||count>16||addr+4u*count>0x600b0000u){reply("ERR args\n");return true;}
        char t[200];int k=snprintf(t,sizeof(t),"REGS %08x",addr);
        for(unsigned j=0;j<count;j++)k+=snprintf(t+k,sizeof(t)-k," %08x",(unsigned)REG_READ(addr+4u*j));
        snprintf(t+k,sizeof(t)-k,"\n");reply(t);return true;}}
#endif
    if (sscanf(line, "RINGPROBE %u %c", &rate, &extra) != 1) return false;
    if (rate > 6) {
        reply("ERR args\n");
        return true;
    }
    const uint32_t *data;
    unsigned elapsed;
    if (!spectrum_acquire(256, rate, &data, &elapsed)) return true;
#if CONFIG_IDF_TARGET_ESP32
    const uint32_t cr = DUMP_CTRL, wr = DUMP_STATUS, own_reg = DPORT_IRAM_DRAM_AHB_SEL_REG;
    const unsigned count = 16384;
    uint32_t owner = DPORT_REG_READ(own_reg),
             select = (owner & ~DPORT_MAC_DUMP_MODE_M) | (3 << DPORT_MAC_DUMP_MODE_S);
    uint32_t bits = rate == 6 ? BIT(16) : rate == 1 ? BIT(15) : 0;
#elif CONFIG_IDF_TARGET_ESP32S2
    const uint32_t cr = 0x60033d64, wr = 0x60033d68, own_reg = SRAM_OWNER_REG;
    const unsigned count = 8192;
    uint32_t owner = REG_READ(own_reg), select = (owner & ~15u) | 7u;
    uint32_t bits = rate == 6 ? BIT(16) : rate == 1 ? BIT(15) : 0;
#elif CONFIG_IDF_TARGET_ESP32C3
    const uint32_t cr = 0x60033d5c, wr = 0x60033d60, own_reg = SRAM_OWNER_REG;
    const unsigned count = 16384;
    uint32_t owner = REG_READ(own_reg), select = (owner & ~7u) | 2u | 8u;
    uint32_t bits = 0;
#elif CONFIG_IDF_TARGET_ESP32C5
    const uint32_t cr = 0x600a9004, wr = 0x600a9008, own_reg = SRAM_OWNER_REG;
    const unsigned count = 16384;
    uint32_t owner = REG_READ(own_reg), select = (owner & ~0xf00u) | 0x10200u;
    uint32_t bits = 0;
#elif CONFIG_IDF_TARGET_ESP32C6
    const uint32_t cr = 0x600a9004, wr = 0x600a9008, own_reg = SRAM_OWNER_REG;
    const unsigned count = 16384;
    uint32_t owner = REG_READ(own_reg), select = (owner & ~0xf00u) | 0x400u;
    uint32_t bits = 0;
#else
    reply("ERR unsupported\n");
    return true;
#endif
#if !CONFIG_IDF_TARGET_ESP32S31 && !CONFIG_IDF_TARGET_ESP32C61
    volatile uint32_t *probe = (volatile uint32_t *)data;
    for (unsigned j = 0; j < 8; j++) probe[j] = 0xa5c33c5a;
    unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
    REG_WRITE(cr, 0);
    REG_WRITE(own_reg, select);
    (void)REG_READ(own_reg);
    uint32_t ctrl = bits | count | BIT(17);
    REG_WRITE(cr, ctrl | BIT(18));
    REG_WRITE(cr, ctrl);
    unsigned start = esp_cpu_get_cycle_count();
    REG_WRITE(cr, ctrl | BIT(31));
    unsigned prev = REG_READ(wr) & 0x1ffffu, first = prev, wraps = 0, changes = 0;
    while (esp_cpu_get_cycle_count() - start < CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 1000u) {
        unsigned cur = REG_READ(wr) & 0x1ffffu;
        if (cur != prev) changes++;
        if (cur < prev) wraps++;
        prev = cur;
    }
    unsigned live = 0, freed = 0;
    uint32_t live_words[4];
    for (unsigned j = 0; j < 4; j++) live_words[j] = probe[j];
    for (unsigned j = 0; j < 8; j++)
        if (probe[j] != 0xa5c33c5a) live++;
    REG_WRITE(cr, 0);
    REG_WRITE(own_reg, owner);
    (void)REG_READ(own_reg);
    for (unsigned j = 0; j < 8; j++)
        if (probe[j] != 0xa5c33c5a) freed++;
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    char text[128];
    snprintf(text, sizeof(text), "RINGPROBE %u %u %u %u %u %u %u\n", rate, first, prev, wraps, changes, live,
             freed);
    reply(text);
    snprintf(text, sizeof(text), "RINGWORDS %08lx %08lx %08lx %08lx / %08lx %08lx %08lx %08lx\n",
             (unsigned long)live_words[0], (unsigned long)live_words[1], (unsigned long)live_words[2],
             (unsigned long)live_words[3], (unsigned long)probe[0], (unsigned long)probe[1],
             (unsigned long)probe[2], (unsigned long)probe[3]);
    reply(text);
#endif
    return true;
}
#endif
