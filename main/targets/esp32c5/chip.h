#pragma once
#include "rx_tuning.h"
#define SRAM_OWNER_REG 0x60095004u
#define IQ_WORDS       16380u
#define IQ_BUFFER      ((uint32_t *)0x40830000)
#define BURST_ID       "C5SDR"
/* C5 ownership bit 1 covers an entire 128 KiB bank. */
SOC_RESERVE_MEMORY_REGION(0x40820000, 0x40840000, c5_rf_dump);
extern void adctrig(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);
#ifdef RING_PROBE
/* DIRECT 1 (local experiment, TODO "ESP-SDR 快照觸發" (c), RESEARCH.md §63): the
 * same finite software-trigger capture as adctrig(n-1, 0, 0, divider*2, 0...),
 * written out register by register from the disassembly (research/
 * c5_adctrig_disasm.txt), minus the closing phy_printf. Arguments 3 and 5-9 are
 * 0 in ESP-SDR, so the tone, gain-forcing and loop-delay branches are left out.
 * adctrig's own wait is up to 1,000,000 ticks of 0x600ad800; here 50 ms. */
static bool c5_direct_capture;
static bool direct_probe;   /* DIRECTPROBE: time the write index (§63) */
static struct { uint32_t start, trig, move, full, done, first_idx, idx_end, polls, step[10]; } dp;
#include "esp_timer.h"
#include "esp_cpu.h"
static bool direct_capture(unsigned n, unsigned divider) {
    const uint32_t cr = 0x600a9004, cfg = 0x600a9008, pack = 0x600a9018;
    uint32_t st[12]; unsigned ns = 0; st[ns++] = esp_cpu_get_cycle_count();
    /* 0x30: rate field 0x600a9008[23:21] = (divider*2) >> 1 (0 if divider*2 <= 1) */
    uint32_t rate = (divider * 2u > 1u) ? divider : 0u;
    REG_WRITE(cfg, (REG_READ(cfg) & 0xff1fffffu) | ((rate << 21) & 0x00e00000u));
    st[ns++] = esp_cpu_get_cycle_count();
    /* 0x4a-0x66: 0x600a9c04 = ~0, 0x600a0800 |= 4 */
    REG_WRITE(0x600a9c04, 0xffffffffu);
    st[ns++] = esp_cpu_get_cycle_count();
    REG_WRITE(0x600a0800, REG_READ(0x600a0800) | 4u);
    st[ns++] = esp_cpu_get_cycle_count();
    /* 0x6a-0x8a: count = n, clear bit 17 (no ring) */
    REG_WRITE(cr, (REG_READ(cr) & 0xfffe0000u) | (n & 0x1ffffu));
    REG_WRITE(cr, REG_READ(cr) & ~BIT(17));
    /* 0x8c-0xbe: packing 27/26/25/24 in 0x600a9018[23:0]; 0xf2: set bit 24 */
    uint32_t p = REG_READ(pack);
    p = (p & 0xff03ffffu) | (27u << 18);
    p = (p & 0xfffc0fffu) | (26u << 12);
    p = (p & 0xfffff03fu) | (25u << 6);
    p = (p & 0xffffffc0u) | 24u;
    REG_WRITE(pack, p | BIT(24));
    st[ns++] = esp_cpu_get_cycle_count();
    /* 0xfc-0x11e: SRAM owner [11:8] = 2 (bank 1), then bit 16 */
    REG_WRITE(SRAM_OWNER_REG, (REG_READ(SRAM_OWNER_REG) & 0xfffff0ffu) | 0x200u);
    REG_WRITE(SRAM_OWNER_REG, REG_READ(SRAM_OWNER_REG) | 0x10000u);
    st[ns++] = esp_cpu_get_cycle_count();
    /* 0x120-0x12a: clear control bits 20, 21 */
    REG_WRITE(cr, REG_READ(cr) & 0xffcfffffu);
    st[ns++] = esp_cpu_get_cycle_count();
    /* mode 0 (.L148) clears 0x600a20b4 bit 0 (the BLE-path gate, §59) here. That
     * register sits in the BT block; with the BT modem clock off (ESP-SDR never
     * enables it) every read or write of it stalls 819 us = 65536 cycles at 80 MHz,
     * i.e. a bus timeout, and adctrig does one read and one write: that is the
     * ~1.64 ms per snapshot (§44, §63). The write has no effect then anyway, and
     * BLETRIG restores the bit itself, so it is skipped. Trigger select 15: */
    st[ns++] = esp_cpu_get_cycle_count();
    st[ns++] = esp_cpu_get_cycle_count();
    REG_WRITE(cfg, REG_READ(cfg) | 0x001e0000u);
    st[ns++] = esp_cpu_get_cycle_count();
    /* .L149: start; mode 0 (.L150/.L151): pulse the software trigger, bit 19 */
    uint32_t c0 = esp_cpu_get_cycle_count();
    REG_WRITE(cr, REG_READ(cr) | BIT(31));
    uint32_t c_start = esp_cpu_get_cycle_count();
    REG_WRITE(cr, REG_READ(cr) | BIT(19));
    REG_WRITE(cr, REG_READ(cr) & ~BIT(19));
    uint32_t c_trig = esp_cpu_get_cycle_count();
    /* .L159: wait for done, bit 18; DIRECTPROBE also times the write index */
    int64_t t0 = esp_timer_get_time();
    bool done;
    uint32_t first_idx = REG_READ(cfg) & 0x1ffffu, c_move = 0, c_full = 0, polls = 0;
    while (!(done = (REG_READ(cr) & BIT(18)) != 0) && esp_timer_get_time() - t0 < 50000) {
        if (direct_probe) {
            uint32_t i = REG_READ(cfg) & 0x1ffffu;
            polls++;
            if (!c_move && i != first_idx) c_move = esp_cpu_get_cycle_count();
            if (!c_full && i >= n - 1) c_full = esp_cpu_get_cycle_count();
        }
    }
    uint32_t c_done = esp_cpu_get_cycle_count();
    if (direct_probe) {
        const uint32_t mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
        dp.start = (c_start - c0) / mhz; dp.trig = (c_trig - c0) / mhz;
        dp.move = c_move ? (c_move - c0) / mhz : ~0u; dp.full = c_full ? (c_full - c0) / mhz : ~0u;
        dp.done = (c_done - c0) / mhz; dp.first_idx = first_idx; dp.polls = polls;
        dp.idx_end = REG_READ(cfg) & 0x1ffffu;
        for (unsigned k = 0; k + 1 < ns && k < 10; k++) dp.step[k] = (st[k + 1] - st[k]) / mhz;
        dp.step[ns - 1 < 10 ? ns - 1 : 9] = (c0 - st[ns - 1]) / mhz;
    }
    /* .L158: stop, hand the bank back ([11:8] = 0, bit 16 = 0); no phy_printf */
    REG_WRITE(cr, REG_READ(cr) & ~BIT(31));
    REG_WRITE(SRAM_OWNER_REG, REG_READ(SRAM_OWNER_REG) & 0xfffff0ffu);
    REG_WRITE(SRAM_OWNER_REG, REG_READ(SRAM_OWNER_REG) & ~0x10000u);
    return done;
}
#endif
static bool stock_capture(unsigned n, unsigned divider) {
#ifdef RING_PROBE
    if (c5_direct_capture) return direct_capture(n, divider);
#endif
    adctrig(n - 1, 0, 0, divider * 2, 0, 0, 0, 0, 0);
    return true; /* Common sentinel check detects incomplete stock captures. */
}
static bool frequency_valid(unsigned mhz) {
    return rx_frequency_valid(mhz);
}

#include "tuning.h"
