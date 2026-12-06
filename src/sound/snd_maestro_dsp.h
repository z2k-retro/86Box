/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          ESS Maestro-2E ASSP (the on-chip DSP) interpreter.
 *
 *          The instruction set is undocumented. Everything here was worked
 *          out by running test programs on a real Diamond Monster Sound
 *          MX400 (ES1970 / Maestro-2E) and recording their effect on DSP
 *          memory; see snd_maestro_dsp.c for what is measured and what is
 *          still a guess.
 *
 * Authors: Z2k Retro
 *
 *          Copyright 2026 Z2k Retro.
 */
#ifndef SND_MAESTRO_DSP_H
#define SND_MAESTRO_DSP_H

#include <stdint.h>

#define MDSP_PROG_WORDS 0x1000
#define MDSP_DATA_WORDS 0x4000

typedef struct mdsp_t mdsp_t;

typedef struct mdsp_host_t {
    void *priv;
    uint16_t (*io_in)(void *priv, uint16_t port);              /* AF rr pppp */
    void (*io_out)(void *priv, uint16_t port, uint16_t value);   /* 0C rr pppp */
    void (*log)(void *priv, const char *msg);
} mdsp_host_t;

struct mdsp_t {
    mdsp_host_t host;

    uint16_t prog[MDSP_PROG_WORDS];
    uint16_t data[MDSP_DATA_WORDS];  /* DSP data space 0000h-3FFFh */

    /* architectural state */
    uint16_t pc;
    int32_t  acc;
    int32_t  p;     /* product */
    int16_t  t;     /* multiplier input */
    uint16_t ptr[8];
    uint16_t latch; /* address the next pointer-mode access uses */
    uint8_t  cur;   /* current pointer (rounds 4-6) */
    uint16_t step;  /* extra pointer step set by 0B rr (round 6) */
    uint16_t blkmove; /* offset within an A9 block copy */
    uint8_t  dp;    /* data page (BCnn) */
    uint8_t  tc;    /* bit-test flag (4n rr) */
    uint16_t reg[0x80];

    uint16_t stack[16];
    int      sp;

    int      rpt;        /* BEC5: remaining repeats of the instruction at rpt_pc */
    uint16_t rpt_pc;
    int      blk;        /* BEC6: remaining passes of the block rpt_start..blk_end */
    uint16_t blk_start, blk_end;

    int      running;
    int      waiting;    /* stalled in 0D/0E/BE2x-style wait until an interrupt */
    uint32_t unknown_seen[256 / 32];   /* opcode high bytes executed but not modelled */
    uint64_t steps;
};

void     mdsp_reset(mdsp_t *d);      /* control B 0 -> 1: start at 0000h */
int      mdsp_run(mdsp_t *d, int n); /* execute up to n instructions; returns how many */
uint16_t mdsp_host_read(mdsp_t *d, int space, uint16_t addr);
void     mdsp_host_write(mdsp_t *d, int space, uint16_t addr, uint16_t val);
int      mdsp_disasm(const uint16_t *w, uint16_t pc, char *buf, int len); /* returns words used */
int      mdsp_ins_len(uint16_t w);

#endif
