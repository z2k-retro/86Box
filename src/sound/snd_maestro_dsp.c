/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          ESS Maestro-2E ASSP (the on-chip DSP) interpreter.
 *
 *          The instruction set was worked out on a real MX400 by uploading
 *          test programs (mx400-dspprobe.py rounds 1-5, Dec 2026) and
 *          recording their effect on DSP memory. Measured:
 *          - 16-bit instruction words; two-word forms per mdsp_ins_len().
 *          - Data page BCnn: a direct operand rr < 80h addresses
 *            nn * 80h + rr. SRAM is 1000h-17FFh and 2000h-23FFh (the host
 *            also sees 1000h-17FFh mirrored at 0000h and 0800h).
 *          - Operands rr >= 80h are pointer modes, and pointer access is
 *            pipelined: an access uses the latched address, then the
 *            latch moves to the address the mode names (bits 3:0 0-7 =
 *            the latch itself, 8-F = pointer (rr & 7); bits 6:4 1 = -1,
 *            2 = +1). 0n rr loads pointer n from [rr] and latches
 *            pointer 0; 8B mm moves the latch without an access.
 *          - A 32-bit accumulator; loads/adds/subtracts with the operand
 *            shifted left 0-15 (1n/2n/3n), 8- and 16-bit immediates
 *            (B8/B9/BA, BF8n), AND (08), store low (90) and high of
 *            acc << n (98-9B), store immediate (AE).
 *          - T and P: 50 rr acc += P, P = T * [rr]; 52 rr acc += P,
 *            T = [rr], P = T * [rr]; 51/53 the same with acc -= P.
 *            70/72 acc += P (72 also copies [rr] to [rr + 1], a delay-line
 *            shift), 71 acc = P, 74 acc -= P.
 *          - Branches E0/E3/E8/E9/EB cc aaaa and returns EF cc test acc
 *            > 0 / < 0 / != 0 / == 0 per the cc field; E1/E2 branch on the
 *            bit-test flag set by 4n rr (bit 15 - n); 7980 jump, 7A80
 *            call; 09/89/5F/A2/A9 return; BEC5 n repeats the next
 *            instruction n + 1 times.
 *          Guessed (marked GUESS below) where the programs need something
 *          the probes have not pinned down yet.
 *
 * Authors: Z2k Retro
 *
 *          Copyright 2026 Z2k Retro.
 */
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "snd_maestro_dsp.h"

static int
two_word(uint16_t w)
{
    uint8_t h = w >> 8, l = w & 0xff;
    switch (h) {
        case 0x79: case 0x7A: case 0xAE: case 0xAF: case 0x0C: case 0xBF: case 0x5D: case 0x5E:
            return 1;
        case 0xBE:
            return (l & 0x80) != 0;
        case 0x7B: case 0x7C: case 0x7D: case 0x7F:
        case 0xA9:                     /* A9A0 05C0: the kernel's WaveCache refill */
            return (l & 0x80) != 0;
        default:
            return (h >= 0xE0 && h <= 0xEE) || (h >= 0xF0 && h <= 0xFE);
    }
}

int
mdsp_ins_len(uint16_t w)
{
    return two_word(w) ? 2 : 1;
}

/* ------------------------------------------------------------------ memory */
static uint16_t *
dmem(mdsp_t *d, uint16_t a)
{
    if (a >= 0x1000 && a < 0x1800)
        return &d->data[a];
    if (a >= 0x2000 && a < 0x2400)
        return &d->data[a];
    if (a >= 0x0400 && a < 0x0600) /* WaveCache window (datasheet table 7) */
        return &d->data[a];
    return NULL;
}

static uint16_t
rd(mdsp_t *d, uint16_t a)
{
    uint16_t *p = dmem(d, a);
    return p ? *p : 0;
}

static void
wr(mdsp_t *d, uint16_t a, uint16_t v)
{
    uint16_t *p = dmem(d, a);
    if (p)
        *p = v;
}

uint16_t
mdsp_host_read(mdsp_t *d, int space, uint16_t addr)
{
    if (space == 2)
        return d->prog[addr & (MDSP_PROG_WORDS - 1)];
    if (addr < 0x1000 && !(addr >= 0x0400 && addr < 0x0600))
        addr = 0x1000 | (addr & 0x7ff);
    else if (addr >= 0x2400 && addr < 0x4000)
        addr = 0x2000 | (addr & 0x3ff);
    return rd(d, addr);
}

void
mdsp_host_write(mdsp_t *d, int space, uint16_t addr, uint16_t val)
{
    if (space == 2) {
        d->prog[addr & (MDSP_PROG_WORDS - 1)] = val;
        return;
    }
    if (addr < 0x1000 && !(addr >= 0x0400 && addr < 0x0600))
        addr = 0x1000 | (addr & 0x7ff);
    else if (addr >= 0x2400 && addr < 0x4000)
        addr = 0x2000 | (addr & 0x3ff);
    wr(d, addr, val);
}

/* ------------------------------------------------------------------ operands */
/* Pointer addressing (rounds 4-6). One pointer is "current". A pointer-mode
   operand m (>= 80h) first steps the current pointer by bits 6:4 (1 = -1,
   2 = +1, 0/3 = none; 4-7 not understood), then, if bit 3 is set, makes
   pointer (m & 7) current. Accesses are pipelined: an instruction uses the
   address left by the previous pointer operation, and leaves the (new)
   current pointer's value for the next one. */
static void
mode_step(mdsp_t *d, uint8_t m)
{
    int mod = (m >> 4) & 7;
    /* round 6: 0B rr adds [rr] to the step, so 0B16 then AAA0 moved
       pointer 4 by 1 + [1016h] */
    if (mod == 1)
        d->ptr[d->cur] -= 1 + d->step;
    else if (mod == 2)
        d->ptr[d->cur] += 1 + d->step;
    if (m & 8)
        d->cur = m & 7;
    d->latch = d->ptr[d->cur];       /* modes 4-7: no visible step (round 4) */
}

/* effective address of operand rr: direct, or the latched address */
static uint16_t
ea(mdsp_t *d, uint8_t rr)
{
    if (rr < 0x80)
        return (uint16_t) (d->dp * 0x80 + rr);
    uint16_t a = d->latch;
    mode_step(d, rr);
    return a;
}

static int32_t
sx(uint16_t v)
{
    return (int16_t) v;
}

/* condition field of branches/returns (rounds 3 and 5) */
static int
cond(const mdsp_t *d, uint8_t cc)
{
    int32_t a = d->acc;
    if (cc == 0x01)
        return 0;
    if (!(cc & 0x0c))
        return 1;               /* 00, 02, 10, 20, 40, 80: always */
    int r = 0;
    if (cc & 0x04)
        r |= (cc & 0x40) ? (a < 0) : (a > 0);
    if (cc & 0x08)
        r |= (cc & 0x80) ? (a == 0) : (a != 0);
    return r;
}

static void
unknown(mdsp_t *d, uint16_t w)
{
    uint8_t h = w >> 8;
    if (!(d->unknown_seen[h >> 5] & (1u << (h & 31)))) {
        d->unknown_seen[h >> 5] |= 1u << (h & 31);
        if (d->host.log) {
            char buf[64];
            snprintf(buf, sizeof buf, "dsp: unmodelled opcode %04X at %04X\n", w, d->pc);
            d->host.log(d->host.priv, buf);
        }
    }
}

static void
push(mdsp_t *d, uint16_t a)
{
    d->stack[d->sp & 15] = a;
    d->sp++;
}

static uint16_t
pop(mdsp_t *d)
{
    d->sp--;
    return d->stack[d->sp & 15];
}

void
mdsp_reset(mdsp_t *d)
{
    /* Control B 0 -> 1 restarts at 0000h. Registers, pointers, T, P and the
       page are NOT reset by this on the real chip (they carried over between
       probe runs), so only the flow-control state is cleared here. */
    d->pc      = 0;
    d->dp      = 0;     /* round 2: without BCnn, direct writes went nowhere */
    d->ptr[0]  = 0;     /* round 5: 80rr (store pointer 0) gave 0 unless it was set first */
    d->cur     = 0;
    d->step    = 0;
    d->latch   = 0;
    d->sp      = 0;
    d->rpt     = 0;
    d->blk     = 0;
    d->running = 1;
    d->waiting = 0;
}

/* ------------------------------------------------------------------ execute */
static void
step(mdsp_t *d)
{
    uint16_t pc  = d->pc;
    uint16_t w   = d->prog[pc & (MDSP_PROG_WORDS - 1)];
    uint16_t w2  = d->prog[(pc + 1) & (MDSP_PROG_WORDS - 1)];
    uint8_t  h   = w >> 8, l = w & 0xff;
    int      len = mdsp_ins_len(w);
    uint16_t npc = pc + len;
    uint16_t a;

    if (h >= 0x10 && h <= 0x1f) {               /* acc = [rr] << n */
        d->acc = sx(rd(d, ea(d, l))) << (h & 15);
    } else if (h >= 0x20 && h <= 0x2f) {        /* acc += [rr] << n */
        d->acc += sx(rd(d, ea(d, l))) << (h & 15);
    } else if (h >= 0x30 && h <= 0x3f) {        /* acc -= [rr] << n */
        d->acc -= sx(rd(d, ea(d, l))) << (h & 15);
    } else if (h >= 0x40 && h <= 0x4f) {        /* test bit 15 - n */
        d->tc = (rd(d, ea(d, l)) >> (15 - (h & 15))) & 1;
    } else if (h >= 0x01 && h <= 0x07) {        /* pointer n <- [rr] */
        d->ptr[h] = rd(d, ea(d, l));
        d->latch  = d->ptr[d->cur];
    } else if (h >= 0x90 && h <= 0x97) {        /* store low word of acc << n */
        wr(d, ea(d, l), (uint16_t) ((uint32_t) d->acc << (h & 7)));
    } else if (h >= 0x98 && h <= 0x9f) {        /* store high word of acc << n */
        wr(d, ea(d, l), (uint16_t) (((uint32_t) d->acc << (h & 7)) >> 16));
    } else if (h >= 0xe0 && h <= 0xee) {        /* conditional branches */
        int take;
        switch (h) {
            case 0xe1: take = d->tc; break;
            case 0xe2: take = !d->tc; break;
            case 0xe0: case 0xe3: case 0xe8: case 0xe9: case 0xeb:
                take = cond(d, l); break;
            case 0xec: case 0xed:               /* GUESS: computed targets, not understood */
                unknown(d, w); take = 0; break;
            default:
                take = 0; break;                /* E4-E7, EA, EE: never on acc */
        }
        if (take)
            npc = w2;
    } else switch (h) {
        case 0x00:
            d->ptr[0] = rd(d, ea(d, l));
            d->latch  = d->ptr[d->cur];
            break;
        case 0x08:
            /* acc <- register rr (the kernel saves context with 081A 9075 ...
               and loads pointer 0 with 0810). Registers 10h-17h are the
               pointers. Round 2's "AND" reading was register 11h being 0. */
            if (l < 0x80)
                d->acc = ((l & 0x78) == 0x10) ? d->ptr[l & 7] : d->reg[l];
            else
                unknown(d, w);
            break;
        case 0x09: case 0x89:
            npc = pop(d);
            break;
        case 0x5f: case 0xa2:                  /* returned with low byte 00h/80h (round 4) */
            if (l == 0x00 || l == 0x80)
                npc = pop(d);
            else
                unknown(d, w);
            break;
        case 0x0a:                              /* acc << 1, bit 15 of [rr] in (round 2) */
            d->acc = (int32_t) (((uint32_t) d->acc << 1) | (rd(d, ea(d, l)) >> 15));
            break;
        case 0x0c:                              /* OUT port <- [rr] */
            a = rd(d, ea(d, l));
            if (d->host.io_out)
                d->host.io_out(d->host.priv, w2, a);
            break;
        case 0x50: case 0x51: case 0x52: case 0x53: {
            uint16_t ad = ea(d, l);
            uint16_t v  = rd(d, ad);
            if (h & 1)
                d->acc -= d->p;
            else
                d->acc += d->p;
            if (h != 0x50)
                d->t = (int16_t) v;
            d->p = (int32_t) d->t * sx(v);
            (void) ad;
            break;
        }
        case 0x60: d->acc += sx(rd(d, ea(d, l))); break;
        case 0x61: d->acc += (int32_t) ((uint32_t) rd(d, ea(d, l)) << 16); break;
        case 0x62: case 0x63:
            d->acc += sx(rd(d, ea(d, l))); break;
        case 0x6c: d->acc ^= rd(d, ea(d, l)); break;   /* round 6: XOR */
        case 0x6d: d->acc |= rd(d, ea(d, l)); break;   /* round 6: OR */
        case 0x64: d->acc -= sx(rd(d, ea(d, l))) + 1; break;   /* round 6: acc + ~x */
        case 0x66: case 0x67:
            d->acc -= sx(rd(d, ea(d, l))); break;
        case 0x65: d->acc -= (int32_t) ((uint32_t) rd(d, ea(d, l)) << 16); break;
        case 0x68: (void) ea(d, l); d->acc = 0x8000; break;
        case 0x69: case 0x6b:
            d->acc = sx(rd(d, ea(d, l)));
            break;
        case 0x6a: case 0x6e:                   /* load high word */
            d->acc = (int32_t) ((uint32_t) rd(d, ea(d, l)) << 16); break;
        /* product to accumulator (rounds 2, 4, 5): 70/72 acc += P, 71 acc = P,
           74 acc -= P; 72 also moves its operand up one word */
        case 0x70: (void) ea(d, l); d->acc += d->p; break;
        case 0x71: (void) ea(d, l); d->acc = d->p; break;
        case 0x72: a = ea(d, l); d->acc += d->p; wr(d, a + 1, rd(d, a)); break;
        case 0x77: case 0xab: a = ea(d, l); wr(d, a + 1, rd(d, a)); unknown(d, w); break; /* moves; rest unknown */
        case 0x74: (void) ea(d, l); d->acc -= d->p; break;
        case 0x79: npc = w2; break;             /* JMP */
        case 0x7b:                              /* round 6: branch if the current pointer was non-zero, then step it */
            if (l & 0x80) {
                uint16_t old = d->ptr[d->cur];
                if (l & 8) {
                    mode_step(d, (uint8_t) (l & 0x8f));      /* select first */
                    old = d->ptr[d->cur];
                    mode_step(d, (uint8_t) (l & 0xf0));
                } else
                    mode_step(d, l);
                if (old != 0)
                    npc = w2;
            } else
                unknown(d, w);
            break;
        case 0x7a: push(d, npc); npc = w2; break; /* CALL */
        case 0x80:
            /* store pointer 0 (81-87: pointers 1-7, round 6). The kernel's
               S/PDIF routine does 0CA0 (OUT through pointer 0, then +1) and
               8068 to keep its buffer position at data 1068h. */
            wr(d, ea(d, l), d->ptr[0]);
            break;
        case 0x81: case 0x82: case 0x83: case 0x84: case 0x85: case 0x86: case 0x87:
            wr(d, ea(d, l), d->ptr[h & 7]);    /* round 6: store pointer n */
            break;
        case 0x88:                              /* register rr <- acc (10h-17h: pointers) */
            if ((l & 0x78) == 0x10) {
                d->ptr[l & 7] = (uint16_t) d->acc;
                d->latch      = d->ptr[d->cur];
            } else
                d->reg[l & 0x7f] = (uint16_t) d->acc;
            break;
        case 0x8b: mode_step(d, l); break;      /* pointer step/select, no access */
        case 0x0b:                              /* round 6: pointer step extra = [rr] (GUESS: one-shot?) */
            d->step = rd(d, ea(d, l));
            break;
        case 0x78:                              /* round 6: current pointer += ii */
            d->ptr[d->cur] += l;
            d->latch = d->ptr[d->cur];
            break;
        case 0xa0:                              /* round 2/6: doubles acc with a pointer operand only */
            if (l >= 0x80) {
                (void) ea(d, l);
                d->acc <<= 1;
            }
            break;
        case 0x75:                              /* round 6: P high word <- [rr] */
            d->p = (int32_t) (((uint32_t) rd(d, ea(d, l)) << 16) | ((uint32_t) d->p & 0xffff));
            break;
        case 0x8c: case 0x8d: case 0xa4:        /* round 6: store an internal register (0 in tests) */
            wr(d, ea(d, l), 0);
            break;
        case 0xa6: case 0xac:                   /* round 6: store an internal register (FFFFh in tests) */
            wr(d, ea(d, l), 0xffff);
            break;
        case 0x0d: case 0x0e:
            /* Round 6: the test program stopped here (no state dump). The
               kernel uses 0D3C/0D7E after storing a flag, so this is probably
               "wait for an event". GUESS: stall until an interrupt. */
            d->waiting = 1;
            npc = pc + len;
            break;
        case 0xae: wr(d, ea(d, l), w2); break;
        case 0xaf:
            wr(d, ea(d, l), d->host.io_in ? d->host.io_in(d->host.priv, w2) : 0);
            break;
        case 0xb8: d->acc += l; break;
        case 0xb9: d->acc = l; break;
        case 0xba: d->acc -= l; break;
        case 0xbc: d->dp = l; break;
        case 0xbb:                              /* GUESS: repeat next instruction l + 1 times (BB0F before A9A0) */
            d->rpt    = l + 1;
            d->rpt_pc = npc;
            break;
        case 0xa9:
            if (l & 0x80) {                     /* A9 mm aaaa: [aaaa++] <- [@mm] (with BB, a block copy) */
                uint16_t src = ea(d, l);
                uint16_t dst = w2 + d->blkmove;
                wr(d, dst, rd(d, src));
                d->blkmove++;
                if (!(d->rpt && pc == d->rpt_pc && d->rpt > 1))
                    d->blkmove = 0;
            } else if (l == 0x00)
                npc = pop(d);
            else
                unknown(d, w);
            break;
        case 0xbe:
            if (l == 0xc5) {                    /* repeat next instruction w2 + 1 times */
                d->rpt    = w2 + 1;
                d->rpt_pc = npc;
            } else if (l == 0xc6) {             /* GUESS: block loop to w2, count in reg 09h */
                d->blk       = d->reg[0x09] + 1;
                d->blk_start = npc;
                d->blk_end   = w2;
            } else if (l == 0x01) {
                d->acc = ~d->acc;               /* round 6 */
            } else if (l == 0x02) {
                d->acc = -d->acc;
            } else if (l == 0x03 || l == 0x12 || l == 0x1c || l == 0x1d || l == 0x1f || l == 0x59) {
                d->acc = 0;                     /* GUESS for 59/1C-1F: they cleared acc in round 6 */
            } else if (l == 0x09 || l == 0x0c || l == 0x14 || l == 0x16) {
                d->acc <<= 1;
            } else if (l == 0x0a || l == 0x0d || l == 0x15 || l == 0x17) {
                d->acc >>= 1;
            } else if (l == 0x19) {
                d->acc -= 1;
            } else if (l == 0x20 || l == 0x21 || l == 0x30 || l == 0x38 || l == 0x3a || l == 0x3d || (l >= 0x60 && l < 0x80)) {
                d->waiting = 1;                 /* round 6: stopped the program, like 0D/0E */
            } else if (!(l & 0x80)) {
                /* BE04/10/1E/40/41/43/47 etc.: no visible effect on acc */
            } else
                unknown(d, w);
            break;
        case 0xbf:
            if (l & 0x80)
                d->acc = sx(w2) << (l & 15);
            else if ((l & 0xf8) == 0x08) {      /* BF08+n: pointer n <- imm (kernel: BF09 1000 then 69A9) */
                d->ptr[l & 7] = w2;
                d->latch      = d->ptr[0];
            } else
                d->reg[l & 0x7f] = w2;
            break;
        case 0xef:
            if (cond(d, l))
                npc = pop(d);
            break;
        default:
            unknown(d, w);
            if (l >= 0x80)
                (void) ea(d, l);
            break;
    }

    /* repeat (BEC5) and block loop (BEC6) */
    if (d->rpt && pc == d->rpt_pc) {
        if (--d->rpt > 0)
            npc = pc;
    } else if (d->blk && pc == d->blk_end && npc == (uint16_t) (pc + len)) {
        if (--d->blk > 0)
            npc = d->blk_start;
    }
    d->pc = npc;
    d->steps++;
}

int
mdsp_run(mdsp_t *d, int n)
{
    int i;
    for (i = 0; i < n && d->running && !d->waiting; i++)
        step(d);
    return i;
}

/* ------------------------------------------------------------------ disassembler */
int
mdsp_disasm(const uint16_t *w, uint16_t pc, char *buf, int len)
{
    uint8_t h = w[0] >> 8, l = w[0] & 0xff;
    int     n = mdsp_ins_len(w[0]);
    char    op[16];

    if (l >= 0x80)
        snprintf(op, sizeof op, "@%s%d%s", (l & 8) ? "p" : "L", (l & 8) ? (l & 7) : 0,
                 ((l >> 4) & 7) == 1 ? "-" : ((l >> 4) & 7) == 2 ? "+" : ((l >> 4) & 7) ? "?" : "");
    else
        snprintf(op, sizeof op, "%02Xh", l);
#define P(...) snprintf(buf, len, __VA_ARGS__)
    if (h >= 0x10 && h <= 0x1f) P("ld    acc, %s<<%d", op, h & 15);
    else if (h >= 0x20 && h <= 0x2f) P("add   acc, %s<<%d", op, h & 15);
    else if (h >= 0x30 && h <= 0x3f) P("sub   acc, %s<<%d", op, h & 15);
    else if (h >= 0x40 && h <= 0x4f) P("btst  %s, bit %d", op, 15 - (h & 15));
    else if (h <= 0x07 && h != 0x00) P("ldp   p%d, %s", h, op);
    else if (h >= 0x90 && h <= 0x97) P("st    %s, acc<<%d.lo", op, h & 7);
    else if (h >= 0x98 && h <= 0x9f) P("st    %s, acc<<%d.hi", op, h & 7);
    else if (h >= 0xe0 && h <= 0xee) P("b%02X   cc=%02X, %04X", h, l, w[1]);
    else switch (h) {
        case 0x00: P("ldp   p0, %s", op); break;
        case 0x08: P("ld    acc, r%02X", l); break;
        case 0xa9: if (l & 0x80) P("move  [%04X+], %s", w[1], op); else P("retA9"); break;
        case 0xbb: P("rpt   %d", l + 1); break;
        case 0x09: case 0x89: case 0x5f: case 0xa2: P("ret%02X", h); break;
        case 0x0c: P("out   %04X, %s", w[1], op); break;
        case 0x50: P("mac   %s (+P, P=T*x)", op); break;
        case 0x51: P("msuT  %s (-P, T=x, P=T*x)", op); break;
        case 0x52: P("macT  %s (+P, T=x, P=T*x)", op); break;
        case 0x53: P("msuT  %s (-P, T=x, P=T*x)", op); break;
        case 0x61: P("addh  acc, %s", op); break;
        case 0x62: case 0x63: case 0x6c: case 0x6d: P("add%02X acc, %s", h, op); break;
        case 0x64: case 0x66: case 0x67: P("sub%02X acc, %s", h, op); break;
        case 0x65: P("subh  acc, %s", op); break;
        case 0x68: P("ld    acc, 8000h"); break;
        case 0x69: P("ld    acc, %s", op); break;
        case 0x6a: P("ldh   acc, %s", op); break;
        case 0x70: P("add   acc, P"); break;
        case 0x71: P("ld    acc, P"); break;
        case 0x72: P("add   acc, P; move %s", op); break;
        case 0x74: P("sub   acc, P"); break;
        case 0x79: P("jmp   %04X", w[1]); break;
        case 0x7a: P("call  %04X", w[1]); break;
        case 0x80: P("st    %s, latch", op); break;
        case 0x81: case 0x82: case 0x83: case 0x84: case 0x85: case 0x86: case 0x87: P("stp   %s, p%d", op, h & 7); break;
        case 0x88: P("mov   r%02X, acc", l); break;
        case 0x8b: P("lea   %s", op); break;
        case 0xae: P("st    %s, #%04X", op, w[1]); break;
        case 0xaf: P("in    %s, %04X", op, w[1]); break;
        case 0xb8: P("add   acc, #%02X", l); break;
        case 0xb9: P("ld    acc, #%02X", l); break;
        case 0xba: P("sub   acc, #%02X", l); break;
        case 0xbc: P("page  %02X", l); break;
        case 0xbe:
            if (l == 0xc5) P("rpt   %d", w[1] + 1);
            else if (l == 0xc6) P("loop  to %04X", w[1]);
            else P("ctl   %02X%s", l, n == 2 ? " +imm" : "");
            break;
        case 0xbf:
            if (l & 0x80) P("ld    acc, #%04X<<%d", w[1], l & 15);
            else if ((l & 0xf8) == 0x08) P("ldp   p%d, #%04X", l & 7, w[1]);
            else P("mov   r%02X, #%04X", l, w[1]);
            break;
        case 0xef: P("ret?  cc=%02X", l); break;
        default:
            if (n == 2) P("?%04X %04X", w[0], w[1]);
            else P("?%04X", w[0]);
    }
#undef P
    (void) pc;
    return n;
}
