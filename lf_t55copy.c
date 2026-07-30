//-----------------------------------------------------------------------------
// Copyright (C) Dilhan Zekeriyya Mert, 2026
// Copyright (C) Proxmark3 contributors. See AUTHORS.md for details.
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// See LICENSE.txt for the text of the license.
//-----------------------------------------------------------------------------
// LF T55xx raw block cloner - standalone mode  (LF_T55COPY)
//
// Reads a source T5577 block-for-block (config + data blocks) and writes the
// exact same blocks onto a blank target T5577. Because it copies the raw
// blocks, it faithfully reproduces whatever the source emits - it does NOT
// need the card to decode as a known format (HID / EM / etc). This is what you
// want when a reader only checks the "unique id" the card broadcasts.
//
// Workflow (button-driven, no PC):
//   State READ  (LED A on):  hold button -> read source card into memory
//   State WRITE (LED D on):  hold button -> write memory onto target card
//
// LED feedback:
//   A solid            = ready to read a source card
//   A triple-blink     = source read OK, now in WRITE state
//   B error-blink      = source read failed (no card / unsupported modulation)
//   D solid            = ready to write to a target card
//   D triple-blink     = target write done, back to READ state
//   all blink on exit  = client reconnected, shell handed back
//
// Limitations:
//   * Handles FSK (FSK1/1a/2/2a) and ASK/Manchester T55xx cards - covers HID,
//     AWID, EM410x, Indala-ASK, etc. PSK/Indala-PSK and NRZ are NOT decoded.
//   * Password-protected tags are not handled (read/write assume no pwd).
//   * Copies page 0 blocks 0..maxblock only (page 1 is read-only trace data).
//
// Attribution: the standalone read->write flow is written for this mode. It
// reuses the existing PM3 LF library (T55xxReadBlock / T55xxWriteBlock and the
// lfdemod primitives) and adapts the block0 detection approach from the
// client's cmdlft55xx.c test().
//-----------------------------------------------------------------------------
#include "standalone.h"
#include "proxmark3_arm.h"
#include "appmain.h"
#include "fpgaloader.h"
#include "util.h"
#include "dbprint.h"
#include "ticks.h"
#include "lfops.h"
#include "lfsampling.h"
#include "lfdemod.h"
#include "BigBuf.h"
#include "commonutil.h" // ARRAYLEN
#include "pm3_cmd.h"    // t55xx_write_block_t

void ModInfo(void) {
    DbpString("  LF T55xx raw block copy  (read source, then clone to target)");
}

#define T55_MAX_BLOCKS   8

// datamod field values (block0 bits, matches (block0 >> 12) & 0x1F)
#define MOD_FSK1   0x04
#define MOD_FSK2   0x05
#define MOD_FSK1a  0x06
#define MOD_FSK2a  0x07
#define MOD_ASK    0x08

// Set this to 1 to dump raw demod diagnostics when a source read fails.
#define T55COPY_DEBUG 0

// A detected/locked source configuration.
typedef struct {
    uint8_t  modtype;   // one of MOD_* above
    uint8_t  rflen;     // bit clock (RF/n)
    uint8_t  invert;    // demod invert flag
    uint8_t  fchigh;    // FSK only
    uint8_t  fclow;     // FSK only
    uint8_t  offset;    // bit offset of block start in the demod buffer (found at detect)
} t55_cfg_t;

// Pack 'len' bits (MSB first) out of a demod bit-buffer starting at 'start'.
static uint32_t packbits(const uint8_t *bits, size_t start, uint8_t len) {
    uint32_t v = 0;
    for (uint8_t i = 0; i < len; i++)
        v = (v << 1) | (bits[start + i] & 1);
    return v;
}

// Run the demod matching cfg over the samples currently in BigBuf.
// Returns number of demodulated bits (0 on failure). Bits land back in 'dest'.
static size_t demod_current(const t55_cfg_t *cfg, uint8_t *dest, size_t nsamples) {
    int start = 0;
    if (cfg->modtype == MOD_ASK) {
        size_t size = nsamples;
        int clk = cfg->rflen, invert = cfg->invert, maxErr = 100;
        int res = askdemod_ext(dest, &size, &clk, &invert, maxErr, 0, 1, &start);
        if (res < 0) return 0;
        return size;
    }
    // FSK family
    return fskdemod(dest, nsamples, cfg->rflen, cfg->invert, cfg->fchigh, cfg->fclow, &start);
}

// modulation field (5 bits) is consistent with the demod family we used.
static bool mod_matches(uint8_t modtype, uint8_t modread) {
    if (modtype >= MOD_FSK1 && modtype <= MOD_FSK2a)
        return (modread >= MOD_FSK1 && modread <= MOD_FSK2a);
    return (modread == modtype);
}

// Find the config-block (block0) start offset in the demod buffer by validating
// the T55x7 block0 field layout. Mirrors the client's test().
// Returns true and fills *offset (bit index) + *block0.
static bool find_config(const uint8_t *bits, size_t nbits, uint8_t modtype, uint8_t *offset, uint32_t *block0) {
    if (nbits < 64) return false;
    for (uint8_t idx = 28; idx < 64; idx++) {
        if ((size_t)(idx + 32) > nbits) break;

        // first 28 bits must not be all zero
        if (packbits(bits, idx, 28) == 0) continue;

        size_t si = idx;
        si += 4;                                 // master key nibble
        uint8_t resv = packbits(bits, si, 4);    // reserved nibble - must be 0
        si += 4;
        if (resv != 0) continue;

        uint8_t bitRate = packbits(bits, si, 6);
        si += 6;
        uint8_t extend = packbits(bits, si, 1);
        si += 1;
        uint8_t modread = packbits(bits, si, 5);

        if (extend) continue;                    // only non-extended handled
        if (bitRate > 7) continue;
        if (!mod_matches(modtype, modread)) continue;

        *offset = idx;
        *block0 = packbits(bits, idx, 32);
        return true;
    }
    return false;
}

// Capture one data block from the source and extract it at the locked offset.
static bool read_block(const t55_cfg_t *cfg, uint8_t block, uint32_t *out) {
    // page 0, no pwd, not brute, default downlink, no LED control here
    T55xxReadBlock(0, false, false, block, 0, 0, false);

    uint8_t *dest = BigBuf_get_addr();
    size_t nsamples = MIN(12000, BigBuf_max_traceLen());
    size_t nbits = demod_current(cfg, dest, nsamples);
    if (nbits < (size_t)(cfg->offset + 32)) return false;
    *out = packbits(dest, cfg->offset, 32);
    return true;
}

#if T55COPY_DEBUG
// Dump the first 64 offset-aligned 32-bit windows of the current demod buffer,
// so we can see what actually came back (like `lf t55xx special`).
static void dump_demod(const uint8_t *bits, size_t nbits) {
    size_t lim = (nbits > 64) ? 64 : (nbits >= 32 ? nbits - 32 : 0);
    for (size_t o = 0; o < lim; o++)
        Dbprintf("      off %02u = %08x", (unsigned)o, packbits(bits, o, 32));
}
#endif

// Try to detect the source modulation and lock the block offset.
static bool detect_config(t55_cfg_t *cfg, uint32_t *block0) {
    static const t55_cfg_t candidates[] = {
        { MOD_FSK2a, 50, 1, 10, 8, 0 },   // HID / AWID / most FSK prox
        { MOD_FSK2,  50, 0, 10, 8, 0 },
        { MOD_FSK1a, 50, 1, 8,  5, 0 },
        { MOD_FSK1,  50, 0, 8,  5, 0 },
        { MOD_ASK,   0,  0, 0,  0, 0 },   // clk auto-detected by askdemod
    };

    for (uint8_t c = 0; c < ARRAYLEN(candidates); c++) {
        WDT_HIT();
        t55_cfg_t cand = candidates[c];

        // fresh capture for every attempt (demod destroys the sample buffer)
        T55xxReadBlock(0, false, false, 0, 0, 0, false);
        uint8_t *dest = BigBuf_get_addr();
        size_t nsamples = MIN(12000, BigBuf_max_traceLen());
        size_t nbits = demod_current(&cand, dest, nsamples);

#if T55COPY_DEBUG
        Dbprintf("[dbg] cand mod=%02x rf=%u inv=%u -> %u demod bits",
                 cand.modtype, cand.rflen, cand.invert, (unsigned)nbits);
#endif
        if (nbits == 0) continue;

        uint8_t off = 0;
        uint32_t b0 = 0;
        if (!find_config(dest, nbits, cand.modtype, &off, &b0)) {
#if T55COPY_DEBUG
            dump_demod(dest, nbits);
#endif
            continue;
        }

        cand.offset = off;

        // For ASK the true clock lives in block0; recover it so data blocks
        // read with the same clock. bitrate index -> RF clock.
        if (cand.modtype == MOD_ASK) {
            static const uint8_t rates[8] = {8, 16, 32, 40, 50, 64, 100, 128};
            uint8_t br = (b0 >> (32 - 14)) & 0x07;
            cand.rflen = rates[br];
        }

        *cfg = cand;
        *block0 = b0;
        return true;
    }
    return false;
}

// Write one page-0 block, no password, default downlink.
static void write_block(uint8_t block, uint32_t data) {
    t55xx_write_block_t cmd;
    cmd.data    = data;
    cmd.pwd     = 0;
    cmd.blockno = block;
    cmd.flags   = 0;    // page 0, no pwd, default downlink, not test/reset
    T55xxWriteBlock((uint8_t *)&cmd, false);
}

void RunMod(void) {
    StandAloneMode();
    FpgaDownloadAndGo(FPGA_BITSTREAM_LF);
    Dbprintf(">>  LF T55xx raw block copy started  <<");

    uint32_t blocks[T55_MAX_BLOCKS];
    uint8_t  nblocks = 0;   // number of blocks captured (0..maxblock inclusive)

#define STATE_READ  0
#define STATE_WRITE 1
    uint8_t state = STATE_READ;

    for (;;) {

        WDT_HIT();

        // client reconnected -> hand the shell back
        if (data_available()) break;

        if (BUTTON_HELD(280) != BUTTON_HOLD)
            continue;

        if (state == STATE_READ) {

            LED_A_ON();
            LED_D_OFF();
            WAIT_BUTTON_RELEASED();
            DbpString("[=] reading source T55xx...");

            t55_cfg_t cfg;
            uint32_t b0 = 0;
            if (!detect_config(&cfg, &b0)) {
                DbpString("[!] could not detect/read source (unsupported or no card)");
                SpinErr(LED_B, 100, 12);
                LED_A_OFF();
                continue;
            }

            blocks[0] = b0;
            uint8_t maxblock = (b0 >> 5) & 0x07;      // X / maxblock field
            if (maxblock == 0 || maxblock >= T55_MAX_BLOCKS)
                maxblock = T55_MAX_BLOCKS - 1;

            Dbprintf("[+] config blk0 = %08x  (mod=%02x rf=%u maxblk=%u)",
                     b0, cfg.modtype, cfg.rflen, maxblock);

            bool ok = true;
            for (uint8_t b = 1; b <= maxblock; b++) {
                if (!read_block(&cfg, b, &blocks[b])) {
                    Dbprintf("[!] block %u read failed", b);
                    ok = false;
                    break;
                }
                Dbprintf("    blk %u = %08x", b, blocks[b]);
                WDT_HIT();
            }

            if (!ok) {
                SpinErr(LED_B, 100, 12);
                LED_A_OFF();
                continue;
            }

            nblocks = maxblock + 1;
            Dbprintf("[+] source captured (%u blocks). Present target, hold button to write.", nblocks);
            SpinErr(LED_A, 250, 3);
            LED_A_OFF();
            state = STATE_WRITE;
            continue;

        } else { // STATE_WRITE

            LED_D_ON();
            LED_A_OFF();
            WAIT_BUTTON_RELEASED();

            if (nblocks == 0) {           // nothing captured yet
                SpinErr(LED_B, 100, 6);
                LED_D_OFF();
                state = STATE_READ;
                continue;
            }

            Dbprintf("[=] writing %u blocks to target...", nblocks);

            // data blocks first, config (block0) last
            for (uint8_t b = 1; b < nblocks; b++) {
                write_block(b, blocks[b]);
                Dbprintf("    wrote blk %u = %08x", b, blocks[b]);
                WDT_HIT();
            }
            write_block(0, blocks[0]);
            Dbprintf("    wrote blk 0 = %08x", blocks[0]);

            DbpString("[+] clone written");
            SpinErr(LED_D, 250, 3);
            LED_D_OFF();
            state = STATE_READ;
            continue;
        }
    }

    SpinErr((LED_A | LED_B | LED_C | LED_D), 250, 5);
    DbpString("[=] LF T55xx copy exited, shell is yours");
    LEDsoff();
}
