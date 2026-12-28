/* SPDX-License-Identifier: MIT */
/* Licence text: LICENSE-MIT */
/* Copyright (c) 2026 unstablerobotgf */
/* Portions Copyright (c) 2026 Luigi C. (BirriaSDR) */
/* mt7921probe's test program for the WF MCU (NDS32) of an MT7921 / MT7922, after waybeam-sdr's
 * mediatek/firmware/sdr_fw.S. The boot ROM starts it in place of the vendor's firmware. It never
 * touches the radio: it answers in a mailbox in SYSRAM, adds up what the host loads into data RAM,
 * and sends numbered blocks to the host's event ring.
 *
 * Commands, in MB_CMD; MB_DONE counts up when one is over, MB_STATE says how it ended (1: well):
 *   1 SUM     MB_ARG words of DATA: sum = rotl(sum, 1) + word, to MB_RESULT
 *   2 STREAM  MB_ARG blocks of 8 KiB (0: until MB_STOP): word 0 the number, the last its
 *             complement, between them each word its place. Blocks sent: MB_SENT.
 *             MB_ROOM: how many blocks the host has had room for since the start, those it
 *             has taken and those its ring still holds. The program sends no more than that,
 *             so its DMA never stands before a full ring. The host raises it as it goes.
 *             It clears MB_STOP at its end, and gives up if no block may leave or none does
 *             for some seconds
 * Build: build_program.py. */
.equ MAILBOX, 0x00407c00      /* SYSRAM */
.equ MAGIC, 0x454e4f44
.equ RESPONSE_XOR, 0xb1771a5d
.equ DMA_TX0, 0x54000300      /* MCU DMA0, ring 0: +0 base, +4 count, +8 CPU index, +12 DMA index */
.equ DMA_INT_MASK, -0xfc
.equ DMA_GLO_CFG, -0xf8       /* 0 TX on, 1 TX busy, 2 RX on, 3 RX busy */
.equ DMA_RST_IDX, -0xf4
.equ DRING, 0x02042000        /* data RAM: four descriptors, */
.equ DHDR, 0x02042100         /* a 64-byte event header for each, */
.equ DATA, 0x02044000         /* and a block for each */

.equ MB_MAGIC, 0x00
.equ MB_NONCE, 0x04
.equ MB_RESPONSE, 0x08
.equ MB_CMD, 0x0c
.equ MB_ARG, 0x10
.equ MB_DONE, 0x14
.equ MB_STATE, 0x18           /* 4: no block left, or no room for one; 6: the DMA engine was busy */
.equ MB_RESULT, 0x1c
.equ MB_STOP, 0x20
.equ MB_SENT, 0x24
.equ MB_ROOM, 0x28

    .section .text.entry,"ax"
    .global _start
    .macro load32 reg,value
    sethi \reg, (\value >> 12)
    ori \reg, \reg, (\value & 0xfff)
    .endm

_start:
    load32 $fp, MAILBOX
    lwi $r0, [$fp + MB_NONCE]
    load32 $r1, RESPONSE_XOR
    xor $r0, $r0, $r1
    swi $r0, [$fp + MB_RESPONSE]
    dsb
    load32 $r0, MAGIC
    swi $r0, [$fp + MB_MAGIC]
    dsb
wait_cmd:
    lwi $r0, [$fp + MB_CMD]
    beqz $r0, wait_cmd
    movi $r1, 0
    swi $r1, [$fp + MB_CMD]
    movi $r1, 1
    beq $r0, $r1, sum
    movi $r1, 2
    beq $r0, $r1, stream
    j wait_cmd

    /* r0: how it ended */
over:
    swi $r0, [$fp + MB_STATE]
    dsb
    lwi $r0, [$fp + MB_DONE]
    addi $r0, $r0, 1
    swi $r0, [$fp + MB_DONE]
    dsb
    j wait_cmd

sum:
    load32 $r1, DATA
    lwi $r2, [$fp + MB_ARG]
    movi $r3, 0
    beqz $r2, 2f
1:
    lwi.bi $r0, [$r1], 4
    rotri $r3, $r3, 31
    add $r3, $r3, $r0
    addi $r2, $r2, -1
    bnez $r2, 1b
2:
    swi $r3, [$fp + MB_RESULT]
    movi $r0, 1
    j over

stream:
    load32 $r6, DMA_TX0
    load32 $r9, DRING
    movi $r4, 0               /* the block's number */
    movi $r5, 0               /* its descriptor */
    swi $r4, [$fp + MB_SENT]
    lwi $r0, [$r6 + DMA_GLO_CFG]
    andi $r1, $r0, 10
    movi $r2, 6
    bnez $r1, stream_over
    bclr $r0, $r0, 0
    bclr $r0, $r0, 30
    swi $r0, [$r6 + DMA_GLO_CFG]
    swi $r4, [$r6 + DMA_INT_MASK]
    addi $r1, $r9, 0          /* descriptors, and what lies up to the headers' end */
    movi $r2, 128
1:
    swi.bi $r4, [$r1], 4
    addi $r2, $r2, -1
    bnez $r2, 1b
    /* What the host's event path accepts: RXD word 0 (length, type), 6 (length), the event ids. */
    addi $r1, $r9, (DHDR - DRING)
    movi $r2, 4
2:
    load32 $r0, 0x3800202c
    swi $r0, [$r1 + 0]
    load32 $r0, 0x38002014
    swi $r0, [$r1 + 24]
    movi $r0, 0xed
    swi $r0, [$r1 + 28]
    movi $r0, 0xf5
    swi $r0, [$r1 + 32]
    lwi $r0, [$fp + MB_NONCE]
    swi $r0, [$r1 + 40]
    addi $r1, $r1, 64
    addi $r2, $r2, -1
    bnez $r2, 2b
    load32 $r1, DATA
    movi $r2, 0
    movi $r3, 8192            /* words in the four blocks */
3:
    andi $r0, $r2, 0x7ff
    swi.bi $r0, [$r1], 4
    addi $r2, $r2, 1
    bne $r2, $r3, 3b
    swi $r9, [$r6 + 0]
    movi $r0, 4
    swi $r0, [$r6 + 4]
    movi $r0, 1
    swi $r0, [$r6 + DMA_RST_IDX]
    swi $r4, [$r6 + 8]
    lwi $r0, [$r6 + DMA_GLO_CFG]
    ori $r0, $r0, 1
    swi $r0, [$r6 + DMA_GLO_CFG]
    dsb
block:
    load32 $r2, 100000000
    addi $r1, $r5, 1
    andi $r1, $r1, 3
4:
    lwi $r0, [$fp + MB_STOP]
    bnez $r0, drain
    lwi $r0, [$fp + MB_ARG]
    beqz $r0, 5f
    beq $r0, $r4, drain
5:
    lwi $r0, [$r6 + 12]
    beq $r0, $r1, 9f          /* at most three under way: then this one's memory is free */
    lwi $r0, [$fp + MB_ROOM]
    sub $r0, $r0, $r4
    bgtz $r0, 6f
9:
    addi $r2, $r2, -1
    bnez $r2, 4b
    movi $r2, 4
    j stream_over
6:
    slli $r0, $r5, 13
    load32 $r3, DATA
    add $r3, $r3, $r0
    swi $r4, [$r3 + 0]
    nor $r0, $r4, $r4
    swi $r0, [$r3 + 0x1ffc]
    slli $r0, $r5, 6
    addi $r1, $r9, (DHDR - DRING)
    add $r1, $r1, $r0
    swi $r4, [$r1 + 36]
    slli $r0, $r5, 4
    add $r0, $r9, $r0
    swi $r1, [$r0 + 0]
    swi $r3, [$r0 + 8]
    load32 $r2, ((44 << 16) | (1 << 14) | 0x2004) /* the header, then the block and one word more */
    swi $r2, [$r0 + 4]
    dsb
    addi $r5, $r5, 1
    andi $r5, $r5, 3
    swi $r5, [$r6 + 8]
    addi $r4, $r4, 1
    j block
drain:
    load32 $r2, 100000000
7:
    lwi $r0, [$r6 + 12]
    beq $r0, $r5, 8f
    addi $r2, $r2, -1
    bnez $r2, 7b
    movi $r2, 4
    j stream_over
8:
    movi $r2, 1
stream_over:
    swi $r4, [$fp + MB_SENT]
    movi $r0, 0
    swi $r0, [$fp + MB_STOP]
    addi $r0, $r2, 0
    j over
