/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * S3C2412 RAM Boot Trampoline
 * (C) 2026 S3C2412 support
 *
 * Used for safe RAM-only testing with vendor bootloaders (e.g. 2413Boot).
 * Downloaded to RAM buffer at 0x31000000, this tiny routine relocates
 * U-Boot from 0x31000100 to 0x30000000 (overwriting the vendor bootloader in RAM)
 * and jumps to it, without touching NAND Flash.
 */

.text
.globl _start
_start:
	msr	cpsr_c, #0xd3		/* SVC mode, mask IRQ/FIQ */

	/*
	 * Debug marker without UART: paint the first quarter of the framebuffer
	 * left running by WinCE/HaRET red (RGB565). LCDSADDR1/2 at 0x4D000014/18:
	 * start = (LCDSADDR1 & 0x3FFFFFFF) << 1, end = (start & ~0x3FFFFF) | (LCDSADDR2 & 0x1FFFFF) << 1.
	 */
	ldr	r0, =0x4D000014
	ldr	r1, [r0]
	ldr	r2, [r0, #4]
	bic	r1, r1, #0xC0000000
	mov	r1, r1, lsl #1		/* r1 = framebuffer start */
	mov	r3, r1, lsr #22
	mov	r3, r3, lsl #22
	mov	r2, r2, lsl #11		/* keep LCDBASEL[20:0] ... */
	orr	r2, r3, r2, lsr #10	/* ... << 1: r2 = framebuffer end */
	cmp	r1, #0x30000000		/* only paint inside SDRAM */
	blo	paint_done
	cmp	r2, r1
	bls	paint_done
	sub	r3, r2, r1
	add	r3, r1, r3, lsr #2	/* r3 = end of first quarter */
	ldr	r4, =0xF800F800		/* two red pixels */
paint_loop:
	str	r4, [r1], #4
	cmp	r1, r3
	blo	paint_loop
paint_done:

	ldr	r1, =0x31000100		/* Source payload at 0x31000100 */
	ldr	r2, =0x30000000		/* Destination TEXT_BASE in SDRAM */
	ldr	r3, =0x80000		/* Size: 512 KiB */
copy_loop:
	ldr	r4, [r1], #4
	str	r4, [r2], #4
	subs	r3, r3, #4
	bne	copy_loop

	/* Jump to relocated U-Boot at 0x30000000 */
	ldr	pc, =0x30000000
