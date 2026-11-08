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
