/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * S3C2412 SPL Linker Script
 * Fits strictly in the 4KB internal SRAM at 0x00000000.
 */

OUTPUT_FORMAT("elf32-littlearm", "elf32-littlearm", "elf32-littlearm")
OUTPUT_ARCH(arm)
ENTRY(_start)

MEMORY {
	sram : ORIGIN = 0x00000000, LENGTH = 4K
}

SECTIONS {
	.text : {
		*(.text*)
		*(.rodata*)
		*(.data*)
		. = ALIGN(4);
	} > sram

	.bss : {
		. = ALIGN(4);
		*(.bss*)
		. = ALIGN(4);
	} > sram
}
