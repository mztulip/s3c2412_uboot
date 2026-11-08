/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * S3C2412 Standalone SPL (Steppingstone 1st stage bootloader)
 * (C) 2026 S3C2412 support
 *
 * Runs entirely within the 4KB internal Steppingstone SRAM at 0x00000000.
 * Performs low-level hardware initialization (clocks, SDRAM, UART),
 * scans NAND flash starting from Block 1, skipping bad blocks,
 * copies U-Boot into SDRAM at 0x30000000 and jumps to it.
 */

#include <config.h>
#include <linux/linkage.h>
#include <asm/arch/s3c2412.h>

#define UBOOT_RAM_BASE		0x30000000
#define UBOOT_TOTAL_PAGES	256	/* 256 pages * 2048 bytes = 512 KiB */
#define PAGES_PER_BLOCK		128

.text
.globl _start
_start:
	b	reset
	b	undefined_instruction
	b	software_interrupt
	b	prefetch_abort
	b	data_abort
	b	not_used
	b	irq
	b	fiq

undefined_instruction:
software_interrupt:
prefetch_abort:
data_abort:
not_used:
irq:
fiq:
	b	.

reset:
	/* 1. Set supervisor mode, mask IRQ and FIQ */
	msr	cpsr_c, #0xd3

	/* 2. Disable Watchdog timer */
	ldr	r0, =S3C2412_WDT_BASE
	mov	r1, #0
	str	r1, [r0]

	/* 3. Mask all interrupts */
	ldr	r0, =S3C2412_INTC_BASE
	mvn	r1, #0
	str	r1, [r0, #INTMSK_OFFSET]
	ldr	r1, =0x3FFFF
	str	r1, [r0, #INTSUBMSK_OFFSET]

	/* 4. Configure Clocks (Fin = 12 MHz) */
	ldr	r0, =S3C2412_CLKPWR_BASE
	ldr	r1, =0x0FFF0FFF
	str	r1, [r0, #LOCKTIME_OFFSET]

	/* CLKDIVN: HDIVN=1, PDIVN=1 -> 1:2:4 (ARM 266 MHz, HCLK 133 MHz, PCLK 66.5 MHz) */
	ldr	r1, =0x00000065
	str	r1, [r0, #CLKDIVN_OFFSET]

	/* MPLL: MDIV=125, PDIV=4, SDIV=1 -> 266 MHz */
	ldr	r1, =0x0007D041
	str	r1, [r0, #MPLLCON_OFFSET]

	/* UPLL: MDIV=64, PDIV=7, SDIV=0 -> 48 MHz */
	ldr	r1, =0x00040070
	str	r1, [r0, #UPLLCON_OFFSET]

	/* Enable PLL clock sources */
	ldr	r1, [r0, #CLKSRC_OFFSET]
	orr	r1, r1, #0x30
	str	r1, [r0, #CLKSRC_OFFSET]

	/* Wait loop for PLL lock */
	mov	r1, #0x3000
1:	subs	r1, r1, #1
	bne	1b

	/* 5. Configure EBI (External Bus Interface) */
	ldr	r0, =S3C2412_EBI_BASE
	ldr	r1, [r0]
	orr	r1, r1, #0xCC		/* Enable SDRAM bus & NAND bus */
	str	r1, [r0]

	/* 6. Configure SDRAM Controller (from hardware-verified timings) */
	ldr	r0, =S3C2412_MEMCTL_BASE
	ldr	r1, =0x00048900
	str	r1, [r0, #BANKCFG_OFFSET]
	ldr	r1, =0x44000050
	str	r1, [r0, #BANKCON1_OFFSET]
	ldr	r1, =0x0058003A
	str	r1, [r0, #BANKCON2_OFFSET]
	ldr	r1, =0x80000030
	str	r1, [r0, #BANKCON3_OFFSET]
	ldr	r1, =0x0000040D
	str	r1, [r0, #REFRESH_OFFSET]

	/* Enable SDRAM Controller */
	ldr	r1, [r0, #BANKCFG_OFFSET]
	bic	r1, r1, #0x3
	orr	r1, r1, #0x1
	str	r1, [r0, #BANKCFG_OFFSET]

	/* 7. Setup early stack in Steppingstone SRAM (top of 4KB SRAM) */
	ldr	sp, =0x40000FE0

	/* 8. Setup Early UART0 (115200 8N1 @ 66.5 MHz PCLK) */
	ldr	r0, =S3C2412_GPIO_BASE
	ldr	r1, =0x0000AAAA
	str	r1, [r0, #GPHCON_OFFSET]	/* GPH[0..7] = UART */

	ldr	r0, =S3C2412_UART0_BASE
	mov	r1, #0
	str	r1, [r0, #UFCON_OFFSET]
	str	r1, [r0, #UMCON_OFFSET]
	mov	r1, #0x3			/* 8N1 */
	str	r1, [r0, #ULCON_OFFSET]
	ldr	r1, =0x245			/* TX/RX Polling */
	str	r1, [r0, #UCON_OFFSET]
	mov	r1, #35				/* UBRDIV for 66.5 MHz PCLK */
	str	r1, [r0, #UBRDIV_OFFSET]
	ldr	r1, =0x0888
	str	r1, [r0, #UDIVSLOT_OFFSET]

	/* Print early banner */
	ldr	r0, =str_banner
	bl	uart_puts

	/* 9. Setup NAND Controller */
	ldr	r7, =S3C2412_NAND_BASE
	ldr	r1, =0x00002420		/* TACLS=2, TWRPH0=4, TWRPH1=2 */
	str	r1, [r7, #NFCONF_OFFSET]
	ldr	r1, =0x00000003		/* Enable controller, nFCE=1 */
	str	r1, [r7, #NFCONT_OFFSET]

	/* 10. Scan blocks and load U-Boot into SDRAM */
	ldr	r4, =UBOOT_RAM_BASE	/* Destination RAM pointer */
	mov	r5, #1			/* Start from Block 1 (Block 0 is SPL) */
	mov	r6, #0			/* Pages successfully copied */

block_loop:
	/* Check if block r5 is marked bad */
	mov	r0, r5
	bl	is_block_bad
	cmp	r0, #0
	beq	block_is_good

	/* Block is bad: print warning and skip to next block */
	ldr	r0, =str_bad_block
	bl	uart_puts
	b	next_block

block_is_good:
	/* Copy 128 pages of this block */
	mov	r8, #0			/* Page offset in block (0..127) */

page_loop:
	/* Calculate physical page index: (r5 * 128) + r8 */
	lsl	r9, r5, #7
	add	r9, r9, r8

	/* Assert nFCE (NFCONT bit 1 = 0) */
	ldr	r1, [r7, #NFCONT_OFFSET]
	bic	r1, r1, #2
	str	r1, [r7, #NFCONT_OFFSET]

	/* Command: READ0 (0x00) */
	mov	r1, #0x00
	strb	r1, [r7, #NFCMMD_OFFSET]

	/* 5-cycle address for 2KB page NAND */
	mov	r1, #0x00		/* Col low: 0 */
	strb	r1, [r7, #NFADDR_OFFSET]
	strb	r1, [r7, #NFADDR_OFFSET]	/* Col high: 0 */

	and	r1, r9, #0xFF		/* Row byte 0 */
	strb	r1, [r7, #NFADDR_OFFSET]
	lsr	r1, r9, #8
	and	r1, r1, #0xFF		/* Row byte 1 */
	strb	r1, [r7, #NFADDR_OFFSET]
	lsr	r1, r9, #16
	and	r1, r1, #0xFF		/* Row byte 2 */
	strb	r1, [r7, #NFADDR_OFFSET]

	/* Command: READSTART (0x30) */
	mov	r1, #0x30
	strb	r1, [r7, #NFCMMD_OFFSET]

	/* Wait until ready (NFSTAT bit 0 == 1) */
wait_page_rnb:
	ldr	r1, [r7, #NFSTAT_OFFSET]
	tst	r1, #1
	beq	wait_page_rnb

	/* Read 2048 bytes (512 32-bit words) from NFDATA into SDRAM */
	mov	r2, #512
read_words:
	ldr	r1, [r7, #NFDATA_OFFSET]
	str	r1, [r4], #4
	subs	r2, r2, #1
	bne	read_words

	/* Deassert nFCE (NFCONT bit 1 = 1) */
	ldr	r1, [r7, #NFCONT_OFFSET]
	orr	r1, r1, #2
	str	r1, [r7, #NFCONT_OFFSET]

	/* Count page */
	add	r6, r6, #1
	cmp	r6, #UBOOT_TOTAL_PAGES
	bge	load_finished

	add	r8, r8, #1
	cmp	r8, #PAGES_PER_BLOCK
	blo	page_loop

next_block:
	add	r5, r5, #1
	cmp	r5, #64			/* Search limit: first 64 blocks (16MB) */
	blo	block_loop

load_finished:
	/* Print boot banner */
	ldr	r0, =str_boot
	bl	uart_puts

	/* 11. Jump to relocated U-Boot in SDRAM! */
	ldr	pc, =UBOOT_RAM_BASE

/*
 * Helper: Check if block r0 is bad
 * Returns: r0 = 0 (good), r0 = 1 (bad)
 */
is_block_bad:
	push	{r1, r2, lr}
	/* Page 0 of this block: (r0 << 7) */
	lsl	r2, r0, #7

	/* Assert nFCE */
	ldr	r1, [r7, #NFCONT_OFFSET]
	bic	r1, r1, #2
	str	r1, [r7, #NFCONT_OFFSET]

	/* Command: READ0 (0x00) */
	mov	r1, #0x00
	strb	r1, [r7, #NFCMMD_OFFSET]

	/* Column 2048 (0x0800): 1st byte of spare area */
	mov	r1, #0x00		/* Col low: 0x00 */
	strb	r1, [r7, #NFADDR_OFFSET]
	mov	r1, #0x08		/* Col high: 0x08 */
	strb	r1, [r7, #NFADDR_OFFSET]

	/* Row address */
	and	r1, r2, #0xFF
	strb	r1, [r7, #NFADDR_OFFSET]
	lsr	r1, r2, #8
	and	r1, r1, #0xFF
	strb	r1, [r7, #NFADDR_OFFSET]
	lsr	r1, r2, #16
	and	r1, r1, #0xFF
	strb	r1, [r7, #NFADDR_OFFSET]

	/* Command: READSTART (0x30) */
	mov	r1, #0x30
	strb	r1, [r7, #NFCMMD_OFFSET]

	/* Wait RnB */
1:	ldr	r1, [r7, #NFSTAT_OFFSET]
	tst	r1, #1
	beq	1b

	/* Read spare byte 0 */
	ldrb	r0, [r7, #NFDATA_OFFSET]

	/* Deassert nFCE */
	ldr	r1, [r7, #NFCONT_OFFSET]
	orr	r1, r1, #2
	str	r1, [r7, #NFCONT_OFFSET]

	/* If byte == 0xFF -> block is good (r0 = 0), else bad (r0 = 1) */
	cmp	r0, #0xFF
	moveq	r0, #0
	movne	r0, #1

	pop	{r1, r2, pc}

/* Helper: Send string at r0 to UART0 */
uart_puts:
	ldr	r2, =S3C2412_UART0_BASE
1:
	ldrb	r1, [r0], #1
	cmp	r1, #0
	bxeq	lr
2:
	ldr	r3, [r2, #UTRSTAT_OFFSET]
	tst	r3, #2			/* TX buffer empty? */
	beq	2b
	strb	r1, [r2, #UTXH_OFFSET]
	b	1b

str_banner:
	.asciz	"\r\n\r\nS3C2412 SPL (Steppingstone)\r\nLoading U-Boot from NAND to 0x30000000...\r\n"
str_bad_block:
	.asciz	"[SPL] Skipping bad block\r\n"
str_boot:
	.asciz	"Booting U-Boot...\r\n\r\n"
	.align	4
