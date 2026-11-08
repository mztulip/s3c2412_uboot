/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * S3C2412 Lowlevel Init (NAND Steppingstone bootstrap & DRAM setup)
 * (C) 2026 S3C2412 support
 */

#include <config.h>
#include <linux/linkage.h>
#include <asm/arch/s3c2412.h>

#define UBOOT_COPY_PAGES	256	/* 256 pages * 2048 bytes = 512 KiB */

.globl lowlevel_init
lowlevel_init:
	/* Check if we are running in Steppingstone (SRAM) or already in SDRAM */
	mov	r0, pc
	cmp	r0, #0x10000
	bhi	lowlevel_init_done	/* If PC > 0x10000, skip Steppingstone init */

	/* 1. Disable Watchdog */
	ldr	r0, =S3C2412_WDT_BASE
	mov	r1, #0
	str	r1, [r0]

	/* 2. Mask all interrupts */
	ldr	r0, =S3C2412_INTC_BASE
	mvn	r1, #0
	str	r1, [r0, #INTMSK_OFFSET]
	ldr	r1, =0x3FFFF
	str	r1, [r0, #INTSUBMSK_OFFSET]

	/* 3. Configure Clocks (Fin = 12 MHz) */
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

	/* 4. Configure EBI (External Bus Interface) for SDRAM and NAND */
	ldr	r0, =S3C2412_EBI_BASE
	ldr	r1, [r0, #EBI_BANKCFG_OFFSET]
	orr	r1, r1, #0xCC		/* Enable SDRAM bus & NAND bus */
	str	r1, [r0, #EBI_BANKCFG_OFFSET]

	/* 5. Configure SDRAM Controller (S3C2412 64 MiB configuration) */
	ldr	r0, =S3C2412_MEMCTL_BASE
	ldr	r1, =0x00048900
	str	r1, [r0, #BANKCFG_OFFSET]
	ldr	r1, =0x44000050
	str	r1, [r0, #BANKCON1_OFFSET]
	ldr	r1, =0x0058003A
	str	r1, [r0, #BANKCON2_OFFSET]
	ldr	r1, =0x80000030
	str	r1, [r0, #BANKCON3_OFFSET]

	/* Enable SDRAM Controller & Refresh */
	ldr	r1, [r0, #BANKCFG_OFFSET]
	bic	r1, r1, #0x3
	orr	r1, r1, #0x1
	str	r1, [r0, #BANKCFG_OFFSET]
	mov	r1, #0xFF
	str	r1, [r0, #REFRESH_OFFSET]

	/* 6. Setup Early UART0 (115200 8N1) for debug output */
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
	mov	r1, #35				/* UBRDIV for 66.5 MHz PCLK @ 115200 */
	str	r1, [r0, #UBRDIV_OFFSET]
	ldr	r1, =0x0888
	str	r1, [r0, #UDIVSLOT_OFFSET]

	/* Print 'U' on UART0 */
	mov	r1, #'U'
	str	r1, [r0, #UTXH_OFFSET]

	/* 7. Setup NAND Flash Controller & Copy U-Boot to SDRAM */
	ldr	r0, =S3C2412_NAND_BASE
	ldr	r1, =0x00002420			/* TACLS=2, TWRPH0=4, TWRPH1=2 */
	str	r1, [r0, #NFCONF_OFFSET]
	ldr	r1, =0x00000003			/* Enable NAND controller, nFCE=1 */
	str	r1, [r0, #NFCONT_OFFSET]

	/* Destination address in SDRAM: CONFIG_TEXT_BASE */
	ldr	r5, =CONFIG_TEXT_BASE
	mov	r6, #0				/* Page index (starting from page 0) */
	ldr	r7, =UBOOT_COPY_PAGES		/* Total pages to copy */

nand_page_loop:
	/* Assert nFCE (bit 1 = 0) */
	ldr	r1, [r0, #NFCONT_OFFSET]
	bic	r1, r1, #2
	str	r1, [r0, #NFCONT_OFFSET]

	/* Command: READ0 (0x00) */
	mov	r1, #0x00
	strb	r1, [r0, #NFCMMD_OFFSET]

	/* 5-cycle address for 2KB page NAND */
	mov	r1, #0x00			/* Col low */
	strb	r1, [r0, #NFADDR_OFFSET]
	strb	r1, [r0, #NFADDR_OFFSET]	/* Col high */

	and	r1, r6, #0xFF			/* Row byte 0 */
	strb	r1, [r0, #NFADDR_OFFSET]
	lsr	r1, r6, #8			/* Row byte 1 */
	and	r1, r1, #0xFF
	strb	r1, [r0, #NFADDR_OFFSET]
	lsr	r1, r6, #16			/* Row byte 2 */
	and	r1, r1, #0xFF
	strb	r1, [r0, #NFADDR_OFFSET]

	/* Command: READSTART (0x30) */
	mov	r1, #0x30
	strb	r1, [r0, #NFCMMD_OFFSET]

	/* Wait until ready (NFSTAT bit 0 == 1) */
wait_rnb:
	ldr	r1, [r0, #NFSTAT_OFFSET]
	tst	r1, #1
	beq	wait_rnb

	/* Read 2048 bytes (512 words of 32 bits) */
	mov	r8, #512
read_words:
	ldr	r1, [r0, #NFDATA_OFFSET]
	str	r1, [r5], #4
	subs	r8, r8, #1
	bne	read_words

	/* Deassert nFCE (bit 1 = 1) */
	ldr	r1, [r0, #NFCONT_OFFSET]
	orr	r1, r1, #2
	str	r1, [r0, #NFCONT_OFFSET]

	/* Next page */
	add	r6, r6, #1
	cmp	r6, r7
	blo	nand_page_loop

	/* Print 'B' (Boot) on UART0 */
	ldr	r0, =S3C2412_UART0_BASE
	mov	r1, #'B'
	str	r1, [r0, #UTXH_OFFSET]

	/* Jump to relocated image in SDRAM! */
	ldr	pc, =CONFIG_TEXT_BASE

lowlevel_init_done:
	mov	pc, lr
