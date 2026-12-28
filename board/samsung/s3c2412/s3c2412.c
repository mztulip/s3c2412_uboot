// SPDX-License-Identifier: GPL-2.0+
/*
 * Samsung S3C2412 board support
 * (C) 2026 S3C2412 support
 */

#include <config.h>
#include <cpu_func.h>
#include <init.h>
#include <fdtdec.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/arch/s3c2412.h>
#include <asm/arch/clk.h>

DECLARE_GLOBAL_DATA_PTR;

/*
 * Debug marker without UART: fill quarter @idx of the framebuffer left
 * running by WinCE/HaRET (same LCDSADDR1/2 decoding as trampoline.S).
 */
static void lcd_debug_band(int idx, u16 color)
{
	u32 sa1 = readl(0x4D000014), sa2 = readl(0x4D000018);
	u32 start = (sa1 & 0x3FFFFFFF) << 1;
	u32 end = (start & ~0x3FFFFF) | ((sa2 & 0x1FFFFF) << 1);
	u32 q, a;

	if (start < 0x30000000 || end <= start)
		return;
	q = (end - start) / 4;
	for (a = start + idx * q; a < start + (idx + 1) * q; a += 2)
		writew(color, a);
	flush_dcache_all();
}

int board_init(void)
{
	u32 gphcon;

	lcd_debug_band(1, 0x07E0);	/* green: U-Boot reached board_init_r */

	/* Ensure UART2 (GPH6=TXD2, GPH7=RXD2) and its PCLK (CLKCON[21]) are enabled */
	setbits_le32((void __iomem *)(S3C2412_CLKPWR_BASE + CLKCON_OFFSET), 1 << 21);
	gphcon = readl((void __iomem *)(S3C2412_GPIO_BASE + GPHCON_OFFSET));
	gphcon = (gphcon & ~(0xf << 12)) | (0xa << 12);
	writel(gphcon, (void __iomem *)(S3C2412_GPIO_BASE + GPHCON_OFFSET));

	/*
	 * ARM machine type for Linux: MACH_TYPE_SMDK2413 = 1022. Linux 6.1 mach-smdk2413.c has three records (S3C2413 887, SMDK2412 1009,
	 * SMDK2413 1022) but only the last one calls s3c2412_init_clocks(): with 1009 the clock tree is never initialised.
	 */
	gd->bd->bi_arch_number = 1022;
	gd->bd->bi_boot_params = 0x30000100;

	return 0;
}

int dram_init(void)
{
	/* 64 MiB SDRAM */
	gd->ram_size = 64 * 1024 * 1024;
	return 0;
}

int dram_init_banksize(void)
{
	gd->dram[0].start = 0x30000000;
	gd->dram[0].size = 64 * 1024 * 1024;
	return 0;
}

#ifdef CONFIG_DISPLAY_BOARDINFO
int checkboard(void)
{
	printf("Board: lark35_s3c2412 (Samsung S3C2412, ARM926EJ-S)\n");
	printf("Clocks: FCLK=%ld MHz, HCLK=%ld MHz, PCLK=%ld MHz\n",
	       get_FCLK() / 1000000, get_HCLK() / 1000000, get_PCLK() / 1000000);
	return 0;
}
#endif
