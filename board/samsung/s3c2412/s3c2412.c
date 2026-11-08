// SPDX-License-Identifier: GPL-2.0+
/*
 * Samsung S3C2412 board support
 * (C) 2026 S3C2412 support
 */

#include <config.h>
#include <init.h>
#include <fdtdec.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/arch/s3c2412.h>
#include <asm/arch/clk.h>

DECLARE_GLOBAL_DATA_PTR;

int board_init(void)
{
	/* ARM Machine type for Linux booting (SMDK2413 / S3C2412 = 1009) */
	gd->bd->bi_arch_number = 1009;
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
	printf("Board: Samsung S3C2412 (ARM926EJ-S)\n");
	printf("Clocks: FCLK=%ld MHz, HCLK=%ld MHz, PCLK=%ld MHz\n",
	       get_FCLK() / 1000000, get_HCLK() / 1000000, get_PCLK() / 1000000);
	return 0;
}
#endif
