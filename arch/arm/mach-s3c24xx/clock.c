// SPDX-License-Identifier: GPL-2.0+
/*
 * S3C2412 clock calculation
 * (C) 2026 S3C2412 support
 */

#include <config.h>
#include <stdio.h>
#include <asm/io.h>
#include <asm/arch/s3c2412.h>
#include <asm/arch/clk.h>

#ifndef CONFIG_SYS_CLK_FREQ
#define CONFIG_SYS_CLK_FREQ	12000000
#endif

#define MPLL	0
#define UPLL	1

static ulong get_PLLCLK(int pllreg)
{
	ulong r, m, p, s;
	void __iomem *clk_base = (void __iomem *)S3C2412_CLKPWR_BASE;

	if (pllreg == MPLL)
		r = readl(clk_base + MPLLCON_OFFSET);
	else
		r = readl(clk_base + UPLLCON_OFFSET);

	m = ((r >> 12) & 0xff) + 8;
	p = ((r >> 4) & 0x3f) + 2;
	s = r & 0x3;

	return (2 * m * (CONFIG_SYS_CLK_FREQ / (p << s)));
}

ulong get_FCLK(void)
{
	return get_PLLCLK(MPLL);
}

ulong get_ARMCLK(void)
{
	return get_FCLK();
}

ulong get_HCLK(void)
{
	void __iomem *clk_base = (void __iomem *)S3C2412_CLKPWR_BASE;
	ulong clkdivn = readl(clk_base + CLKDIVN_OFFSET);
	ulong hdiv = (clkdivn & 0x3) + 1;

	return get_FCLK() / hdiv;
}

ulong get_PCLK(void)
{
	void __iomem *clk_base = (void __iomem *)S3C2412_CLKPWR_BASE;
	ulong clkdivn = readl(clk_base + CLKDIVN_OFFSET);
	ulong pdiv = ((clkdivn >> 2) & 0x1) ? 2 : 1;

	return get_HCLK() / pdiv;
}

ulong get_UCLK(void)
{
	return get_PLLCLK(UPLL);
}

ulong get_uart_clk(int dev_index)
{
	return get_PCLK();
}

ulong get_pwm_clk(void)
{
	return get_PCLK();
}

int print_cpuinfo(void)
{
	void __iomem *clk_base = (void __iomem *)S3C2412_CLKPWR_BASE;

	/* If CLKDIVN is not configured (e.g. direct RAM load in emulator), set 1:2:4 */
	if (!readl(clk_base + CLKDIVN_OFFSET))
		writel(0x00000065, clk_base + CLKDIVN_OFFSET);

	printf("CPU:   Samsung S3C2412 @ %ld MHz\n", get_ARMCLK() / 1000000);
	printf("       FCLK: %ld MHz, HCLK: %ld MHz, PCLK: %ld MHz\n",
	       get_FCLK() / 1000000, get_HCLK() / 1000000, get_PCLK() / 1000000);
	return 0;
}
