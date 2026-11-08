// SPDX-License-Identifier: GPL-2.0+
/*
 * S3C2412 CPU reset implementation
 * (C) 2026 S3C2412 support
 */

#include <config.h>
#include <asm/io.h>
#include <asm/arch/s3c2412.h>

void reset_cpu(ulong addr)
{
	/* Trigger S3C2412 software reset */
	writel(S3C2412_SWRST_VAL, (void __iomem *)(S3C2412_CLKPWR_BASE + SWRSTCON_OFFSET));

	/* Fallback: Watchdog reset with timeout = 0 */
	writel(0x0080, (void __iomem *)S3C2412_WDT_BASE);

	while (1)
		;
}
