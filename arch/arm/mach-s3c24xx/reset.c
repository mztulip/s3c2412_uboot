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
	/*
	 * A software reset keeps GSTATUS2/3. The FreeBird vendor bootloader
	 * takes 0x12345678 there as "resume from SLEEP" and hands over to
	 * the WinCE OEMPowerOff loop, which goes straight back to sleep when
	 * the power key is not held - the device looks switched off.
	 * Clear the magic so every reset is a cold boot.
	 */
	writel(0, (void __iomem *)(S3C2412_GPIO_BASE + GSTATUS2_OFFSET));
	writel(0, (void __iomem *)(S3C2412_GPIO_BASE + GSTATUS3_OFFSET));

	/* Trigger S3C2412 software reset */
	writel(S3C2412_SWRST_VAL, (void __iomem *)(S3C2412_CLKPWR_BASE + SWRSTCON_OFFSET));

	/* Fallback: Watchdog reset with timeout = 0 */
	writel(0x0080, (void __iomem *)S3C2412_WDT_BASE);

	while (1)
		;
}
