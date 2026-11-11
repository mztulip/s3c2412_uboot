// SPDX-License-Identifier: GPL-2.0+
/*
 * S3C2412 CPU reset implementation
 * (C) 2026 S3C2412 support
 */

#include <config.h>
#include <asm/io.h>
#include <asm/arch/s3c2412.h>

#define CLKPWR(off)	((void __iomem *)(S3C2412_CLKPWR_BASE + (off)))
#define GPIO(off)	((void __iomem *)(S3C2412_GPIO_BASE + (off)))

void __noreturn freebird_reboot(void);

/* Plain SoC reset: GPIOs (incl. the power hold pin) are cleared, see freebird_reboot() */
void __noreturn freebird_hw_reset(void)
{
	/*
	 * A software reset keeps GSTATUS2/3. The FreeBird vendor bootloader
	 * takes 0x12345678 there as "resume from SLEEP" and hands over to
	 * the WinCE OEMPowerOff loop, which goes straight back to sleep when
	 * the power key is not held. Clear the magic so every reset is a
	 * cold boot.
	 */
	writel(0, GPIO(GSTATUS2_OFFSET));
	writel(0, GPIO(GSTATUS3_OFFSET));

	/*
	 * S3C2412X01 errata "Watch-Dog/Software Reset Problem" (user's
	 * manual 17-5): the reset logic switches SYSCLK from FOUT (MPLL) to
	 * EXTCLK, and the switch can glitch the clock dividers so the chip
	 * hangs instead of restarting. Workaround: select EXTCLK as the
	 * system clock (CLKSRC.SELMPLL = 0) before issuing the reset. On the
	 * board this hang looked like the device switching itself off.
	 */
	writel(0, CLKPWR(CLKSRC_OFFSET));

	/* Trigger S3C2412 software reset */
	writel(S3C2412_SWRST_VAL, CLKPWR(SWRSTCON_OFFSET));

	/*
	 * Fallback: watchdog reset at once (WTCNT = 1, reset output on,
	 * PCLK/16, prescaler 0, timer enabled).
	 */
	writel(1, (void __iomem *)(S3C2412_WDT_BASE + 0x04));	/* WTDAT */
	writel(1, (void __iomem *)(S3C2412_WDT_BASE + 0x08));	/* WTCNT */
	writel(0x0021, (void __iomem *)S3C2412_WDT_BASE);	/* WTCON */

	while (1)
		;
}

void reset_cpu(ulong addr)
{
	/* The SoC reset would drop the power hold pin (GPG11); reboot through SLEEP + RTC alarm */
	freebird_reboot();
}
