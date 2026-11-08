// SPDX-License-Identifier: GPL-2.0+
/*
 * S3C2412 PWM Timer 4 implementation (1 MHz tick)
 * (C) 2026 S3C2412 support
 */

#include <config.h>
#include <init.h>
#include <time.h>
#include <div64.h>
#include <asm/io.h>
#include <asm/arch/s3c2412.h>
#include <asm/arch/clk.h>

#define TIMER_RELOAD_VAL	0xFFFF

static ulong last_dec;
static unsigned long long total_usec;

static inline void __iomem *timer_base(void)
{
	return (void __iomem *)S3C2412_PWM_BASE;
}

int timer_init(void)
{
	void __iomem *base = timer_base();
	ulong pclk = get_PCLK();
	ulong prescaler;

	/*
	 * Desired frequency for Timer 4 is 1 MHz (1 tick = 1 us).
	 * Frequency = PCLK / ((prescaler + 1) * 2)
	 * (prescaler + 1) = PCLK / (2 * 1,000,000)
	 */
	prescaler = (pclk / 2000000);
	if (prescaler > 0)
		prescaler -= 1;
	if (prescaler > 255)
		prescaler = 255;

	/* Set Prescaler 1 (bits 8..15) for Timer 4 */
	clrsetbits_le32(base + TCFG0_OFFSET, 0xFF00, (prescaler & 0xFF) << 8);

	/* Set Divider for Timer 4 to 1/2 (bits 16..19 = 0000) */
	clrbits_le32(base + TCFG1_OFFSET, 0x000F0000);

	/* Set reload value */
	writel(TIMER_RELOAD_VAL, base + TCNTB4_OFFSET);

	/* Manual update to load TCNTB4 into internal down-counter */
	clrsetbits_le32(base + TCON_OFFSET, 0x00700000, 0x00600000);

	/* Start Timer 4 with auto-reload (bit 22=auto-reload, bit 20=start) */
	clrsetbits_le32(base + TCON_OFFSET, 0x00700000, 0x00500000);

	last_dec = readl(base + TCNTO4_OFFSET) & 0xFFFF;
	total_usec = 0;

	return 0;
}

static unsigned long long update_ticks(void)
{
	void __iomem *base = timer_base();
	ulong now = readl(base + TCNTO4_OFFSET) & 0xFFFF;
	ulong diff;

	if (last_dec >= now)
		diff = last_dec - now;
	else
		diff = (last_dec + (TIMER_RELOAD_VAL + 1)) - now;

	total_usec += diff;
	last_dec = now;

	return total_usec;
}

unsigned long long get_ticks(void)
{
	return update_ticks();
}

ulong get_tbclk(void)
{
	return 1000000;	/* 1 MHz */
}

unsigned long timer_get_us(void)
{
	return (unsigned long)update_ticks();
}

unsigned long get_timer(unsigned long base)
{
	unsigned long long ms = update_ticks();
	do_div(ms, 1000);
	return (unsigned long)(ms - base);
}

void __udelay(unsigned long usec)
{
	unsigned long long start = update_ticks();

	while ((update_ticks() - start) < usec)
		;
}
