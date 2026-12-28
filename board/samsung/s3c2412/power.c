// SPDX-License-Identifier: GPL-2.0+
/*
 * keys, power-off and watchdog
 * (C) 2026 S3C2412 support
 *
 * The behaviour follows the vendor WinCE image (see wince.md):
 *
 * - Keys (kbdmouse.dll): a matrix with rows GPB1..GPB4 (outputs, driven
 *   low one at a time) and columns GPF0..GPF2 (inputs, active low). The
 *   scan code is row | (GPFDAT & 7) << 4. The power key is GPG0, active
 *   high. GPB6 low means the hold switch is on ("Key is Lock") and all
 *   keys are ignored.
 * - Power off (OEMPowerOff): power held for ~1.5 s puts the SoC in SLEEP
 *   (PWREN low) with GPG0 / EINT8 as the only wake-up source. GSTATUS2
 *   is left without the resume magic, so waking up is a cold boot of the
 *   vendor bootloader and WinCE (U-Boot only lives in RAM).
 * - Every reset goes through reset_cpu(), which clears GSTATUS2/3 first:
 *   a software reset keeps them, and the vendor bootloader would take
 *   WinCE's 0x12345678 as "resume from SLEEP" and fall asleep again.
 * - Menu key: resets the navigation. The physical "menu" button scans
 *   as 0x62 (fbwdt keys on the board); the "menukey" environment
 *   variable overrides that, 0 makes any matrix key reset.
 * - Watchdog: the WDT runs in interrupt-only mode and is kicked from a
 *   cyclic function. If U-Boot stops calling schedule() for
 *   WDT_TIMEOUT_S, the WDT interrupt (routed to FIQ, which U-Boot never
 *   masks) prints "Reset by watchdog" with the registers of the hung code
 *   and then resets the CPU. A second WDT period with the reset output
 *   enabled backs this up in case printing hangs too.
 */

#include <config.h>
#include <command.h>
#include <cpu_func.h>
#include <cyclic.h>
#include <env.h>
#include <g_dnl.h>
#include <nand.h>
#include <linux/mtd/mtd.h>
#include <linux/mtd/rawnand.h>
#include <string.h>
#include <asm/u-boot-arm.h>
#include <init.h>
#include <stdio.h>
#include <time.h>
#include <vsprintf.h>
#include <asm/io.h>
#include <asm/ptrace.h>
#include <asm/arch/s3c2412.h>
#include <asm/arch/clk.h>
#include <linux/delay.h>
#include <linux/stringify.h>

#define GPIO(off)	((void __iomem *)(S3C2412_GPIO_BASE + (off)))
#define INTC(off)	((void __iomem *)(S3C2412_INTC_BASE + (off)))
#define CLKPWR(off)	((void __iomem *)(S3C2412_CLKPWR_BASE + (off)))
#define WDT(off)	((void __iomem *)(S3C2412_WDT_BASE + (off)))

/* GPxPU_OFFSET registers are pull-down disables on the S3C2412 */
#define GPBSLPCON	0x1C
#define GPCSLPCON	0x2C
#define GPDSLPCON	0x3C
#define GPESLPCON	0x4C
#define GPGSLPCON	0x6C
#define GPHSLPCON	0x7C
#define GPJSLPCON	0x8C
#define EXTINT0		0x98
#define EXTINT1		0x9C

#define WTCON		0x00
#define WTDAT		0x04
#define WTCNT		0x08
#define WTCON_PRESCALE	(255 << 8)
#define WTCON_EN	(1 << 5)
#define WTCON_DIV128	(3 << 3)
#define WTCON_INTEN	(1 << 2)
#define WTCON_RSTEN	(1 << 0)

#define INT_WDT		(1 << 9)

#define LCDCON1		((void __iomem *)0x4D000000)
#define RTCCON		((void __iomem *)(S3C2412_RTC_BASE + 0x40))
#define ADCCON		((void __iomem *)S3C2412_ADC_BASE)

#define KEY_POWER	0x80
#define KEY_MENU	0x62		/* the "menu" button, measured with fbwdt keys */
#define KEY_ROWS	0x1e		/* GPB1..GPB4 */
#define KEY_ROWS_CON	0x3fc
#define KEY_ROWS_OUT	0x154

#define POLL_MS		20
#define POWER_HOLD_MS	1500		/* WinCE: 100 x Sleep(15) */
#define WDT_TIMEOUT_S	20
#define WDT_GRACE_S	6		/* message on screen before reset */

static struct cyclic_info keys_cyclic;
static u32 wdt_count;
static int wdt_on;

static u8 keys_scan(void)
{
	u32 con = readl(GPIO(GPBCON_OFFSET));
	u8 code = 0;

	if ((readl(GPIO(GPBDAT_OFFSET)) & 0x40) == 0)
		return 0;			/* hold switch */
	if (readl(GPIO(GPGDAT_OFFSET)) & 1)
		return KEY_POWER;
	if ((readl(GPIO(GPFDAT_OFFSET)) & 7) == 7)
		return 0;			/* all rows low, nothing pressed */

	for (int row = 1; row <= 4 && !code; row++) {
		u32 col;

		writel((con & ~KEY_ROWS_CON) | (1 << (row * 2)), GPIO(GPBCON_OFFSET));
		clrbits_le32(GPIO(GPBDAT_OFFSET), 1 << row);
		udelay(20);
		col = readl(GPIO(GPFDAT_OFFSET)) & 7;
		if (col != 7)
			code = row | col << 4;
	}

	writel((con & ~KEY_ROWS_CON) | KEY_ROWS_OUT, GPIO(GPBCON_OFFSET));
	clrbits_le32(GPIO(GPBDAT_OFFSET), KEY_ROWS);
	return code;
}

static void keys_init(void)
{
	/* Idle state of kbdmouse.dll, with GPIO inputs instead of EINTs */
	clrsetbits_le32(GPIO(GPBCON_OFFSET), KEY_ROWS_CON, KEY_ROWS_OUT);
	clrbits_le32(GPIO(GPBDAT_OFFSET), KEY_ROWS);
	clrbits_le32(GPIO(GPFCON_OFFSET), 0x3f);
	setbits_le32(GPIO(GPFPU_OFFSET), 7);
	clrbits_le32(GPIO(GPGCON_OFFSET), 3);
	setbits_le32(GPIO(GPGPU_OFFSET), 1);
}

static void wdt_kick(void)
{
	if (wdt_on)
		writel(wdt_count, WDT(WTCNT));
}

static void wdt_stop(void)
{
	writel(0, WDT(WTCON));
	setbits_le32(INTC(INTMSK_OFFSET), INT_WDT);
	writel(INT_WDT, INTC(SRCPND_OFFSET));
	writel(INT_WDT, INTC(INTPND_OFFSET));
	wdt_on = 0;
}

static void wdt_start(void)
{
	ulong tick = get_PCLK() / 256 / 128;	/* ~2 kHz at PCLK 66.5 MHz */
	u32 cpsr;

	wdt_stop();
	wdt_count = min_t(ulong, tick * WDT_TIMEOUT_S, 0xffff);
	writel(wdt_count, WDT(WTDAT));
	writel(wdt_count, WDT(WTCNT));

	/* WDT is the only FIQ source */
	writel(INT_WDT, INTC(INTMOD_OFFSET));
	clrbits_le32(INTC(INTMSK_OFFSET), INT_WDT);
	asm volatile("mrs %0, cpsr\n"
		     "bic %0, %0, #0x40\n"	/* F bit */
		     "msr cpsr_c, %0" : "=r" (cpsr) : : "memory");

	writel(WTCON_PRESCALE | WTCON_EN | WTCON_DIV128 | WTCON_INTEN, WDT(WTCON));
	wdt_on = 1;
}

/* Overrides the weak handler in arch/arm/lib/interrupts.c */
void do_fiq(struct pt_regs *pt_regs)
{
	ulong tick = get_PCLK() / 256 / 128;

	if (!(readl(INTC(SRCPND_OFFSET)) & INT_WDT)) {
		printf("fast interrupt request\n");
		show_regs(pt_regs);
		panic("Resetting CPU ...\n");
	}

	/*
	 * The FIQ vector code (get_bad_stack) returns to SVC mode with
	 * F=0, and the WDT source is level-triggered: unless it is acked
	 * and masked right here the FIQ re-enters before the first printf
	 * ends and nothing below ever runs (found on the emulator).
	 */
	setbits_le32(INTC(INTMSK_OFFSET), INT_WDT);
	writel(INT_WDT, INTC(SRCPND_OFFSET));
	writel(INT_WDT, INTC(INTPND_OFFSET));

	/* Backup: plain WDT reset if anything below hangs too */
	writel(0, WDT(WTCON));
	writel(tick * (WDT_GRACE_S + 2), WDT(WTCNT));
	writel(WTCON_PRESCALE | WTCON_EN | WTCON_DIV128 | WTCON_RSTEN, WDT(WTCON));

	printf("\n*** Reset by watchdog: U-Boot hung for %d s ***\n",
	       WDT_TIMEOUT_S);
	pt_regs->ARM_pc -= 4;
	show_regs(pt_regs);
	flush_dcache_all();	/* the LCD console scans out of SDRAM */

	mdelay(WDT_GRACE_S * 1000);
	reset_cpu();
}

#define RTCALM		((void __iomem *)(S3C2412_RTC_BASE + 0x50))
#define ALMSEC		((void __iomem *)(S3C2412_RTC_BASE + 0x54))
#define BCDSEC		((void __iomem *)(S3C2412_RTC_BASE + 0x70))

void __noreturn freebird_hw_reset(void);

static void __noreturn freebird_sleep(const char *why, bool reboot)
{
	printf("\n%s (%s)\n", reboot ? "Reboot via SLEEP" : "Power off", why);
	flush_dcache_all();

	if (!reboot) {
		/* Wake-up is a rising edge, so let the key go first */
		while (readl(GPIO(GPGDAT_OFFSET)) & 1)
			;
		mdelay(50);
	}

	wdt_stop();
	writel(0, GPIO(GSTATUS2_OFFSET));	/* no resume magic: cold boot */
	writel(0, GPIO(GSTATUS3_OFFSET));

	/* Display, RTC and ADC down, as OEMPowerOff does */
	clrbits_le32(LCDCON1, 1);
	setbits_le32(CLKPWR(CLKCON_OFFSET), 1 << 23);	/* PCLK -> RTC */
	if (reboot) {
		/*
		 * A plain SoC reset clears the GPIOs, GPG11 (power hold) included, and the
		 * board powers itself off. SLEEP keeps GPG11 (GPGSLPCON), so wake up from an
		 * RTC alarm 2 s ahead: the chip restarts like a power key wake-up.
		 *
		 * Per S3C2413 UM 16-5 (and Linux rtc-s3c.c / WinCE OEMSetAlarmTime):
		 *  - all RTC registers must be accessed bytewise (readb/writeb),
		 *  - RTCCON.RTCEN (bit 0) must be cleared to 0 before entering SLEEP
		 *    (the alarm comparator and PMWKUP stay active with RTCEN = 0).
		 */
		u8 bcd;
		u32 sec, n;

		writeb(1, RTCCON);		/* RTCEN = 1, clear CLKRST/CNTSEL/CLKSEL */
		bcd = readb(BCDSEC) & 0x7f;
		if ((bcd >> 4) > 5 || (bcd & 0xf) > 9) {
			writeb(0, BCDSEC);
			sec = 0;
		} else {
			sec = (bcd >> 4) * 10 + (bcd & 0xf);
		}
		n = (sec + 2) % 60;
		writeb(0, RTCALM);
		writeb(((n / 10) << 4) | (n % 10), ALMSEC);
		writeb(0x41, RTCALM);		/* ALMEN + SECEN */
		writeb(0, RTCCON);		/* RTCEN = 0 before SLEEP */
	} else {
		writeb(0, RTCALM);
		writeb(0, RTCCON);
	}
	setbits_le32(ADCCON, 4);

	/* GPIO sleep states from the OAL (wince.md, "OEMPowerOff") */
	writel(0x7fffff, GPIO(GPACON_OFFSET));
	writel(0x4555, GPIO(GPBCON_OFFSET));	/* GPB0-5, GPB7 out, GPB6 in */
	writel(0xff, GPIO(GPBPU_OFFSET));
	clrbits_le32(GPIO(GPBDAT_OFFSET), 0xbf);	/* incl. GPB7 periph. power */
	writel(0, GPIO(GPBSLPCON));
	writel(0, GPIO(GPCCON_OFFSET));		/* GPC7 USB connect off */
	writel(0, GPIO(GPCPU_OFFSET));
	writel(0xffffffff, GPIO(GPCSLPCON));
	writel(0, GPIO(GPDCON_OFFSET));
	writel(0, GPIO(GPDPU_OFFSET));
	writel(0xffffffff, GPIO(GPDSLPCON));
	writel(0, GPIO(GPECON_OFFSET));
	writel(0xffff, GPIO(GPEPU_OFFSET));
	writel(0xffffffff, GPIO(GPESLPCON));
	writel(0, GPIO(GPFDAT_OFFSET));
	writel(0, GPIO(GPFCON_OFFSET));
	writel(0, GPIO(GPFPU_OFFSET));
	/* GPG0 = EINT8 (power key), GPG11 stays high, GPG4/GPG12 low */
	writel(0x400002, GPIO(GPGCON_OFFSET));
	writel(0xffff, GPIO(GPGPU_OFFSET));
	writel(0x800, GPIO(GPGDAT_OFFSET));
	writel((0xffffffff & ~0xc00303) | 0x400002, GPIO(GPGSLPCON));
	writel(0x4, GPIO(GPHCON_OFFSET));
	writel(0xffffffff, GPIO(GPHPU_OFFSET));
	clrbits_le32(GPIO(GPHDAT_OFFSET), 2);
	writel(0xffffffff, GPIO(GPHSLPCON));
	writel(0x522a, GPIO(EXTINT0));
	writel(0xa00c, GPIO(EXTINT1));		/* EINT8 rising edge, filter */

	clrbits_le32(GPIO(EINTMASK_OFFSET), 1 << 8);
	writel(0xffffffff, INTC(INTMSK_OFFSET));
	writel(0xffffffff, GPIO(EINTPEND_OFFSET));
	writel(0xffffffff, INTC(SRCPND_OFFSET));
	writel(0xffffffff, INTC(INTPND_OFFSET));

	/*
	 * STANDBYWFI = SLEEP, RTC wake-up masked (reboot: unmasked via PWRCFG[8]=0).
	 * Wake-up from SLEEP uses PMWKUP directly, not INTC, so keep INTMSK masked
	 * to avoid aborting WFI. Drain the write buffer before WFI (as Linux sleep.S).
	 */
	writel(reboot ? 0x2c0 : 0x3c0, CLKPWR(PWRCFG_OFFSET));
	asm volatile("mcr p15, 0, %0, c7, c10, 4\n"
		     "mcr p15, 0, %0, c7, c0, 4" : : "r" (0) : "memory");

	/* Still here: the key bounced and woke us up at once */
	freebird_hw_reset();
	for (;;)
		;
}

static void __noreturn freebird_power_off(const char *why)
{
	freebird_sleep(why, false);
}

/*
 * Soft reboot without dropping GPG11 (power hold):
 * Hardware resets (SWRSTCON / WDT) reset all GPIOs to inputs and the FreeBird
 * power-hold circuit cuts battery power; SLEEP+RTC alarm also does not wake
 * this board; and jumping to 2413Boot's 0x00000000 entry rewrites MPLLCON and
 * SDRAM registers while already running on MPLL/SDRAM.
 *
 * Instead, read 2413Boot (NAND block 0 = 128 x 2 KiB = 256 KiB) into 0x31000000,
 * verify its signature (0x0 = 0xea000037, 0x198 = 0xeb00001e), tear down USB,
 * WDT, interrupts and caches/MMU, copy it to 0x30000000 (U-Boot is relocated at
 * 0x33f8xxxx so there is no overlap), and jump to 0x30000198 (stack init ->
 * .data/.bss -> main). Clocks, SDRAM and GPG11 stay untouched and 2413Boot
 * cold-boots WinCE cleanly.
 */
void board_quiesce_devices(void);

static void freebird_soft_reboot_2413boot(void)
{
	u8 *stage = (u8 *)0x31000000;
	struct mtd_info *mtd = get_nand_dev_by_index(0);
	struct nand_chip *chip;
	u32 w0, w198;
	int p;

	if (!mtd || mtd->writesize != 2048)
		return;

	chip = mtd_to_nand(mtd);
	chip->select_chip(mtd, 0);
	chip->cmdfunc(mtd, NAND_CMD_READ0, 0, 0);
	chip->read_buf(mtd, stage, 4);
	memcpy(&w0, stage, sizeof(w0));
	if (w0 != 0xea000037) {
		chip->select_chip(mtd, -1);
		return;
	}
	chip->read_buf(mtd, stage + 4, 2048 - 4);
	memcpy(&w198, stage + 0x198, sizeof(w198));
	if (w198 != 0xeb00001e) {
		chip->select_chip(mtd, -1);
		return;
	}
	for (p = 1; p < 128; p++) {
		chip->cmdfunc(mtd, NAND_CMD_READ0, 0, p);
		chip->read_buf(mtd, stage + p * 2048, 2048);
	}
	chip->select_chip(mtd, -1);

	/*
	 * 2413Boot's GPIO_Init (0x30000b30) writes GPGCON = 0xff95ff8a (at 0xdc8),
	 * which sets GPG11 (power hold) to EINT19 (0b10) instead of output (0b01).
	 * On a manual power-on the user's finger holds the power button until
	 * 0x30007e4c re-asserts GPG11=1; on a hands-free reboot the power-hold
	 * circuit cuts battery power ~15 ms later (mid-banner). Patch the RAM copy
	 * so GPG11 stays output-high throughout 2413Boot.
	 */
	{
		u32 gpgcon_lit;

		memcpy(&gpgcon_lit, stage + 0xdc8, sizeof(gpgcon_lit));
		if (gpgcon_lit == 0xff95ff8a) {
			gpgcon_lit = (gpgcon_lit & ~(3U << 22)) | (1U << 22);
			memcpy(stage + 0xdc8, &gpgcon_lit, sizeof(gpgcon_lit));
		}
	}

	printf("\nReboot via 2413Boot (0x30000198, GPG11 patched)\n");
	flush_dcache_all();
	mdelay(100);
	board_quiesce_devices();
	g_dnl_unregister();
	g_dnl_clear_detach();
	mdelay(500);			/* let host see USB disconnect */
	wdt_stop();
	clrbits_le32(LCDCON1, 1);		/* LCD off so 2413Boot inits it cleanly */
	writel(0, (void __iomem *)(S3C2412_PWM_BASE + 0x08));	/* TCON = 0: stop PWM timers */
	writel(0xf3, (void __iomem *)(S3C2412_NAND_BASE + NFCONT_OFFSET));
	writel(0, (void __iomem *)(S3C2412_NAND_BASE + NFSTAT_OFFSET));
	setbits_le32(GPIO(GPGDAT_OFFSET), 1 << 11);
	clrsetbits_le32(GPIO(GPGCON_OFFSET), 3 << 22, 1 << 22);
	writel(0, GPIO(GSTATUS2_OFFSET));
	writel(0, GPIO(GSTATUS3_OFFSET));
	writel(0xffffffff, INTC(INTMSK_OFFSET));
	writel(0xffffffff, INTC(SRCPND_OFFSET));
	writel(0xffffffff, INTC(INTPND_OFFSET));
	cleanup_before_linux();
	memcpy((void *)0x30000000, stage, 128 * 2048);
	/* Restore 2413Boot's exception vectors in Steppingstone SRAM at PA 0x0 */
	{
		volatile u32 *vec = (volatile u32 *)0x00000000;
		const u32 *src = (const u32 *)stage;
		int w;

		asm volatile("" : "+r"(vec));
		for (w = 0; w < 16; w++)
			vec[w] = src[w];
	}
	asm volatile("mcr p15, 0, %0, c7, c10, 4\n"
		     "bx %1" : : "r"(0), "r"(0x30000198UL) : "memory");
	for (;;)
		;
}

/* Called by reset_cpu() */
void __noreturn freebird_reboot(void)
{
	freebird_soft_reboot_2413boot();
	freebird_sleep("reset", true);
}

static void keys_poll(struct cyclic_info *c)
{
	static u8 last;
	static ulong power_since;
	u8 code = keys_scan();
	ulong menu;

	wdt_kick();

	/* Measured with the timer: cyclic runs us late when the loop is busy */
	if (code == KEY_POWER) {
		if (!power_since)
			power_since = get_timer(0) ?: 1;
		else if (get_timer(power_since) >= POWER_HOLD_MS)
			freebird_power_off("power key held");
	} else {
		power_since = 0;
	}

	/* A matrix key seen in two polls in a row */
	if (code && code != KEY_POWER && code == last) {
		menu = env_get_hex("menukey", KEY_MENU);
		if (!menu || menu == code) {
			printf("\nKey 0x%02x (menu): reset\n", code);
			flush_dcache_all();
			mdelay(500);
			reset_cpu();
		}
	}
	last = code;
}

/* Called by bootm right before the OS starts */
void board_quiesce_devices(void)
{
	cyclic_unregister(&keys_cyclic);
	wdt_stop();
}

extern int freebird_touch_init(void);

int board_late_init(void)
{
	keys_init();
	wdt_start();
	cyclic_register(&keys_cyclic, keys_poll, POLL_MS * 1000, "freebird_keys");
	freebird_touch_init();
	return 0;
}

/* "poweroff": same path as holding the power key */
int do_poweroff(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	freebird_power_off("poweroff command");
}

static int do_fbwdt(struct cmd_tbl *cmdtp, int flag, int argc,
		    char *const argv[])
{
	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "off")) {
		wdt_stop();
	} else if (!strcmp(argv[1], "on")) {
		wdt_start();
	} else if (!strcmp(argv[1], "hang")) {
		printf("Hanging with the watchdog %s\n", wdt_on ? "on" : "OFF");
		for (;;)
			;
	} else if (!strcmp(argv[1], "keys")) {
		printf("Press keys, any char on the console quits\n");
		cyclic_unregister(&keys_cyclic);
		while (!tstc()) {
			u8 code = keys_scan();

			if (code)
				printf("key 0x%02x\n", code);
			wdt_kick();
			mdelay(200);
		}
		getchar();
		cyclic_register(&keys_cyclic, keys_poll, POLL_MS * 1000,
				"freebird_keys");
	} else if (!strcmp(argv[1], "rtc")) {
		u32 clkcon, sec, n, pnd;
		u8 b0, b1, alm;

		clkcon = readl(CLKPWR(CLKCON_OFFSET));
		setbits_le32(CLKPWR(CLKCON_OFFSET), 1 << 23);
		writeb(1, RTCCON);
		b0 = readb(BCDSEC) & 0x7f;
		mdelay(1500);
		wdt_kick();
		b1 = readb(BCDSEC) & 0x7f;
		printf("CLKCON=0x%08x (bit23=%u) BCDSEC: 0x%02x -> 0x%02x (%s)\n",
		       clkcon, (clkcon >> 23) & 1, b0, b1,
		       b0 != b1 ? "ticking" : "STUCK");

		sec = ((b1 >> 4) <= 5 && (b1 & 0xf) <= 9)
		      ? (b1 >> 4) * 10 + (b1 & 0xf) : 0;
		n = (sec + 2) % 60;
		alm = ((n / 10) << 4) | (n % 10);
		writeb(0, RTCALM);
		writeb(alm, ALMSEC);
		writel(1 << 30, INTC(SRCPND_OFFSET));
		writeb(0x41, RTCALM);
		writeb(0, RTCCON);
		mdelay(3000);
		wdt_kick();
		pnd = readl(INTC(SRCPND_OFFSET));
		printf("ALMSEC=0x%02x RTCALM=0x%02x -> SRCPND=0x%08x (INT_RTC=%u)\n",
		       readb(ALMSEC), readb(RTCALM), pnd, (pnd >> 30) & 1);
		writeb(0, RTCALM);
		writel(1 << 30, INTC(SRCPND_OFFSET));
	} else if (!strcmp(argv[1], "swrst")) {
		printf("Testing SWRSTCON (GSTATUS2/3=0, CLKSRC=0 + delay, SWRSTCON)...\n");
		flush_dcache_all();
		mdelay(100);
		wdt_stop();
		writel(0, GPIO(GSTATUS2_OFFSET));
		writel(0, GPIO(GSTATUS3_OFFSET));
		writel(0, CLKPWR(CLKSRC_OFFSET));
		for (volatile int i = 0; i < 100000; i++)
			;
		writel(S3C2412_SWRST_VAL, CLKPWR(SWRSTCON_OFFSET));
		for (;;)
			;
	} else if (!strcmp(argv[1], "wdt")) {
		printf("Testing WDT reset (GSTATUS2/3=0, CLKSRC=0 + delay, WTCON=0x8021)...\n");
		flush_dcache_all();
		mdelay(100);
		writel(0, GPIO(GSTATUS2_OFFSET));
		writel(0, GPIO(GSTATUS3_OFFSET));
		writel(0, CLKPWR(CLKSRC_OFFSET));
		for (volatile int i = 0; i < 100000; i++)
			;
		writel(0, WDT(WTDAT));
		writel(5, WDT(WTCNT));
		writel(0x8021, WDT(WTCON));
		for (;;)
			;
	} else {
		return CMD_RET_USAGE;
	}
	return 0;
}

U_BOOT_CMD(fbwdt, 2, 0, do_fbwdt,
	   "FreeBird watchdog and keys",
	   "off   - stop the watchdog\n"
	   "fbwdt on    - start it again (" __stringify(WDT_TIMEOUT_S) " s)\n"
	   "fbwdt hang  - hang on purpose to test the watchdog\n"
	   "fbwdt keys  - print key scan codes (for the menukey variable)\n"
	   "fbwdt rtc   - test RTC clock ticking and 2 s alarm interrupt\n"
	   "fbwdt swrst - test direct SWRSTCON reset (with CLKSRC=0 delay)\n"
	   "fbwdt wdt   - test direct WDT reset (with CLKSRC=0 delay)");

/*
 * "chain <addr>": start another image (a new U-Boot loaded with loady, u-boot-ram.bin at 0x31000000) after
 * shutting the USB gadget down properly. A plain "go" leaves the UDC configured: the next U-Boot enumerates
 * but its bulk OUT endpoint never works (seen on the board 2026-11-11).
 */
/*
 * D+ pull-up of the board = GPC7 (the vendor bootloader sets GPCCON = 0xaaaa6aaa, GPCDAT = 0x80 at start; the poweroff path below
 * sets GPCCON = 0 = "USB connect off"). Level first, then the direction, so that the pin does not glitch low.
 */
void s3c2410_udc_board_pullup(int on)
{
	u32 dat = readl(GPIO(GPCDAT_OFFSET));

	dat = on ? (dat | 0x80) : (dat & ~0x80);
	writel(dat, GPIO(GPCDAT_OFFSET));
	writel((readl(GPIO(GPCCON_OFFSET)) & ~(3 << 14)) | (1 << 14), GPIO(GPCCON_OFFSET));
}

static int do_chain(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	ulong addr;

	if (argc != 2)
		return CMD_RET_USAGE;
	addr = hextoul(argv[1], NULL);
	printf("chain: stopping USB, jumping to 0x%lx\n", addr);
	flush_dcache_all();
	mdelay(200);			/* let the message out */
	board_quiesce_devices();	/* cyclic keys + watchdog off */
	g_dnl_unregister();		/* gadget stop: D+ pull-up off, UDC reset */
	g_dnl_clear_detach();
	mdelay(1500);			/* the host must see the disconnect */
	cleanup_before_linux();
	((void (*)(void))addr)();
	return CMD_RET_FAILURE;
}

/*
 * chainz <addr> [machid]: start a Linux zImage (or any ARM image that wants r0=0, r1=machine type, r2=0) with exactly the hand-over sequence of
 * `chain` (proven on the board): quiesce, gadget off, 1.5 s for the host, cleanup, jump. `bootz` hands over without the gadget stop and the
 * delays, and the board switched itself off at once (also with a one-instruction image), so Linux is started through this path instead.
 */
static int do_chainz(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	ulong addr, machid = 1022;			/* MACH_TYPE_SMDK2413, as bi_arch_number */

	if (argc < 2 || argc > 3)
		return CMD_RET_USAGE;
	addr = hextoul(argv[1], NULL);
	if (argc == 3)
		machid = hextoul(argv[2], NULL);
	printf("chainz: stopping USB, starting 0x%lx (r1 = %lu)\n", addr, machid);
	flush_dcache_all();
	mdelay(200);			/* let the message out */
	board_quiesce_devices();	/* cyclic keys + watchdog off */
	g_dnl_unregister();		/* gadget stop: D+ pull-up off, UDC reset */
	g_dnl_clear_detach();
	mdelay(1500);			/* the host must see the disconnect */
	cleanup_before_linux();
	((void (*)(int, int, uint))addr)(0, machid, 0);
	return CMD_RET_FAILURE;
}

U_BOOT_CMD(chainz, 3, 0, do_chainz,
	   "stop USB and start a Linux zImage in RAM (hand-over of chain)",
	   "<addr> [machid] - zImage at <addr> (e.g. 0x30800000), machine type default 1022");

U_BOOT_CMD(chain, 2, 0, do_chain,
	   "stop USB and start an image in RAM",
	   "<addr> - e.g. chain 0x31000000 for u-boot-ram.bin loaded with loady");
