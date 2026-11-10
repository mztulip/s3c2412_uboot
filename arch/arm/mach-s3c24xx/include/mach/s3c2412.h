/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (c) 2026 S3C2412 support
 * Based on Samsung S3C2412 User Manual and Linux kernel S3C24XX support
 */

#ifndef __ASM_ARM_ARCH_S3C2412_H__
#define __ASM_ARM_ARCH_S3C2412_H__

/* S3C2412 Physical Base Addresses */
#define S3C2412_SRAM_BASE		0x40000000	/* Steppingstone internal SRAM (4KB) */
#define S3C2412_SROM_BASE		0x40C20000
#define S3C2412_DMA_BASE		0x40400000
#define S3C2412_USBH_BASE		0x41000000
#define S3C2412_LCD_BASE		0x4C800000
#define S3C2412_MEMCTL_BASE		0x48000000	/* SDRAM Controller */
#define S3C2412_EBI_BASE		0x48800000	/* External Bus Interface */
#define S3C2412_INTC_BASE		0x4A000000	/* Interrupt Controller */
#define S3C2412_CLKPWR_BASE		0x4C000000	/* Clock & Power Management */
#define S3C2412_NAND_BASE		0x4E000000	/* NAND Flash Controller */
#define S3C2412_SSMC_BASE		0x4F000000
#define S3C2412_UART0_BASE		0x50000000
#define S3C2412_UART1_BASE		0x50004000
#define S3C2412_UART2_BASE		0x50008000
#define S3C2412_PWM_BASE		0x51000000	/* Timers */
#define S3C2412_UDC_BASE		0x52000000	/* USB Device (UDC) */
#define S3C2412_WDT_BASE		0x53000000	/* Watchdog */
#define S3C2412_I2C_BASE		0x54000000
#define S3C2412_I2S_BASE		0x55000000
#define S3C2412_GPIO_BASE		0x56000000
#define S3C2412_RTC_BASE		0x57000000
#define S3C2412_ADC_BASE		0x58000000
#define S3C2412_SPI_BASE		0x59000000
#define S3C2412_SDI_BASE		0x5A000000

/* Clock & Power Offsets */
#define LOCKTIME_OFFSET			0x00
#define MPLLCON_OFFSET			0x04
#define UPLLCON_OFFSET			0x08
#define CLKCON_OFFSET			0x0C
#define CLKDIVN_OFFSET			0x14
#define OSCSET_OFFSET			0x18
#define CLKSRC_OFFSET			0x1C
#define PWRMODECON_OFFSET		0x20
#define PWRCFG_OFFSET			0x24
#define SWRSTCON_OFFSET			0x30
#define INFORM0_OFFSET			0x70
#define INFORM1_OFFSET			0x74

/*
 * GPIO block: GSTATUS2..5 are "inform" registers that survive a software
 * reset and a SLEEP wake-up (only nRESET and the watchdog clear them).
 * The FreeBird vendor bootloader reads GSTATUS2 at every start:
 * 0x12345678 = resume from SLEEP (WinCE context, checksum in GSTATUS3),
 * 0x87654321 = re-enter the OS image, anything else = cold boot.
 */
#define GSTATUS2_OFFSET			0xC4
#define GSTATUS3_OFFSET			0xC8

/* SDRAM Controller Offsets */
#define BANKCON0_OFFSET			0x00
#define BANKCFG_OFFSET			0x04
#define BANKCON1_OFFSET			0x08
#define BANKCON2_OFFSET			0x0C
#define BANKCON3_OFFSET			0x10
#define REFRESH_OFFSET			0x14
#define TIMEOUT_OFFSET			0x18

/* EBI Offsets */
#define EBICON_OFFSET			0x00
#define EBI_BANKCFG_OFFSET		0x04

/* NAND Controller Offsets */
#define NFCONF_OFFSET			0x00
#define NFCONT_OFFSET			0x04
#define NFCMMD_OFFSET			0x08
#define NFADDR_OFFSET			0x0C
#define NFDATA_OFFSET			0x10
#define NFMECCDATA0_OFFSET		0x14
#define NFMECCDATA1_OFFSET		0x18
#define NFSECCDATA0_OFFSET		0x1C
#define NFSBLK_OFFSET			0x20
#define NFEBLK_OFFSET			0x24
#define NFSTAT_OFFSET			0x28
#define NFESTAT0_OFFSET			0x2C
#define NFESTAT1_OFFSET			0x30
#define NFMECC0_OFFSET			0x34
#define NFMECC1_OFFSET			0x38
#define NFSECC_OFFSET			0x3C
#define NFMLCBITPT_OFFSET		0x40

/* GPIO Offsets */
#define GPACON_OFFSET			0x00
#define GPADAT_OFFSET			0x04
#define GPBCON_OFFSET			0x10
#define GPBDAT_OFFSET			0x14
#define GPBPU_OFFSET			0x18
#define GPCCON_OFFSET			0x20
#define GPCDAT_OFFSET			0x24
#define GPCPU_OFFSET			0x28
#define GPDCON_OFFSET			0x30
#define GPDDAT_OFFSET			0x34
#define GPDPU_OFFSET			0x38
#define GPECON_OFFSET			0x40
#define GPEDAT_OFFSET			0x44
#define GPEPU_OFFSET			0x48
#define GPFCON_OFFSET			0x50
#define GPFDAT_OFFSET			0x54
#define GPFPU_OFFSET			0x58
#define GPGCON_OFFSET			0x60
#define GPGDAT_OFFSET			0x64
#define GPGPU_OFFSET			0x68
#define GPHCON_OFFSET			0x70
#define GPHDAT_OFFSET			0x74
#define GPHPU_OFFSET			0x78
#define GPJCON_OFFSET			0x80
#define GPJDAT_OFFSET			0x84
#define GPJPU_OFFSET			0x88
#define MISCCR_OFFSET			0x90
#define EINTMASK_OFFSET			0xB4
#define EINTPEND_OFFSET			0xB8

/* Interrupt Controller Offsets */
#define SRCPND_OFFSET			0x00
#define INTMOD_OFFSET			0x04
#define INTMSK_OFFSET			0x08
#define PRIORITY_OFFSET			0x0C
#define INTPND_OFFSET			0x10
#define INTOFFSET_OFFSET		0x14
#define SUBSRCPND_OFFSET		0x18
#define INTSUBMSK_OFFSET		0x1C

/* UART Offsets */
#define ULCON_OFFSET			0x00
#define UCON_OFFSET			0x04
#define UFCON_OFFSET			0x08
#define UMCON_OFFSET			0x0C
#define UTRSTAT_OFFSET			0x10
#define UERSTAT_OFFSET			0x14
#define UFSTAT_OFFSET			0x18
#define UMSTAT_OFFSET			0x1C
#define UTXH_OFFSET			0x20
#define URXH_OFFSET			0x24
#define UBRDIV_OFFSET			0x28
#define UDIVSLOT_OFFSET			0x2C

/* PWM Timer Offsets */
#define TCFG0_OFFSET			0x00
#define TCFG1_OFFSET			0x04
#define TCON_OFFSET			0x08
#define TCNTB4_OFFSET			0x3C
#define TCNTO4_OFFSET			0x40

/* S3C2412 Software Reset Value */
#define S3C2412_SWRST_VAL		0x533C2412

#endif /* __ASM_ARM_ARCH_S3C2412_H__ */
