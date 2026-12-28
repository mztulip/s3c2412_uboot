/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Configuration settings for Samsung S3C2412.
 * (C) 2026 S3C2412 support
 */

#ifndef __CONFIG_H
#define __CONFIG_H

#include <linux/sizes.h>
#include <asm/arch/s3c2412.h>

/* SDRAM Base and Size */
#define CFG_SYS_SDRAM_BASE		0x30000000
#define PHYS_SDRAM_1			CFG_SYS_SDRAM_BASE
#define PHYS_SDRAM_1_SIZE		SZ_64M

/* Initial RAM area for stack before relocation */
#define CFG_SYS_INIT_RAM_ADDR		0x30000000
#define CFG_SYS_INIT_RAM_SIZE		SZ_8M

/* NAND Flash */
#define CFG_SYS_NAND_BASE		0x4E000000
#define CFG_SYS_MAX_NAND_DEVICE		1

/* Default Environment */
#define CFG_EXTRA_ENV_SETTINGS \
	"console=ttySAC2,115200n8\0" \
	"dfu_alt_info=ram 0=uImage ram 31000000 100000\0" \
	"bootargs=console=tty0 console=ttySAC2,115200n8 root=/dev/mmcblk0p2 rootwait rw\0" \
	"loadaddr=0x30800000\0" \
	"bootcmd_sd=if mmc rescan; then if fatload mmc 0:1 ${loadaddr} zImage; then bootz ${loadaddr}; fi; fi\0"

#endif /* __CONFIG_H */
