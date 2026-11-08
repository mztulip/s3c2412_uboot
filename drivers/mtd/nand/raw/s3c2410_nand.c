// SPDX-License-Identifier: GPL-2.0+
/*
 * Samsung S3C24XX NAND controller driver
 * (C) 2026 S3C2412 support
 */

#include <config.h>
#include <linux/mtd/rawnand.h>
#include <linux/mtd/mtd.h>
#include <asm/io.h>
#include <asm/arch/s3c2412.h>
#include <nand.h>

static void s3c2412_nand_cmd_ctrl(struct mtd_info *mtd, int dat, unsigned int ctrl)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;

	if (ctrl & NAND_CTRL_CHANGE) {
		if (ctrl & NAND_NCE)
			clrbits_le32(base + NFCONT_OFFSET, 1 << 1); /* Assert nFCE */
		else
			setbits_le32(base + NFCONT_OFFSET, 1 << 1); /* Deassert nFCE */
	}

	if (dat != NAND_CMD_NONE) {
		if (ctrl & NAND_CLE)
			writeb(dat, base + NFCMMD_OFFSET);
		else if (ctrl & NAND_ALE)
			writeb(dat, base + NFADDR_OFFSET);
	}
}

static int s3c2412_nand_dev_ready(struct mtd_info *mtd)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;

	return readl(base + NFSTAT_OFFSET) & 1;
}

static void s3c2412_nand_select_chip(struct mtd_info *mtd, int chip)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;

	if (chip >= 0)
		clrbits_le32(base + NFCONT_OFFSET, 1 << 1);
	else
		setbits_le32(base + NFCONT_OFFSET, 1 << 1);
}

static uint8_t s3c2412_nand_read_byte(struct mtd_info *mtd)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;

	return readb(base + NFDATA_OFFSET);
}

static void s3c2412_nand_read_buf(struct mtd_info *mtd, uint8_t *buf, int len)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;

	if (((uintptr_t)buf & 3) == 0) {
		uint32_t *p32 = (uint32_t *)buf;
		while (len >= 4) {
			*p32++ = readl(base + NFDATA_OFFSET);
			len -= 4;
		}
		buf = (uint8_t *)p32;
	}
	while (len > 0) {
		*buf++ = readb(base + NFDATA_OFFSET);
		len--;
	}
}

static void s3c2412_nand_write_buf(struct mtd_info *mtd, const uint8_t *buf, int len)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;

	if (((uintptr_t)buf & 3) == 0) {
		const uint32_t *p32 = (const uint32_t *)buf;
		while (len >= 4) {
			writel(*p32++, base + NFDATA_OFFSET);
			len -= 4;
		}
		buf = (const uint8_t *)p32;
	}
	while (len > 0) {
		writeb(*buf++, base + NFDATA_OFFSET);
		len--;
	}
}

int board_nand_init(struct nand_chip *nand)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;

	/* TACLS=2, TWRPH0=4, TWRPH1=2 */
	writel(0x00002420, base + NFCONF_OFFSET);

	/* Enable controller, soft WP=1 (write enabled), nFCE=1 (inactive) */
	writel(0x00010003, base + NFCONT_OFFSET);

	nand->IO_ADDR_R = (void __iomem *)(S3C2412_NAND_BASE + NFDATA_OFFSET);
	nand->IO_ADDR_W = (void __iomem *)(S3C2412_NAND_BASE + NFDATA_OFFSET);
	nand->cmd_ctrl = s3c2412_nand_cmd_ctrl;
	nand->dev_ready = s3c2412_nand_dev_ready;
	nand->select_chip = s3c2412_nand_select_chip;
	nand->read_byte = s3c2412_nand_read_byte;
	nand->read_buf = s3c2412_nand_read_buf;
	nand->write_buf = s3c2412_nand_write_buf;
	nand->chip_delay = 25;
	nand->options = NAND_NO_SUBPAGE_WRITE;
	nand->ecc.mode = NAND_ECC_SOFT;

	return 0;
}
