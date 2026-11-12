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

	/* byte reads only: the Mesada ECC engine is fed like the vendor firmware does (ldrb) */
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

/*
 * 4-bit MLC ECC of the S3C2412 NAND controller, with the Mesada page layout (docs: ecc_mesada.md).
 * Per 512-byte sector the engine finds up to 4 bit errors. Sequence used by the vendor firmware (bootloader 0x300040a0):
 * InitMECC, read the 512 data bytes through NFDATA, then WRITE the 8 stored parity bytes to NFDATA with nFCE
 * deasserted (the engine input), wait for NFSTAT.ECCDecDone, read NFESTAT0/1 (count + byte locations) and
 * NFMLCBITPT (XOR patterns) and fix data[loc] ^= pattern. Programming: ECC direction = encode, the parity is
 * read back from NFMECC0/1 (7 bytes) after locking.
 * Page layout of the 64-byte spare: 8-byte header, then 4 x (7 parity bytes + pad) at 8, 16, 24, 32.
 */
#define NFCONT_INIT_SECC	BIT(4)
#define NFCONT_INIT_MECC	BIT(5)
#define NFCONT_MECC_LOCK	BIT(7)
#define NFCONT_ECC_ENCODE	BIT(18)
#define NFSTAT_DEC_DONE		BIT(6)
#define NFSTAT_ENC_DONE		BIT(7)
#define NFESTAT0_FREE_PAGE	BIT(29)

static struct nand_ecclayout s3c2412_mlc_layout = {
	.eccbytes = 28,
	.eccpos = {  8,  9, 10, 11, 12, 13, 14,
		    16, 17, 18, 19, 20, 21, 22,
		    24, 25, 26, 27, 28, 29, 30,
		    32, 33, 34, 35, 36, 37, 38 },
	.oobavail = 16,
	.oobfree = { { .offset = 48, .length = 16 } },
};

static void s3c2412_nand_hwctl(struct mtd_info *mtd, int mode)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;
	u32 con = readl(base + NFCONT_OFFSET) & ~(NFCONT_MECC_LOCK | NFCONT_ECC_ENCODE);

	if (mode == NAND_ECC_WRITE)
		con |= NFCONT_ECC_ENCODE;
	/* InitMECC/InitSECC are write-only triggers: restart the engine for this sector */
	writel(con | NFCONT_INIT_MECC | NFCONT_INIT_SECC, base + NFCONT_OFFSET);
	writel(NFSTAT_DEC_DONE | NFSTAT_ENC_DONE, base + NFSTAT_OFFSET);	/* write 1 clears */
}

static int s3c2412_nand_wait_stat(u32 bit)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;
	int i;

	for (i = 0; i < 100000; i++)
		if (readl(base + NFSTAT_OFFSET) & bit)
			return 0;
	return -ETIMEDOUT;
}

/* Encode: lock and fetch the 7 parity bytes of the sector just written. Decode: the work is done in correct(). */
static int s3c2412_nand_calculate(struct mtd_info *mtd, const uint8_t *dat, uint8_t *ecc_code)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;
	u32 m0, m1;

	if (!(readl(base + NFCONT_OFFSET) & NFCONT_ECC_ENCODE))
		return 0;

	setbits_le32(base + NFCONT_OFFSET, NFCONT_MECC_LOCK);
	if (s3c2412_nand_wait_stat(NFSTAT_ENC_DONE))
		return -ETIMEDOUT;
	m0 = readl(base + NFMECC0_OFFSET);
	m1 = readl(base + NFMECC1_OFFSET);
	ecc_code[0] = m0;
	ecc_code[1] = m0 >> 8;
	ecc_code[2] = m0 >> 16;
	ecc_code[3] = m0 >> 24;
	ecc_code[4] = m1;
	ecc_code[5] = m1 >> 8;
	ecc_code[6] = m1 >> 16;
	return 0;
}

/* Hand the stored parity to the engine, wait for the decode and apply the corrections. */
static int s3c2412_nand_correct(struct mtd_info *mtd, uint8_t *dat, uint8_t *read_ecc, uint8_t *calc_ecc)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;
	u32 err0, err1, pat;
	u32 loc[4], bits[4];
	int i, n, fixed = 0;

	setbits_le32(base + NFCONT_OFFSET, 2);		/* nFCE deasserted: NFDATA writes go to the engine only */
	writel(read_ecc[0] | read_ecc[1] << 8 | read_ecc[2] << 16 | read_ecc[3] << 24, base + NFDATA_OFFSET);
	writel(read_ecc[4] | read_ecc[5] << 8 | read_ecc[6] << 16, base + NFDATA_OFFSET);	/* + pad byte 0 */
	clrbits_le32(base + NFCONT_OFFSET, 2);

	if (s3c2412_nand_wait_stat(NFSTAT_DEC_DONE))
		return -ETIMEDOUT;

	err0 = readl(base + NFESTAT0_OFFSET);
	if (err0 & NFESTAT0_FREE_PAGE)
		return 0;				/* erased sector */
	n = (err0 >> 26) & 7;
	if (n == 0)
		return 0;
	if (n > 4)
		return -EBADMSG;			/* uncorrectable */
	err1 = readl(base + NFESTAT1_OFFSET);
	pat = readl(base + NFMLCBITPT_OFFSET);
	loc[0] = err0 & 0x3ff;
	loc[1] = (err0 >> 16) & 0x3ff;
	loc[2] = err1 & 0x3ff;
	loc[3] = (err1 >> 16) & 0x3ff;
	for (i = 0; i < 4; i++)
		bits[i] = (pat >> (8 * i)) & 0xff;
	for (i = 0; i < n; i++) {
		if (loc[i] < 512) {			/* errors in the parity bytes need no fix */
			dat[loc[i]] ^= bits[i];
			fixed++;
		}
	}
	return n;
}

int board_nand_init(struct nand_chip *nand)
{
	void __iomem *base = (void __iomem *)S3C2412_NAND_BASE;

	/*
	 * TACLS=2, TWRPH0=4, TWRPH1=2; bit 24 selects the 4-bit MLC ECC engine (the vendor
	 * bootloader and WinCE OAL set it before every MLC access; without it ECCDecDone
	 * never comes and nothing is corrected)
	 */
	writel(0x01002420, base + NFCONF_OFFSET);

	/*
	 * Enable controller, nFCE=1 (inactive). Bit 16 is Soft Lock, NOT a write enable: its reset value is 1 and with
	 * NFSBLK == NFEBLK == 0 the whole NAND is locked, so every program and erase is silently ignored while the chip
	 * status still reads "pass" (found on the board 2026-11-12; the vendor code runs with NFCONT = 0x45, bit 16 clear).
	 */
	writel(0x00000003, base + NFCONT_OFFSET);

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
	nand->ecc.mode = NAND_ECC_HW_OOB_FIRST;
	nand->ecc.size = 512;
	nand->ecc.bytes = 7;
	nand->ecc.strength = 4;
	nand->ecc.layout = &s3c2412_mlc_layout;
	nand->ecc.hwctl = s3c2412_nand_hwctl;
	nand->ecc.calculate = s3c2412_nand_calculate;
	nand->ecc.correct = s3c2412_nand_correct;

	return 0;
}
