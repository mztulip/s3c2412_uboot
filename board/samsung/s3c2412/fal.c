// SPDX-License-Identifier: GPL-2.0+
/*
 * Lark FreeBird: read-only access to the WinCE \NANDFlash volume (Mesada FAL).
 *
 * Layout (reverse-engineered, see fal_mesada.md in the project root):
 *  - FAL zone = NAND blocks 210.., a FAL sector is 4096 B = two pages (even page + next);
 *  - SECTOR_INFO header in the spare of the even page: spare[0:8], or spare[48:56] when
 *    the first one is erased; dwReserved1 = Hamming-coded logical sector L, wReserved2 = status;
 *  - several physical copies of one L: skip dirty ones (0x0fc0, 0x0e00, 0), highest page wins;
 *  - TFAT32 volume sector s = FAL sector s + 2.
 *
 * "fal scan" builds the L -> page map in RAM and registers a 4096-byte block device
 * ("fal 0") so that fatls/fatload work on the volume. Nothing is ever written.
 */

#include <config.h>
#include <blk.h>
#include <command.h>
#include <dm.h>
#include <dm/device.h>
#include <dm/lists.h>
#include <dm/root.h>
#include <log.h>
#include <malloc.h>
#include <nand.h>
#include <part.h>
#include <stdio.h>
#include <time.h>
#include <watchdog.h>
#include <asm/unaligned.h>
#include <linux/bitops.h>
#include <linux/mtd/mtd.h>
#include <linux/mtd/rawnand.h>

#define FAL_FIRST_BLOCK		210
#define PAGES_PER_BLOCK		128
#define FAL_SEC_SIZE		4096
#define FAL_VOL_OFFSET		2	/* FAT volume sector 0 = FAL sector 2 */
#define MAX_L			(1 << 18)	/* 262144 > 234302 + 2: 1 MiB table */

static const u32 hamming_mask[5] = {
	0xAAAAAAAA, 0xCCCCCCCC, 0xF0F0F0F0, 0xFF00FF00, 0xFFFF0000
};

static u32 *fal_map;		/* L -> even page number, 0 = none */
static u32 fal_max_l;
static struct udevice *fal_bdev;

/* Hamming-coded dwReserved1 -> logical sector (single bit errors corrected) */
static u32 fal_decode(u32 v)
{
	u32 syn = 0;
	int j;

	for (j = 0; j < 5; j++)
		if (hweight32(v & hamming_mask[j]) & 1)
			syn |= 1 << j;
	if (syn)
		v ^= 1U << syn;
	return ((v >> 17) << 11) | (((v >> 9) & 0x7f) << 4) |
	       (((v >> 5) & 7) << 1) | ((v >> 3) & 1);
}

static struct mtd_info *fal_mtd(void)
{
	return get_nand_dev_by_index(0);
}

static int fal_scan(uint first_blk, uint last_blk)
{
	struct mtd_info *mtd = fal_mtd();
	struct nand_chip *chip;
	u8 spare[64];
	ulong t0 = get_timer(0);
	uint page, end;
	u32 n = 0, skipped = 0;

	if (!mtd)
		return -ENODEV;
	chip = mtd_to_nand(mtd);

	if (!fal_map) {
		fal_map = calloc(MAX_L, sizeof(u32));
		if (!fal_map)
			return -ENOMEM;
	}
	fal_max_l = 0;
	end = last_blk * PAGES_PER_BLOCK;

	for (page = first_blk * PAGES_PER_BLOCK; page < end; page += 2) {
		u32 hdr, l;
		u16 status;

		chip->cmdfunc(mtd, NAND_CMD_READOOB, 0, page);
		chip->read_buf(mtd, spare, 64);
		hdr = get_unaligned_le32(spare);
		status = get_unaligned_le16(spare + 6);
		if (hdr == 0xFFFFFFFF) {
			hdr = get_unaligned_le32(spare + 48);
			status = get_unaligned_le16(spare + 54);
		}
		if (hdr == 0xFFFFFFFF)
			continue;
		if (status == 0x0FC0 || status == 0x0E00 || status == 0) {
			skipped++;
			continue;
		}
		l = fal_decode(hdr);
		if (l >= MAX_L)
			continue;
		fal_map[l] = page;	/* ascending scan: the highest page wins */
		if (l > fal_max_l)
			fal_max_l = l;
		n++;
		if (!(page & 0x3fff))
			schedule();
	}
	printf("fal: %u sectors mapped, %u dirty skipped, max L %u, %lu ms\n",
	       n, skipped, fal_max_l, get_timer(t0));
	return 0;
}

static ulong fal_blk_read(struct udevice *dev, lbaint_t start, lbaint_t blkcnt,
			  void *buffer)
{
	struct mtd_info *mtd = fal_mtd();
	u8 *dst = buffer;
	lbaint_t i;

	for (i = 0; i < blkcnt; i++, dst += FAL_SEC_SIZE) {
		u32 l = start + i + FAL_VOL_OFFSET;
		u32 page = l < MAX_L ? fal_map[l] : 0;
		size_t retlen;
		int ret;

		if (!page) {
			memset(dst, 0, FAL_SEC_SIZE);	/* never written: reads as zeros */
			continue;
		}
		ret = mtd_read(mtd, (loff_t)page * mtd->writesize, FAL_SEC_SIZE,
			       &retlen, dst);
		if (ret < 0 && ret != -EUCLEAN) {
			printf("fal: read of sector %llu (page %u) failed: %d\n",
			       (u64)(start + i), page, ret);
			return i;
		}
		/* TFAT32 boot sector: show it as plain FAT32 (U-Boot's FAT code checks the type string) */
		if (l == FAL_VOL_OFFSET && !memcmp(dst + 82, "TFAT32", 6))
			memcpy(dst + 82, "FAT32 ", 6);
	}
	return blkcnt;
}

static const struct blk_ops fal_blk_ops = {
	.read	= fal_blk_read,
};

U_BOOT_DRIVER(fbfal_blk) = {
	.name	= "fbfal_blk",
	.id	= UCLASS_BLK,
	.ops	= &fal_blk_ops,
};

static int fal_register(void)
{
	struct mtd_info *mtd = fal_mtd();
	u8 boot[FAL_SEC_SIZE];
	lbaint_t total;
	size_t retlen;
	int ret;

	if (fal_bdev)
		return 0;
	if (!fal_map || !fal_map[FAL_VOL_OFFSET]) {
		printf("fal: no boot sector (FAL sector %d) in the map\n", FAL_VOL_OFFSET);
		return -ENOENT;
	}
	ret = mtd_read(mtd, (loff_t)fal_map[FAL_VOL_OFFSET] * mtd->writesize,
		       FAL_SEC_SIZE, &retlen, boot);
	if (ret < 0 && ret != -EUCLEAN) {
		printf("fal: boot sector read failed: %d\n", ret);
		return ret;
	}
	if (boot[510] != 0x55 || boot[511] != 0xAA) {
		printf("fal: boot sector has no 55AA signature\n");
		return -EINVAL;
	}
	total = get_unaligned_le32(boot + 32);
	if (!total)
		total = get_unaligned_le16(boot + 19);

	ret = blk_create_devicef(dm_root(), "fbfal_blk", "blk", UCLASS_ROOT, -1,
				 FAL_SEC_SIZE, total, &fal_bdev);
	if (ret) {
		printf("fal: blk_create_devicef failed: %d\n", ret);
		return ret;
	}
	{
		struct blk_desc *desc = dev_get_uclass_plat(fal_bdev);

		desc->type = DEV_TYPE_HARDDISK;
		strcpy(desc->vendor, "Lark");
		strcpy(desc->product, "NANDFlash");
		strcpy(desc->revision, "FAL");
	}
	ret = blk_probe_or_unbind(fal_bdev);
	if (ret) {
		printf("fal: blk probe failed: %d\n", ret);
		fal_bdev = NULL;
	}
	if (!ret)
		printf("fal: volume registered as 'fal 0' (%u sectors of %d B), use fatls/fatload fal 0 ...\n",
		       (uint)total, FAL_SEC_SIZE);
	return ret;
}

static int do_fal(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	int ret;

	if (argc >= 2 && !strcmp(argv[1], "scan")) {
		uint first = FAL_FIRST_BLOCK, last = 4096;

		if (argc >= 4) {
			first = simple_strtoul(argv[2], NULL, 0);
			last = simple_strtoul(argv[3], NULL, 0);
		}
		ret = fal_scan(first, last);
		if (ret)
			return CMD_RET_FAILURE;
		if (argc < 4 && fal_register())
			return CMD_RET_FAILURE;
		return CMD_RET_SUCCESS;
	}
	if (argc >= 3 && !strcmp(argv[1], "sector")) {	/* fal sector <L> : physical page of a logical sector */
		u32 l = simple_strtoul(argv[2], NULL, 0);

		printf("L %u -> page %u\n", l, fal_map && l < MAX_L ? fal_map[l] : 0);
		return CMD_RET_SUCCESS;
	}
	return CMD_RET_USAGE;
}

U_BOOT_CMD(fal, 4, 0, do_fal,
	   "read-only WinCE \\NANDFlash volume (Mesada FAL)",
	   "scan             - scan the FAL zone (blocks 210..4095), register 'fal 0' (fatls/fatload)\n"
	   "fal scan <b0> <b1> - scan blocks b0..b1-1 only (no device)\n"
	   "fal sector <L>     - physical page of FAL sector L");
