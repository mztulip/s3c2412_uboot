// SPDX-License-Identifier: GPL-2.0+
/*
 * WinCE \NANDFlash volume (Mesada FAL): block device "fal 0" for fatls/fatload/fatwrite on top of the FTL in fal_ftl.c.
 *
 * Layout (reverse-engineered, see fal_mesada.md in the project root):
 *  - the volume is the second FAL instance, NAND blocks 360..4095 (blocks 210..359 are another volume, "\Mesada");
 *  - a FAL sector is 4096 B = two pages (even page + next); SECTOR_INFO in the spare of the even page (two slots);
 *  - sectors < 640 are sector-mapped (log blocks), the rest block-mapped; the TFAT32 volume sector s = FAL sector s + 2.
 *
 * "fal scan" mounts read-only (nothing is written, not even the stale-copy marks WinCE would set); "fal rw" remounts
 * writable (marks stale copies, enables writes through the block device). The FTL programs the NAND with raw page
 * commands inside [fal_first, fal_last] only; everything else is refused here.
 */

#include <config.h>
#include <blk.h>
#include <command.h>
#include <dm.h>
#include <dm/device.h>
#include <dm/lists.h>
#include <dm/root.h>
#include <fs.h>
#include <fat.h>
#include <log.h>
#include <malloc.h>
#include <u-boot/crc.h>
#include <nand.h>
#include <part.h>
#include <stdio.h>
#include <time.h>
#include <watchdog.h>
#include <asm/unaligned.h>
#include <linux/mtd/mtd.h>
#include <linux/mtd/rawnand.h>
#include "fal_ftl.h"

#define FAL_FIRST_BLOCK		360
#define FAL_LAST_BLOCK		4095
#define PAGES_PER_BLOCK		128
#define FAL_SEC_SIZE		4096
#define FAL_VOL_OFFSET		2	/* FAT volume sector 0 = FAL sector 2 */
#define MAX_L			(1 << 18)	/* 262144 > 234302 + 2: 1 MiB table */

static struct ftl *fal;
static struct udevice *fal_bdev;
static uint fal_first = FAL_FIRST_BLOCK, fal_last = FAL_LAST_BLOCK;
static int fal_writable;

static struct mtd_info *fal_mtd(void)
{
	return get_nand_dev_by_index(0);
}

/* ---- NAND access for the FTL: raw commands, no bad-block table (the FTL keeps its own marks) ------------------- */
static int io_read_spare(void *ctx, ftl_u32 row, ftl_u8 *spare)
{
	struct mtd_info *mtd = ctx;
	struct nand_chip *chip = mtd_to_nand(mtd);

	chip->cmdfunc(mtd, NAND_CMD_READOOB, 0, row);
	chip->read_buf(mtd, spare, 64);
	return 0;
}

static int fal_dbg;	/* 'fal debug 1': trace block I/O and every failed NAND operation */

static int io_read_raw(void *ctx, ftl_u32 row, ftl_u8 *page)
{
	struct mtd_info *mtd = ctx;
	struct nand_chip *chip = mtd_to_nand(mtd);

	chip->cmdfunc(mtd, NAND_CMD_READ0, 0, row);
	chip->read_buf(mtd, page, FTL_PAGE_SIZE);
	return 0;
}

static int io_read_sector(void *ctx, ftl_u32 row, ftl_u8 *buf)
{
	struct mtd_info *mtd = ctx;
	size_t retlen;
	int ret = mtd_read(mtd, (loff_t)row * mtd->writesize, FAL_SEC_SIZE, &retlen, buf);

	if (ret < 0 && ret != -EUCLEAN)
		printf("fal: NAND read row %u failed (%d)\n", row, ret);
	else if (ret == -EUCLEAN && fal_dbg)
		printf("fal: NAND read row %u: bitflips corrected\n", row);
	return (ret < 0 && ret != -EUCLEAN) ? ret : 0;
}

static int io_prog(void *ctx, ftl_u32 row, const ftl_u8 *page)
{
	struct mtd_info *mtd = ctx;
	struct nand_chip *chip = mtd_to_nand(mtd);
	int status;

	if (!fal_writable || row / PAGES_PER_BLOCK < fal_first || row / PAGES_PER_BLOCK > fal_last)
		return -EPERM;
	chip->cmdfunc(mtd, NAND_CMD_SEQIN, 0x00, row);
	chip->write_buf(mtd, page, FTL_PAGE_SIZE);
	chip->cmdfunc(mtd, NAND_CMD_PAGEPROG, -1, -1);
	status = chip->waitfunc(mtd, chip);
	if ((status & NAND_STATUS_FAIL) || fal_dbg)
		printf("fal: prog row %u (blk %u page %u) status %#x%s\n", row, row / PAGES_PER_BLOCK, row % PAGES_PER_BLOCK,
		       status, (status & NAND_STATUS_FAIL) ? " FAIL" : "");
	return (status & NAND_STATUS_FAIL) ? -EIO : 0;
}

static int io_erase(void *ctx, ftl_u32 blk)
{
	struct mtd_info *mtd = ctx;
	struct nand_chip *chip = mtd_to_nand(mtd);
	int status;

	if (!fal_writable || blk < fal_first || blk > fal_last)
		return -EPERM;
	chip->cmdfunc(mtd, NAND_CMD_ERASE1, -1, blk * PAGES_PER_BLOCK);
	chip->cmdfunc(mtd, NAND_CMD_ERASE2, -1, -1);
	status = chip->waitfunc(mtd, chip);
	if ((status & NAND_STATUS_FAIL) || fal_dbg)
		printf("fal: erase blk %u status %#x%s\n", blk, status, (status & NAND_STATUS_FAIL) ? " FAIL" : "");
	return (status & NAND_STATUS_FAIL) ? -EIO : 0;
}

static int fal_mount(int rw)
{
	struct mtd_info *mtd = fal_mtd();
	struct ftl_io io;
	ulong t0 = get_timer(0);
	ftl_u32 nfree, ndirty, nbad, nhot, nmapped;

	if (!mtd)
		return -ENODEV;
	if (fal) {
		ftl_close(fal);
		fal = NULL;
	}
	io.ctx = mtd;
	io.read_spare = io_read_spare;
	io.read_raw = io_read_raw;
	io.read_sector = io_read_sector;
	io.prog = io_prog;
	io.erase = io_erase;
	fal_writable = rw;
	fal = ftl_open(&io, fal_first, fal_last, MAX_L, rw);
	if (!fal) {
		printf("fal: mount failed\n");
		return -EIO;
	}
	ftl_stats(fal, &nfree, &ndirty, &nbad, &nhot, &nmapped);
	printf("fal: %s, blocks %u..%u: %u free, %u dirty, %u bad, %u sector-mapped, %u sectors mapped, %lu ms\n",
	       rw ? "mounted read-write" : "mounted read-only", fal_first, fal_last, nfree, ndirty, nbad, nhot,
	       nmapped, get_timer(t0));
	return 0;
}

static ulong fal_blk_read(struct udevice *dev, lbaint_t start, lbaint_t blkcnt, void *buffer)
{
	u8 *dst = buffer;
	lbaint_t i;

	for (i = 0; i < blkcnt; i++, dst += FAL_SEC_SIZE) {
		u32 l = start + i + FAL_VOL_OFFSET;
		int rd = ftl_read(fal, l, dst);

		if (fal_dbg)
			printf("fal: rd %llu ret %d crc %08x\n", (u64)(start + i), rd, crc32(0, dst, FAL_SEC_SIZE));
		if (rd) {
			printf("fal: read of sector %llu failed\n", (u64)(start + i));
			return i;
		}
		/* TFAT32 boot sector: show it as plain FAT32 (U-Boot's FAT code checks the type string) */
		if (l == FAL_VOL_OFFSET && !memcmp(dst + 82, "TFAT32", 6))
			memcpy(dst + 82, "FAT32 ", 6);
	}
	return blkcnt;
}

static ulong fal_blk_write(struct udevice *dev, lbaint_t start, lbaint_t blkcnt, const void *buffer)
{
	const u8 *src = buffer;
	u8 tmp[FAL_SEC_SIZE];
	lbaint_t i;

	if (!fal_writable) {
		printf("fal: mounted read-only (use 'fal rw')\n");
		return 0;
	}
	if (fal_dbg)
		printf("fal: blk write sector %llu x%llu\n", (u64)start, (u64)blkcnt);
	for (i = 0; i < blkcnt; i++, src += FAL_SEC_SIZE) {
		u32 l = start + i + FAL_VOL_OFFSET;
		const u8 *p = src;

		if (l == FAL_VOL_OFFSET && !memcmp(src + 82, "FAT32 ", 6)) {	/* keep the TFAT32 label of the boot sector */
			memcpy(tmp, src, FAL_SEC_SIZE);
			memcpy(tmp + 82, "TFAT32", 6);
			p = tmp;
		}
		int wr = ftl_write(fal, l, p);

		if (fal_dbg)
			printf("fal: wr %llu ret %d crc %08x\n", (u64)(start + i), wr, crc32(0, p, FAL_SEC_SIZE));

		if (wr) {
			printf("fal: write of sector %llu (L %u) failed: %d\n", (u64)(start + i), l, wr);
			return i;
		}
	}
	return blkcnt;
}

static const struct blk_ops fal_blk_ops = {
	.read	= fal_blk_read,
	.write	= fal_blk_write,
};

U_BOOT_DRIVER(fbfal_blk) = {
	.name	= "fbfal_blk",
	.id	= UCLASS_BLK,
	.ops	= &fal_blk_ops,
};

static int fal_register(void)
{
	u8 boot[FAL_SEC_SIZE];
	lbaint_t total;
	int ret;

	if (fal_bdev)
		return 0;
	if (ftl_phys(fal, FAL_VOL_OFFSET) < 0) {
		printf("fal: no boot sector (FAL sector %d) in the map\n", FAL_VOL_OFFSET);
		return -ENOENT;
	}
	if (ftl_read(fal, FAL_VOL_OFFSET, boot)) {
		printf("fal: boot sector read failed\n");
		return -EIO;
	}
	if (boot[510] != 0x55 || boot[511] != 0xAA) {
		printf("fal: boot sector has no 55AA signature\n");
		return -EINVAL;
	}
	total = get_unaligned_le32(boot + 32);
	if (!total)
		total = get_unaligned_le16(boot + 19);

	ret = blk_create_devicef(dm_root(), "fbfal_blk", "blk", UCLASS_ROOT, -1, FAL_SEC_SIZE, total, &fal_bdev);
	if (ret) {
		printf("fal: blk_create_devicef failed: %d\n", ret);
		return ret;
	}
	{
		struct blk_desc *desc = dev_get_uclass_plat(fal_bdev);

		desc->type = DEV_TYPE_HARDDISK;
		strcpy(desc->vendor, "WinCE");
		strcpy(desc->product, "NANDFlash");
		strcpy(desc->revision, "FAL");
	}
	ret = blk_probe_or_unbind(fal_bdev);
	if (ret) {
		printf("fal: blk probe failed: %d\n", ret);
		fal_bdev = NULL;
	}
	if (!ret)
		printf("fal: volume registered as 'fal 0' (%u sectors of %d B), use fatls/fatload/fatwrite fal 0 ...\n",
		       (uint)total, FAL_SEC_SIZE);
	return ret;
}

/*
 * fal put <addr> <len> <path>: crash-safe replacement of a file.
 * Order of writes (the only ordering the FAT code gives us for a NEW file): data clusters -> FAT sectors -> directory entry last.
 * So the new content is written under a temporary name (<path>.fbtmp), which exists for the volume only once its data and FAT chain are
 * complete, and is then renamed over <path>: one directory update switches the name to the new chain; the old chain is freed afterwards.
 * Power loss before the switch leaves the old file untouched (plus orphaned clusters); after it the new file is complete.
 * Plain `fatwrite` onto an existing file overwrites its clusters in place and is NOT safe.
 */
static int fal_put(ulong addr, loff_t len, const char *path)
{
	char tmp[256];
	loff_t act = 0;
	int ret;

	if (!fal_writable) {
		printf("fal: mounted read-only (use 'fal rw')\n");
		return -EPERM;
	}
	if (strlen(path) + 8 > sizeof(tmp))
		return -ENAMETOOLONG;
	snprintf(tmp, sizeof(tmp), "%s.fbtmp", path);
	/* every fs_*() call closes the filesystem again, so select the device before each one */
	if (fs_set_blk_dev("fal", "0:0", FS_TYPE_FAT))
		return -ENODEV;
	if (fs_exists(tmp)) {
		/*
		 * Recovery of an interrupted put. If the name still shares its cluster chain with the target (power was lost right after
		 * the rename switched the target), drop only the name: freeing the chain would destroy the target. Otherwise the
		 * temporary file is a complete but never renamed copy: remove it with its chain.
		 */
		unsigned int tstart = 0, pstart = 0;

		if (fs_set_blk_dev("fal", "0:0", FS_TYPE_FAT))
			return -ENODEV;
		ret = fat_file_start_cluster(tmp, &tstart);
		if (!ret && !fat_file_start_cluster(path, &pstart) && pstart == tstart && tstart)
			ret = fat_unlink_name_only(tmp);
		else if (!ret)
			ret = fat_unlink(tmp);
		if (ret) {
			printf("fal: cannot clean up the stale temporary file %s (%d)\n", tmp, ret);
			return ret ? ret : -EIO;
		}
		printf("fal: removed the stale temporary file %s of an interrupted put\n", tmp);
	}
	if (fs_set_blk_dev("fal", "0:0", FS_TYPE_FAT))
		return -ENODEV;
	/*
	 * Write buffer on while the data is written: clusters are 4 KiB, and an overwritten, already mapped sector costs a whole block
	 * copy without it (a 9.6 MB file burnt ~2200 free blocks, 480 s). The file is invisible until the rename; flushed before it.
	 */
	ftl_wb_enable(fal, 1);
	ret = fs_write(tmp, addr, 0, len, &act);
	if (ftl_wb_enable(fal, 0) && !ret)
		ret = -EIO;
	if (ret || act != len) {
		printf("fal: writing %s failed (%d, %lld of %lld bytes)\n", tmp, ret, act, len);
		return ret ? ret : -EIO;
	}
	if (fs_set_blk_dev("fal", "0:0", FS_TYPE_FAT))
		return -ENODEV;
	ret = fs_rename(tmp, path);
	if (ret) {
		printf("fal: rename %s -> %s failed (%d)\n", tmp, path, ret);
		return ret;
	}
	printf("FALPUT OK %lld bytes -> %s\n", len, path);
	return 0;
}

static int do_fal(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	if (argc >= 2 && (!strcmp(argv[1], "scan") || !strcmp(argv[1], "rw"))) {
		int rw = !strcmp(argv[1], "rw");

		if (argc >= 4) {
			fal_first = simple_strtoul(argv[2], NULL, 0);
			fal_last = simple_strtoul(argv[3], NULL, 0);
		}
		if (fal_mount(rw))
			return CMD_RET_FAILURE;
		if (fal_register())
			return CMD_RET_FAILURE;
		return CMD_RET_SUCCESS;
	}
	if (argc == 3 && !strcmp(argv[1], "debug")) {
		fal_dbg = simple_strtoul(argv[2], NULL, 0);
		return CMD_RET_SUCCESS;
	}
	if (argc == 2 && !strcmp(argv[1], "status")) {
		printf("fal: %s\n", !fal ? "not mounted" : fal_writable ? "mounted read-write" : "mounted read-only");
		return CMD_RET_SUCCESS;
	}
	if (argc == 5 && !strcmp(argv[1], "put"))
		return fal_put(simple_strtoul(argv[2], NULL, 16), simple_strtoull(argv[3], NULL, 16), argv[4]) ?
		       CMD_RET_FAILURE : CMD_RET_SUCCESS;
	if (argc >= 3 && !strcmp(argv[1], "sector")) {	/* fal sector <L> : physical sector (block*64+s) of a logical sector */
		u32 l = simple_strtoul(argv[2], NULL, 0);
		long id = fal ? ftl_phys(fal, l) : -1;

		if (id < 0)
			printf("L %u -> unmapped\n", l);
		else
			printf("L %u -> block %ld sector %ld (page %ld)\n", l, id / 64, id % 64, (id / 64) * 128 + 2 * (id % 64));
		return CMD_RET_SUCCESS;
	}
	return CMD_RET_USAGE;
}

U_BOOT_CMD(fal, 5, 0, do_fal,
	   "WinCE \\NANDFlash volume (Mesada FAL, blocks 360..4095)",
	   "scan [<b0> <b1>]  - mount read-only, register 'fal 0' (fatls/fatload)\n"
	   "fal rw [<b0> <b1>] - mount read-write (marks stale copies like WinCE), enables writes (fatwrite)\n"
	   "fal put <addr> <len> <path> - crash-safe file replace (temporary name, then rename)\n"
	   "fal debug <0|1>   - trace block writes and NAND programs\n"
	   "fal status         - not mounted / mounted read-only / mounted read-write\n"
	   "fal sector <L>     - physical location of FAL sector L");
