// SPDX-License-Identifier: GPL-2.0+
/*
 * fast image path PC -> RAM -> NAND (plan_zapis_nand.md, M5).
 *   rxbin <addr> <len>        raw bytes over the ACM console straight into RAM (no per-block acks), then crc32
 *   fbwrite <addr> <len> <blk> erase+write+verify per block from <blk> on (own zone only), bad blocks skipped/marked
 */
#include <config.h>
#include <command.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <vsprintf.h>
#include <u-boot/crc.h>
#include <u-boot/md5.h>
#include <malloc.h>
#include <linux/mtd/mtd.h>
#include <nand.h>
#include <fbnand.h>
#include <fbrx.h>
#include <watchdog.h>

#define RX_IDLE_MS	10000
#define CHUNKSZ_MD5	65536

static int do_rxbin(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	ulong addr, len, t_last;
	size_t got = 0, last = 0, extra;
	ulong t0;

	if (argc != 3)
		return CMD_RET_USAGE;
	addr = hextoul(argv[1], NULL);
	len = hextoul(argv[2], NULL);
	if (acm_rx_sink_start((void *)addr, len)) {
		puts("rxbin: no USB console\n");
		return CMD_RET_FAILURE;
	}
	printf("RXBIN READY %lx %lx\n", addr, len);
	t0 = t_last = get_timer(0);
	while (got < len) {
		got = acm_rx_sink_poll();
		if (got != last) {
			last = got;
			t_last = get_timer(0);
		} else if (get_timer(t_last) > RX_IDLE_MS) {
			break;
		}
		schedule();
	}
	got = acm_rx_sink_stop(&extra);
	printf("\nRXBIN got=%zu extra=%zu crc32=%08x ms=%lu\n", got, extra,
	       crc32(0, (void *)addr, got), get_timer(t0));
	return got == len ? CMD_RET_SUCCESS : CMD_RET_FAILURE;
}

U_BOOT_CMD(rxbin, 3, 0, do_rxbin, "receive raw bytes over the USB console into RAM",
	   "<addr> <len> - prints 'RXBIN READY', then takes exactly <len> raw bytes; 'RXBIN got=.. crc32=..' at the end");

static int do_fbwrite(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	struct mtd_info *mtd = get_nand_dev_by_index(0);
	ulong addr, len, blk, chunk_kb = 1024, nblk, done = 0, n = 0;
	size_t chunk, span, total = 0;
	loff_t off;
	u8 *rb;
	u8 sum[16];
	int ret, i;

	if (argc < 4 || argc > 5)
		return CMD_RET_USAGE;
	if (!mtd) {
		puts("no NAND\n");
		return CMD_RET_FAILURE;
	}
	addr = hextoul(argv[1], NULL);
	len = hextoul(argv[2], NULL);
	blk = dectoul(argv[3], NULL);
	if (argc == 5)
		chunk_kb = dectoul(argv[4], NULL);
	chunk = chunk_kb << 10;
	if (!chunk || (chunk & (mtd->erasesize - 1))) {
		puts("chunk must be a multiple of 256 KiB\n");
		return CMD_RET_FAILURE;
	}
	off = (loff_t)blk * mtd->erasesize;
	if (fbnand_check_write("fbwrite", off, len))
		return CMD_RET_FAILURE;
	rb = malloc(chunk);
	if (!rb) {
		puts("fbwrite: no memory for the read-back buffer\n");
		return CMD_RET_FAILURE;
	}
	while (done < len) {
		size_t size = min_t(ulong, chunk, len - done);
		size_t rsize = size;
		ulong first = (ulong)(off >> 18);

		span = 0;
		ret = nand_write_skip_bad(mtd, off, &size, &span, mtd->size - off,
					  (u_char *)addr + done, WITH_SAFE_WRITE | WITH_WR_VERIFY);
		if (!ret)
			ret = nand_read_skip_bad(mtd, off, &rsize, NULL, mtd->size - off, rb);
		if (ret) {
			printf("FBWRITE ERROR %d at chunk %lu (blk %lu, offset %lu)\n", ret, n, first, done);
			free(rb);
			return CMD_RET_FAILURE;
		}
		md5_wd(rb, rsize, sum, CHUNKSZ_MD5);
		printf("CHUNK %lu blk=%lu len=%zu md5=", n, first, rsize);
		for (i = 0; i < 16; i++)
			printf("%02x", sum[i]);
		putc('\n');
		off += span;
		done += rsize;
		total += span;
		n++;
		schedule();
	}
	free(rb);
	nblk = (total + mtd->erasesize - 1) >> 18;	/* erase block = 256 KiB */
	printf("FBWRITE OK first=%lu next=%lu blocks=%lu chunks=%lu crc32=%08x\n", blk, blk + nblk, nblk, n,
	       crc32(0, (void *)addr, len));
	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(fbwrite, 5, 0, do_fbwrite, "RAM -> NAND own zone (erase+write+verify per block)",
	   "<addr> <len> <block> [chunk_kb=1024] - per chunk: write, read back, print md5 (host compares); bad blocks are skipped; failing blocks are marked bad and skipped");
