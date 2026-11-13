/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * FTL for the Mesada FAL volume (\NANDFlash, blocks 360..4095), write side. Pure C, no U-Boot dependencies:
 * the NAND is reached through callbacks, so the same code is unit-tested on the host against tools/fal_model.py
 * (tools/tests/test_fal_ftl.py). Format and protocol: fal_mesada.md, section "F0 – model FAL potwierdzony".
 */
#ifndef FAL_FTL_H
#define FAL_FTL_H

typedef unsigned char ftl_u8;
typedef unsigned short ftl_u16;
typedef unsigned int ftl_u32;
typedef unsigned long long ftl_u64;

#define FTL_PAGE_SIZE	2112
#define FTL_PAGES	128
#define FTL_SPB		64		/* FAL sectors (4096 B = 2 pages) per block */
#define FTL_HOT		640		/* logical sectors below this are sector-mapped */

struct ftl_io {
	void *ctx;
	/* spare area (64 B) of a page, raw (no ECC); 0 on success */
	int (*read_spare)(void *ctx, ftl_u32 row, ftl_u8 *spare);
	/* a whole page raw (2112 B) */
	int (*read_raw)(void *ctx, ftl_u32 row, ftl_u8 *page);
	/* 4096 B of sector data (two pages, ECC corrected); 0 on success */
	int (*read_sector)(void *ctx, ftl_u32 row, ftl_u8 *buf);
	/* program a raw 2112 B image (bits only go 1 -> 0); 0 on success, nonzero = program failure or power loss */
	int (*prog)(void *ctx, ftl_u32 row, const ftl_u8 *page);
	/* erase a block; 0 on success */
	int (*erase)(void *ctx, ftl_u32 blk);
};

struct ftl;

/* first/last: physical block range of the FAL volume; sectors: number of logical sectors of the volume (+2 stub sectors) */
struct ftl *ftl_open(const struct ftl_io *io, ftl_u32 first, ftl_u32 last, ftl_u32 sectors, int fix_duplicates);
void ftl_close(struct ftl *f);
/* read logical sector L (4096 B); unmapped sectors read as zeros. 0 on success */
int ftl_read(struct ftl *f, ftl_u32 L, ftl_u8 *buf);
/* write logical sector L; 0 on success, negative on error (-2 = volume full) */
int ftl_write(struct ftl *f, ftl_u32 L, const ftl_u8 *buf);
/* write buffer for one logical block of the block-mapped zone (see fal_ftl.c); wb_enable(f, 0) flushes. 0 on success */
int ftl_wb_enable(struct ftl *f, int on);
int ftl_flush(struct ftl *f);
/* physical sector id (block * 64 + sector) of logical sector L, or -1 when unmapped */
long ftl_phys(const struct ftl *f, ftl_u32 L);
/* statistics: free/dirty/bad/hot blocks, mapped sectors */
void ftl_stats(const struct ftl *f, ftl_u32 *nfree, ftl_u32 *ndirty, ftl_u32 *nbad, ftl_u32 *nhot, ftl_u32 *nmapped);

/* exported for tests */
void ftl_build_page(const ftl_u8 *data2048, const ftl_u8 *info8, int slot, ftl_u8 *page);
ftl_u32 ftl_hamming_encode(ftl_u32 L);
ftl_u32 ftl_hamming_decode(ftl_u32 w);
void ftl_bch_parity(const ftl_u8 *data512, ftl_u8 *out7);

#endif
