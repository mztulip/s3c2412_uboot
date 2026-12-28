// SPDX-License-Identifier: GPL-2.0+
/*
 * FTL of the Mesada FAL volume (write side) - mirror of tools/fal_model.py (class FalWriter).
 * Keep the two in step: tools/tests/test_fal_ftl.py drives both with the same operations and compares the NAND byte for byte.
 */
#ifdef FTL_HOST
#include <stdlib.h>
#include <string.h>
#else
#include <config.h>
#include <malloc.h>
#include <string.h>
#endif
#include "fal_ftl.h"

#define ST_INPROGRESS		0xFFF8
#define ST_BLOCK_MAPPED		0xFFC0
#define ST_SECTOR_MAPPED	0xFE00
#define ST_DIRTY_SECTOR		0x0FFF
#define ST_DIRTY_BLOCK		0xF1FF
#define ST_COMPLETE_FIRST	0xFFC7
#define RESERVE			6
#define NOBLK			0xFFFFFFFFu

enum { K_FREE, K_DIRTY, K_BAD, K_ERR, K_DATA, K_HOT };
enum { BK_BAD, BK_DIRTY, BK_FREE, BK_BLOCK, BK_SECTOR, BK_ERROR };

struct info {
	ftl_u32 addr;
	ftl_u8 b4, b5;
	ftl_u16 st;
};

struct ftl {
	struct ftl_io io;
	ftl_u32 first, last, nL;
	ftl_u8 *kind;			/* per block */
	ftl_u8 *nfree;			/* per block: first free sector, 0xFF = not computed yet */
	ftl_u32 *blkmap;		/* logical block -> physical block, NOBLK = none */
	ftl_u32 *l2p;			/* logical sector -> physical sector id + 1 (0 = unmapped) */
	ftl_u32 hot_open;
	ftl_u32 nfreeb;
	ftl_u32 *smarks, nsmarks, capsmarks;	/* old copies of hot sectors (blk*64+s) */
	ftl_u32 *bmarks, nbmarks, capbmarks;	/* old data blocks */
	int wb_on;			/* write buffer for one logical block of the block-mapped zone (see ftl_wb_enable) */
	ftl_u32 wb_lb;			/* logical block held in the buffer, NOBLK = empty */
	ftl_u64 wb_mask;		/* sectors (index in the block) present in wb_buf */
	ftl_u8 *wb_buf;			/* FTL_SPB * 4096 B */
};

/* ---- BCH(8 x 512 B, t=4) parity, bit-exact with emulator/mlcecc.py --------------------------------- */
#define GPOLY	0x3CF650C4FC8BFDULL
#define MASK53	((1ULL << 53) - 1)
static ftl_u64 bch_tab[256];
static int bch_ready;

static void bch_init(void)
{
	int i, j;

	for (i = 0; i < 256; i++) {
		ftl_u64 r = (ftl_u64)i << (53 - 8);

		for (j = 0; j < 8; j++) {
			r = ((r >> 52) & 1) ? ((r << 1) ^ GPOLY) : (r << 1);
			r &= (1ULL << 54) - 1;
		}
		bch_tab[i] = r & MASK53;
	}
	bch_ready = 1;
}

void ftl_bch_parity(const ftl_u8 *d, ftl_u8 *out7)
{
	ftl_u64 r = 0, v;
	int i;

	if (!bch_ready)
		bch_init();
	for (i = 0; i < 512; i++)
		r = ((r << 8) & MASK53) ^ bch_tab[((r >> 45) ^ d[i]) & 0xFF];
	v = r << 3;
	for (i = 0; i < 7; i++)
		out7[i] = (ftl_u8)(v >> (8 * (6 - i)));
}

void ftl_build_page(const ftl_u8 *data, const ftl_u8 *info8, int slot, ftl_u8 *page)
{
	ftl_u8 *sp = page + 2048;
	ftl_u8 tmp[512];
	int k;

	memcpy(page, data, 2048);
	memset(sp, 0xFF, 64);
	for (k = 0; k < 4; k++) {
		ftl_bch_parity(data + 512 * k, sp + 8 + 8 * k);
		sp[15 + 8 * k] = 0;
	}
	memcpy(tmp, sp + 8, 32);
	memset(tmp + 32, 0xFF, 480);
	ftl_bch_parity(tmp, sp + 40);
	sp[47] = 0;
	if (info8)
		memcpy(sp + (slot ? 48 : 0), info8, 8);
}

/* ---- Hamming coded logical address ---------------------------------------------------------------- */
static const ftl_u32 hmask[5] = { 0xAAAAAAAA, 0xCCCCCCCC, 0xF0F0F0F0, 0xFF00FF00, 0xFFFF0000 };

static int popcnt(ftl_u32 x)
{
	int n = 0;

	while (x) {
		x &= x - 1;
		n++;
	}
	return n;
}

static int par32(ftl_u32 x)
{
	return popcnt(x) & 1;
}

ftl_u32 ftl_hamming_encode(ftl_u32 L)
{
	ftl_u32 v = (L & 1) << 3;
	int j;

	v |= ((L >> 1) & 7) << 5;
	v |= ((L >> 4) & 0x7F) << 9;
	v |= ((L >> 11) & 0x7FFF) << 17;
	for (j = 0; j < 5; j++)
		if (par32(hmask[j] & v))
			v |= 1u << (1 << j);
	return v;
}

ftl_u32 ftl_hamming_decode(ftl_u32 w)
{
	ftl_u32 syn = 0;
	int j;

	for (j = 0; j < 5; j++)
		syn |= (ftl_u32)par32(hmask[j] & w) << j;
	if (syn)
		w ^= 1u << syn;
	return ((w >> 3) & 1) | (((w >> 5) & 7) << 1) | (((w >> 9) & 0x7F) << 4) | (((w >> 17) & 0x7FFF) << 11);
}

#define PC(x) popcnt((ftl_u32)(x))

static void make_info(ftl_u8 *o, int has_addr, ftl_u32 L, ftl_u16 st)
{
	ftl_u32 a = has_addr ? ftl_hamming_encode(L) : 0xFFFFFFFFu;

	o[0] = (ftl_u8)a; o[1] = (ftl_u8)(a >> 8); o[2] = (ftl_u8)(a >> 16); o[3] = (ftl_u8)(a >> 24);
	o[4] = 0xFF; o[5] = 0xFF;
	o[6] = (ftl_u8)st; o[7] = (ftl_u8)(st >> 8);
}

/* all-0xFF image with only the info slot filled: an "info-only" program */
static void info_page(ftl_u8 *page, const ftl_u8 *info8, int slot)
{
	memset(page, 0xFF, FTL_PAGE_SIZE);
	memcpy(page + 2048 + (slot ? 48 : 0), info8, 8);
}

/* The info slot of sector s is fixed by the FMD (nav2: every block): slot 1 for even sectors except 0 and for sector 63, slot 0 otherwise.
 * The FMD reads only this slot. */
static int slot_for(int s)
{
	return (((s & 1) == 0 && s > 0) || s == 63) ? 1 : 0;
}

/* ---- NAND helpers ---------------------------------------------------------------------------------- */
static int is_ff(const ftl_u8 *p, int n)
{
	while (n--)
		if (*p++ != 0xFF)
			return 0;
	return 1;
}

static int get_info(struct ftl *f, ftl_u32 blk, int sector, struct info *o)
{
	ftl_u8 sp[64];
	const ftl_u8 *m;

	if (f->io.read_spare(f->io.ctx, blk * FTL_PAGES + 2 * sector, sp))
		return -1;
	m = sp + 48 * slot_for(sector);
	o->addr = m[0] | (m[1] << 8) | (m[2] << 16) | ((ftl_u32)m[3] << 24);
	o->b4 = m[4];
	o->b5 = m[5];
	o->st = m[6] | (m[7] << 8);
	if (sector == 0) {		/* rule R: completion / block-dirty of the first sector live in sector 2 */
		ftl_u8 s2[64];
		int k;

		if (f->io.read_spare(f->io.ctx, blk * FTL_PAGES + 4, s2))
			return -1;
		for (k = 0; k < 2; k++) {
			const ftl_u8 *a = s2 + (k ? 48 : 0), *b = s2 + (k ? 0 : 48);

			if (is_ff(a, 4) && !is_ff(a, 8) && !is_ff(b, 4))
				o->st &= a[6] | (a[7] << 8);
		}
	}
	return 0;
}

static int block_kind(const struct info *i)
{
	ftl_u16 st = i->st;

	if (i->b5 == 0 || PC(i->b5) < 4 || !(i->b4 & 1))
		return BK_BAD;
	if (PC(st & 0xE00) < 2)
		return BK_DIRTY;
	if (PC(st & 7) < 2 && PC(st & 0x38) > 1)
		return BK_DIRTY;
	if (st == 0xFFFF)
		return BK_FREE;
	if (PC(st & 0x1C0) > 1) {
		if (PC(st & 0xE00) > 1 && !(PC(st & 7) < 2 && PC(st & 0x38) > 1))
			return BK_BLOCK;
		return BK_ERROR;
	}
	return BK_SECTOR;
}

/* 0 dirty, 1 free, 2 valid */
static int sector_state(const struct info *i)
{
	ftl_u16 st = i->st;

	if (PC(st & 0xF000) < 3)
		return 0;
	if (PC(st & 7) < 2 && PC(st & 0x38) > 1)
		return 0;
	if (st == 0xFFFF)
		return 1;
	return 2;
}

static int add_mark(ftl_u32 **arr, ftl_u32 *n, ftl_u32 *cap, ftl_u32 v)
{
	if (*n == *cap) {
		ftl_u32 nc = *cap ? *cap * 2 : 256;
		ftl_u32 *p = malloc(nc * sizeof(ftl_u32));

		if (!p)
			return -1;
		if (*arr) {
			memcpy(p, *arr, *n * sizeof(ftl_u32));
			free(*arr);
		}
		*arr = p;
		*cap = nc;
	}
	(*arr)[(*n)++] = v;
	return 0;
}

/* ---- scan (BuildupMappingInfo) ----------------------------------------------------------------------- */
static int scan(struct ftl *f)
{
	ftl_u32 blk, lb, L, i;
	int s;

	memset(f->kind, K_ERR, f->last + 1);
	memset(f->nfree, 0xFF, f->last + 1);
	for (lb = 0; lb <= (f->nL >> 6); lb++)
		f->blkmap[lb] = NOBLK;
	memset(f->l2p, 0, f->nL * sizeof(ftl_u32));
	f->nsmarks = f->nbmarks = 0;
	f->nfreeb = 0;
	for (blk = f->first; blk <= f->last; blk++) {
		struct info in;

		if (get_info(f, blk, 0, &in))
			return -1;
		switch (block_kind(&in)) {
		case BK_BAD:
			f->kind[blk] = K_BAD;
			break;
		case BK_DIRTY:
			f->kind[blk] = K_DIRTY;
			break;
		case BK_FREE:
			f->kind[blk] = K_FREE;
			f->nfreeb++;
			break;
		case BK_ERROR:
			f->kind[blk] = K_ERR;
			break;
		case BK_BLOCK:
			L = ftl_hamming_decode(in.addr);
			lb = L >> 6;
			if (lb > (f->nL >> 6)) {
				f->kind[blk] = K_ERR;
				break;
			}
			if (f->blkmap[lb] != NOBLK && f->blkmap[lb] != blk &&
			    add_mark(&f->bmarks, &f->nbmarks, &f->capbmarks, f->blkmap[lb]))
				return -1;
			f->blkmap[lb] = blk;
			f->kind[blk] = K_DATA;
			break;
		default:	/* BK_SECTOR */
			L = ftl_hamming_decode(in.addr);
			if (L >= FTL_HOT) {
				f->kind[blk] = K_ERR;
				break;
			}
			f->kind[blk] = K_HOT;
			for (s = 0; s < FTL_SPB; s++) {
				struct info si;

				if (get_info(f, blk, s, &si))
					return -1;
				if (sector_state(&si) != 2)
					continue;
				L = ftl_hamming_decode(si.addr);
				if (L >= FTL_HOT)
					continue;
				if (f->l2p[L] && add_mark(&f->smarks, &f->nsmarks, &f->capsmarks, f->l2p[L] - 1))
					return -1;
				f->l2p[L] = blk * FTL_SPB + s + 1;
			}
			break;
		}
	}
	/* positions inside the winning data blocks */
	for (lb = 0; lb <= (f->nL >> 6); lb++) {
		blk = f->blkmap[lb];
		if (blk == NOBLK)
			continue;
		for (s = 0; s < FTL_SPB; s++) {
			struct info si;

			if (get_info(f, blk, s, &si))
				return -1;
			if (sector_state(&si) != 2 || si.addr == 0xFFFFFFFFu)
				continue;
			L = ftl_hamming_decode(si.addr);
			if (L >= FTL_HOT && L < f->nL && (L >> 6) == lb && !f->l2p[L])
				f->l2p[L] = blk * FTL_SPB + s + 1;
		}
	}
	(void)i;
	return 0;
}

static int prog(struct ftl *f, ftl_u32 row, const ftl_u8 *page)
{
	return f->io.prog(f->io.ctx, row, page);
}

static int mark_sector_dirty(struct ftl *f, ftl_u32 id)
{
	ftl_u32 row = (id / FTL_SPB) * FTL_PAGES + 2 * (id % FTL_SPB);
	ftl_u8 info[8], page[FTL_PAGE_SIZE];
	int slot = slot_for((int)(id % FTL_SPB));

	make_info(info, 0, 0, ST_DIRTY_SECTOR);
	info_page(page, info, slot);
	return prog(f, row, page);
}

static int mark_block_dirty(struct ftl *f, ftl_u32 blk)
{
	ftl_u32 row = blk * FTL_PAGES + 4;
	ftl_u8 sp[64], info[8], page[FTL_PAGE_SIZE];
	int slot;

	if (f->io.read_spare(f->io.ctx, row, sp))
		return -1;
	if (is_ff(sp, 8) && is_ff(sp + 48, 8)) {
		row = blk * FTL_PAGES;
		slot = slot_for(0);
	} else {
		slot = is_ff(sp, 4) ? 0 : 1;
	}
	make_info(info, 0, 0, ST_DIRTY_BLOCK);
	info_page(page, info, slot);
	if (prog(f, row, page))
		return -1;
	if (f->kind[blk] == K_FREE)
		f->nfreeb--;
	f->kind[blk] = K_DIRTY;
	f->nfree[blk] = 0xFF;
	return 0;
}

static int fix_duplicates(struct ftl *f)
{
	ftl_u32 i, ns = f->nsmarks, nb = f->nbmarks;
	ftl_u32 *sm = NULL, *bm = NULL;
	int ret = 0;

	if (!ns && !nb)
		return 0;
	if (ns) {
		sm = malloc(ns * sizeof(ftl_u32));
		if (!sm)
			return -1;
		memcpy(sm, f->smarks, ns * sizeof(ftl_u32));
	}
	if (nb) {
		bm = malloc(nb * sizeof(ftl_u32));
		if (!bm) {
			free(sm);
			return -1;
		}
		memcpy(bm, f->bmarks, nb * sizeof(ftl_u32));
	}
	for (i = 0; i < ns && !ret; i++)
		ret = mark_sector_dirty(f, sm[i]);
	for (i = 0; i < nb && !ret; i++)
		ret = mark_block_dirty(f, bm[i]);
	free(sm);
	free(bm);
	if (ret)
		return ret;
	return scan(f);
}

/* first sector index whose info is free and whose two pages are really erased (a torn program can leave data without a spare) */
static int first_free(struct ftl *f, ftl_u32 blk)
{
	int s;

	for (s = 0; s < FTL_SPB; s++) {
		struct info in;
		ftl_u8 pg[FTL_PAGE_SIZE];

		if (get_info(f, blk, s, &in))
			return -1;
		if (in.st != 0xFFFF)
			continue;
		if (f->io.read_raw(f->io.ctx, blk * FTL_PAGES + 2 * s, pg))
			return -1;
		if (!is_ff(pg, FTL_PAGE_SIZE))
			continue;
		if (f->io.read_raw(f->io.ctx, blk * FTL_PAGES + 2 * s + 1, pg))
			return -1;
		if (is_ff(pg, FTL_PAGE_SIZE))
			return s;
	}
	return FTL_SPB;
}

static int nfree_of(struct ftl *f, ftl_u32 blk)
{
	if (f->nfree[blk] == 0xFF) {
		int n = first_free(f, blk);

		if (n < 0)
			return -1;
		f->nfree[blk] = (ftl_u8)n;
	}
	return f->nfree[blk];
}

struct ftl *ftl_open(const struct ftl_io *io, ftl_u32 first, ftl_u32 last, ftl_u32 sectors, int fix)
{
	struct ftl *f = calloc(1, sizeof(*f));
	ftl_u32 blk;

	if (!f)
		return NULL;
	f->io = *io;
	f->first = first;
	f->last = last;
	f->nL = sectors;
	f->hot_open = NOBLK;
	f->wb_lb = NOBLK;
	f->kind = malloc(last + 1);
	f->nfree = malloc(last + 1);
	f->blkmap = malloc(((sectors >> 6) + 2) * sizeof(ftl_u32));
	f->l2p = malloc(sectors * sizeof(ftl_u32));
	if (!f->kind || !f->nfree || !f->blkmap || !f->l2p)
		goto fail;
	if (scan(f) || (fix && fix_duplicates(f)))
		goto fail;
	/*
	 * Only reuse an existing open hot block if it sits BELOW the lowest free/dirty block;
	 * otherwise leave hot_open = NOBLK so the first write calls reclaim_low() and opens a
	 * new hot block at the bottom (never appending to a stale high block above WinCE's log).
	 */
	{
		ftl_u32 low_usable = last + 1;

		for (blk = first; blk <= last; blk++) {
			if (f->kind[blk] == K_FREE || f->kind[blk] == K_DIRTY) {
				low_usable = blk;
				break;
			}
		}
		for (blk = first; blk < low_usable; blk++) {
			if (f->kind[blk] != K_HOT)
				continue;
			if (nfree_of(f, blk) < 0)
				goto fail;
			if (f->nfree[blk] < FTL_SPB) {
				f->hot_open = blk;
				break;
			}
		}
	}
	return f;
fail:
	ftl_close(f);
	return NULL;
}

void ftl_close(struct ftl *f)
{
	if (!f)
		return;
	free(f->kind);
	free(f->nfree);
	free(f->blkmap);
	free(f->l2p);
	free(f->smarks);
	free(f->bmarks);
	free(f->wb_buf);
	free(f);
}

void ftl_stats(const struct ftl *f, ftl_u32 *nfree, ftl_u32 *ndirty, ftl_u32 *nbad, ftl_u32 *nhot, ftl_u32 *nmapped)
{
	ftl_u32 b, n[6] = { 0 }, m = 0, L;

	for (b = f->first; b <= f->last; b++)
		n[f->kind[b]]++;
	for (L = 0; L < f->nL; L++)
		m += f->l2p[L] != 0;
	*nfree = n[K_FREE];
	*ndirty = n[K_DIRTY];
	*nbad = n[K_BAD];
	*nhot = n[K_HOT];
	*nmapped = m;
}

long ftl_phys(const struct ftl *f, ftl_u32 L)
{
	return L < f->nL && f->l2p[L] ? (long)f->l2p[L] - 1 : -1;
}

int ftl_flush(struct ftl *f);

int ftl_read(struct ftl *f, ftl_u32 L, ftl_u8 *buf)
{
	ftl_u32 id;

	if (L >= f->nL)
		return -1;
	if (f->wb_lb != NOBLK && ftl_flush(f))
		return -1;
	id = f->l2p[L];
	if (!id) {
		memset(buf, 0, 4096);
		return 0;
	}
	id--;
	return f->io.read_sector(f->io.ctx, (id / FTL_SPB) * FTL_PAGES + 2 * (id % FTL_SPB), buf);
}

/* ---- allocation, garbage collection --------------------------------------------------------------------- */
static int gc(struct ftl *f);

static int mark_bad(struct ftl *f, ftl_u32 blk)
{
	ftl_u8 info[8], page[FTL_PAGE_SIZE];

	make_info(info, 0, 0, 0xFFFF);
	info[5] = 0;						/* bBad = 0 */
	info_page(page, info, 0);
	prog(f, blk * FTL_PAGES, page);				/* errors are ignored: the block is bad anyway */
	memset(page, 0xFF, FTL_PAGE_SIZE);
	page[2048] = 0;						/* Samsung marker, last page spare[0] */
	prog(f, blk * FTL_PAGES + FTL_PAGES - 1, page);
	if (f->kind[blk] == K_FREE)
		f->nfreeb--;
	f->kind[blk] = K_BAD;
	return 0;
}

/* take the lowest free block (or the lowest above `above`), erase it; bad blocks are skipped. NOBLK = none */
static ftl_u32 take_free(struct ftl *f, ftl_u32 above)
{
	for (;;) {
		ftl_u32 b, cand = NOBLK;

		if (above != NOBLK)
			for (b = above + 1; b <= f->last; b++)
				if (f->kind[b] == K_FREE) {
					cand = b;
					break;
				}
		if (cand == NOBLK)
			for (b = f->first; b <= f->last; b++)
				if (f->kind[b] == K_FREE) {
					cand = b;
					break;
				}
		if (cand == NOBLK)
			return NOBLK;
		f->kind[cand] = K_ERR;
		f->nfreeb--;
		if (f->io.erase(f->io.ctx, cand)) {
			f->nfreeb++;			/* mark_bad() decrements for K_FREE */
			f->kind[cand] = K_FREE;
			mark_bad(f, cand);
			continue;
		}
		f->nfree[cand] = 0xFF;
		return cand;
	}
}

static ftl_u32 alloc_block(struct ftl *f, ftl_u32 above, int *err)
{
	ftl_u32 b;

	if (f->nfreeb <= RESERVE) {
		int r = gc(f);

		if (r) {
			*err = r;
			return NOBLK;
		}
	}
	b = take_free(f, above);
	if (b == NOBLK)
		*err = -2;
	return b;
}

static int hot_put(struct ftl *f, ftl_u32 L, const ftl_u8 *data, int allow_gc);

static int gc(struct ftl *f)
{
	ftl_u32 blk, L, *cnt, nvict;
	ftl_u32 *vict;
	int r = 0;

	for (blk = f->first; blk <= f->last; blk++) {
		if (f->kind[blk] != K_DIRTY || blk == f->hot_open)
			continue;
		if (f->io.erase(f->io.ctx, blk)) {
			f->kind[blk] = K_FREE;
			f->nfreeb++;
			mark_bad(f, blk);
		} else {
			f->kind[blk] = K_FREE;
			f->nfreeb++;
			f->nfree[blk] = 0xFF;
		}
	}
	if (f->nfreeb > RESERVE)
		return 0;
	cnt = calloc(f->last + 1, sizeof(ftl_u32));
	vict = malloc((f->last + 1) * sizeof(ftl_u32));
	if (!cnt || !vict) {
		free(cnt);
		free(vict);
		return -1;
	}
	for (L = 0; L < FTL_HOT && L < f->nL; L++)
		if (f->l2p[L])
			cnt[(f->l2p[L] - 1) / FTL_SPB]++;
	nvict = 0;
	for (blk = f->first; blk <= f->last; blk++)
		if (f->kind[blk] == K_HOT && blk != f->hot_open)
			vict[nvict++] = blk;
	/* ascending (valid count, block) */
	for (blk = 1; blk < nvict; blk++) {
		ftl_u32 v = vict[blk], j = blk;

		while (j && (cnt[vict[j - 1]] > cnt[v] || (cnt[vict[j - 1]] == cnt[v] && vict[j - 1] > v))) {
			vict[j] = vict[j - 1];
			j--;
		}
		vict[j] = v;
	}
	for (blk = 0; blk < nvict; blk++) {
		ftl_u32 v = vict[blk], room = 0, need = cnt[v], s, ids;
		ftl_u8 *buf;

		if (need >= FTL_SPB - 1)
			break;
		if (f->hot_open != NOBLK) {
			int nf = nfree_of(f, f->hot_open);

			if (nf < 0) {
				r = -1;
				goto out;
			}
			room = FTL_SPB - nf;
		}
		if (need > room && f->nfreeb == 0)
			continue;
		buf = malloc(4096);
		if (!buf) {
			r = -1;
			goto out;
		}
		/* valid sectors of the victim in ascending (L, s) order; L is unique per block */
		for (ids = 0; ids < FTL_HOT && ids < f->nL; ids++) {
			ftl_u32 id = f->l2p[ids];

			if (!id || (id - 1) / FTL_SPB != v)
				continue;
			s = (id - 1) % FTL_SPB;
			if (f->io.read_sector(f->io.ctx, v * FTL_PAGES + 2 * s, buf)) {
				free(buf);
				r = -1;
				goto out;
			}
			r = hot_put(f, ids, buf, 0);
			if (r) {
				free(buf);
				goto out;
			}
		}
		free(buf);
		f->kind[v] = K_FREE;			/* no longer a hot block */
		f->nfreeb++;
		if (f->io.erase(f->io.ctx, v)) {
			mark_bad(f, v);
		} else {
			f->nfree[v] = 0xFF;
		}
		if (f->nfreeb > RESERVE)
			goto out;
	}
	if (!f->nfreeb)
		r = -2;
out:
	free(cnt);
	free(vict);
	return r;
}

/* ---- sector-mapped zone ------------------------------------------------------------------------------------ */
/*
 * Erase the dirty blocks below the lowest free block, so that a new hot block is the lowest usable block.
 * Duplicates of a hot sector are resolved by the scan (ours and WinCE's) in favour of the HIGHER block. WinCE erases dirty
 * blocks and opens its hot blocks low; a hot block of ours left above them (2026-11-13: block 3390 after the free pool was
 * burnt, WinCE then wrote at 647..662) wins over WinCE's newer copies whenever WinCE is cut off before it invalidates the
 * old copy, and the FAT and directories travel back in time (msd_inicjalizacja.md). Same order as tools/fal_model.py.
 */
static void reclaim_low(struct ftl *f)
{
	ftl_u32 b, lowest = f->last + 1;

	for (b = f->first; b <= f->last; b++)
		if (f->kind[b] == K_FREE) {
			lowest = b;
			break;
		}
	for (b = f->first; b < lowest; b++) {
		if (f->kind[b] != K_DIRTY || b == f->hot_open)
			continue;
		f->kind[b] = K_FREE;
		f->nfreeb++;
		if (f->io.erase(f->io.ctx, b))
			mark_bad(f, b);
		else
			f->nfree[b] = 0xFF;
	}
}

static int hot_next(struct ftl *f, int allow_gc, ftl_u32 *blk, int *s)
{
	int nf = f->hot_open != NOBLK ? nfree_of(f, f->hot_open) : FTL_SPB;

	if (nf < 0)
		return -1;
	if (f->hot_open == NOBLK || nf >= FTL_SPB) {
		ftl_u32 b;
		int err = 0;

		reclaim_low(f);

		if (allow_gc) {
			b = alloc_block(f, NOBLK, &err);
		} else {
			b = take_free(f, NOBLK);
			if (b == NOBLK)
				err = -2;
		}
		if (b == NOBLK)
			return err;
		f->kind[b] = K_HOT;
		f->nfree[b] = 0;
		f->hot_open = b;
		nf = 0;
	}
	*blk = f->hot_open;
	*s = nf;
	f->nfree[f->hot_open] = (ftl_u8)(nf + 1);
	return 0;
}

static int put_sector(struct ftl *f, ftl_u32 row, int slot, ftl_u32 L, const ftl_u8 *data, ftl_u16 final_status)
{
	ftl_u8 info[8], page[FTL_PAGE_SIZE];

	/* data + header 'in progress', odd page, completion */
	make_info(info, 1, L, ST_INPROGRESS);
	ftl_build_page(data, info, slot, page);
	if (prog(f, row, page))
		return -1;
	ftl_build_page(data + 2048, NULL, 0, page);
	if (prog(f, row + 1, page))
		return -1;
	make_info(info, 0, 0, final_status);
	info_page(page, info, slot);
	return prog(f, row, page);
}

static int hot_put(struct ftl *f, ftl_u32 L, const ftl_u8 *data, int allow_gc)
{
	ftl_u32 blk, old;
	int s, r;

	r = hot_next(f, allow_gc, &blk, &s);
	if (r)
		return r;
	r = put_sector(f, blk * FTL_PAGES + 2 * s, slot_for(s), L, data, ST_SECTOR_MAPPED);
	if (r)
		return -1;
	old = f->l2p[L];
	f->l2p[L] = blk * FTL_SPB + s + 1;
	if (old)
		return mark_sector_dirty(f, old - 1);
	return 0;
}

/* ---- block-mapped zone ------------------------------------------------------------------------------------- */
static int rewrite_block(struct ftl *f, ftl_u32 lb, ftl_u32 ob, int nr, const ftl_u32 *RL, const ftl_u8 *const *RD)
{
	ftl_u32 Ls[FTL_SPB + 3], n = 0, i, j, nb;
	ftl_u8 *buf, *cur;
	int s, r = 0, err = 0;

	buf = malloc((FTL_SPB + 3) * 4096);
	if (!buf)
		return -1;
	/* existing sectors of the old block (valid, with address); replaced sector gets the new data */
	for (s = 0; s < FTL_SPB; s++) {
		struct info in;
		ftl_u32 Lx;

		if (get_info(f, ob, s, &in)) {
			r = -1;
			goto out;
		}
		if (sector_state(&in) != 2 || in.addr == 0xFFFFFFFFu)
			continue;
		Lx = ftl_hamming_decode(in.addr);
		for (j = 0; j < n; j++)
			if (Ls[j] == Lx)
				break;
		if (j < n) {
			cur = buf + j * 4096;		/* later position wins (dict semantics) */
		} else {
			Ls[n] = Lx;
			cur = buf + n * 4096;
			n++;
		}
		if (f->io.read_sector(f->io.ctx, ob * FTL_PAGES + 2 * s, cur)) {
			r = -1;
			goto out;
		}
	}
	for (i = 0; i < (ftl_u32)nr; i++) {		/* replaced / new sectors */
		for (j = 0; j < n; j++)
			if (Ls[j] == RL[i])
				break;
		if (j == n)
			Ls[n++] = RL[i];
		memcpy(buf + j * 4096, RD[i], 4096);
	}
	for (s = 0; n < 3; s++) {			/* sector 2 must exist: it carries the completion */
		ftl_u32 Lx = lb * FTL_SPB + s;

		for (j = 0; j < n; j++)
			if (Ls[j] == Lx)
				break;
		if (j == n) {
			Ls[n] = Lx;
			memset(buf + n * 4096, 0, 4096);
			n++;
		}
	}
	/* sort by L (selection sort on indices; n <= 64) */
	{
		ftl_u32 idx[FTL_SPB + 3];

		for (i = 0; i < n; i++)
			idx[i] = i;
		for (i = 0; i < n; i++)
			for (j = i + 1; j < n; j++)
				if (Ls[idx[j]] < Ls[idx[i]]) {
					ftl_u32 t = idx[i];

					idx[i] = idx[j];
					idx[j] = t;
				}
		nb = alloc_block(f, ob, &err);
		if (nb == NOBLK) {
			r = err ? err : -2;
			goto out;
		}
		for (i = 0; i < n; i++) {
			ftl_u8 info[8], page[FTL_PAGE_SIZE];
			ftl_u32 row = nb * FTL_PAGES + 2 * i;
			const ftl_u8 *d = buf + idx[i] * 4096;

			make_info(info, 1, Ls[idx[i]], i == 0 ? ST_INPROGRESS : ST_BLOCK_MAPPED);
			ftl_build_page(d, info, slot_for(i), page);
			if (prog(f, row, page)) {
				r = -1;
				goto out;
			}
			ftl_build_page(d + 2048, NULL, 0, page);
			if (prog(f, row + 1, page)) {
				r = -1;
				goto out;
			}
		}
		{
			ftl_u8 info[8], page[FTL_PAGE_SIZE];

			make_info(info, 0, 0, ST_COMPLETE_FIRST);
			info_page(page, info, 0);
			if (prog(f, nb * FTL_PAGES + 4, page)) {	/* commit */
				r = -1;
				goto out;
			}
		}
		f->kind[nb] = K_DATA;
		f->nfree[nb] = (ftl_u8)n;
		f->blkmap[lb] = nb;
		for (i = 0; i < n; i++)
			if (Ls[idx[i]] >= FTL_HOT)
				f->l2p[Ls[idx[i]]] = nb * FTL_SPB + i + 1;
	}
	r = mark_block_dirty(f, ob);
out:
	free(buf);
	return r;
}

static int append_sector(struct ftl *f, ftl_u32 blk, int s, ftl_u32 L, const ftl_u8 *data)
{
	return put_sector(f, blk * FTL_PAGES + 2 * s, slot_for(s), L, data, ST_BLOCK_MAPPED);
}

static int data_put(struct ftl *f, ftl_u32 L, const ftl_u8 *data)
{
	ftl_u32 lb = L >> 6, ob = f->blkmap[lb], nb;
	int err = 0, nf;

	if (ob == NOBLK) {
		nb = alloc_block(f, NOBLK, &err);
		if (nb == NOBLK)
			return err ? err : -2;
		if (append_sector(f, nb, 0, L, data))
			return -1;
		f->kind[nb] = K_DATA;
		f->nfree[nb] = 1;
		f->blkmap[lb] = nb;
		f->l2p[L] = nb * FTL_SPB + 1;
		return 0;
	}
	nf = nfree_of(f, ob);
	if (nf < 0)
		return -1;
	if (!(f->l2p[L] && (f->l2p[L] - 1) / FTL_SPB == ob) && nf < FTL_SPB) {
		if (append_sector(f, ob, nf, L, data))
			return -1;
		f->nfree[ob] = (ftl_u8)(nf + 1);
		f->l2p[L] = ob * FTL_SPB + nf + 1;
		return 0;
	}
	return rewrite_block(f, lb, ob, 1, &L, &data);
}

/*
 * Write buffer for the block-mapped zone. Without it every overwritten, already mapped sector costs a whole block copy (128 page
 * programs, the old block turns dirty): a 9.6 MB file over formerly used clusters burnt ~2200 free blocks and 480 s on the board.
 * With the buffer on, consecutive writes to one logical block are collected and written by ONE flush (a copy-on-write of the block, or
 * plain appends when the block has room). Only for operations that stay invisible until a later commit (fal put: the file appears with
 * the final rename). The buffer is flushed before any read, when another logical block is written, and by ftl_wb_enable(f, 0).
 * Mirror of FalWriter.flush / _wb_put in tools/fal_model.py.
 */
int ftl_flush(struct ftl *f)
{
	ftl_u32 lb = f->wb_lb, ob, RL[FTL_SPB], n = 0, i;
	const ftl_u8 *RD[FTL_SPB];
	int err = 0, nf, r = 0, any = 0;

	if (lb == NOBLK)
		return 0;
	f->wb_lb = NOBLK;
	for (i = 0; i < FTL_SPB; i++)
		if (f->wb_mask & (1ULL << i)) {
			RL[n] = lb * FTL_SPB + i;
			RD[n] = f->wb_buf + i * 4096;
			n++;
		}
	f->wb_mask = 0;
	if (!n)
		return 0;
	ob = f->blkmap[lb];
	if (ob == NOBLK) {
		ftl_u32 nb = alloc_block(f, NOBLK, &err);

		if (nb == NOBLK)
			return err ? err : -2;
		for (i = 0; i < n; i++) {
			if (append_sector(f, nb, i, RL[i], RD[i]))
				return -1;
			f->l2p[RL[i]] = nb * FTL_SPB + i + 1;
		}
		f->kind[nb] = K_DATA;
		f->nfree[nb] = (ftl_u8)n;
		f->blkmap[lb] = nb;
		return 0;
	}
	nf = nfree_of(f, ob);
	if (nf < 0)
		return -1;
	for (i = 0; i < n; i++)
		if (f->l2p[RL[i]] && (f->l2p[RL[i]] - 1) / FTL_SPB == ob)
			any = 1;
	if (!any && nf + (int)n <= FTL_SPB) {
		for (i = 0; i < n; i++) {
			if (append_sector(f, ob, nf + i, RL[i], RD[i]))
				return -1;
			f->l2p[RL[i]] = ob * FTL_SPB + nf + i + 1;
		}
		f->nfree[ob] = (ftl_u8)(nf + n);
		return 0;
	}
	r = rewrite_block(f, lb, ob, (int)n, RL, RD);
	return r;
}

int ftl_wb_enable(struct ftl *f, int on)
{
	int r = 0;

	if (!on)
		r = ftl_flush(f);
	f->wb_on = on;
	return r;
}

static int wb_put(struct ftl *f, ftl_u32 L, const ftl_u8 *data)
{
	ftl_u32 lb = L / FTL_SPB;
	int r;

	if (f->wb_lb != NOBLK && f->wb_lb != lb) {
		r = ftl_flush(f);
		if (r)
			return r;
	}
	if (!f->wb_buf) {
		f->wb_buf = malloc(FTL_SPB * 4096);
		if (!f->wb_buf)
			return -1;
	}
	f->wb_lb = lb;
	memcpy(f->wb_buf + (L % FTL_SPB) * 4096, data, 4096);
	f->wb_mask |= 1ULL << (L % FTL_SPB);
	return 0;
}

int ftl_write(struct ftl *f, ftl_u32 L, const ftl_u8 *buf)
{
	if (L < 2 || L >= f->nL)
		return -1;
	if (L < FTL_HOT)
		return hot_put(f, L, buf, 1);
	return f->wb_on ? wb_put(f, L, buf) : data_put(f, L, buf);
}
