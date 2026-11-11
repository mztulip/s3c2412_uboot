// SPDX-License-Identifier: GPL-2.0+
/*
 * NAND write protection.
 *
 * Fixed zone table (the environment is "nowhere", so nothing can be configured away by accident):
 *   boot  blocks    0..13        bootloader of the vendor (read-only)
 *   nk    blocks   14..209       WinCE image NK (read-only)
 *   fal   blocks  210..OWN-1     WinCE \NANDFlash volume managed by FAL (read-only)
 *   own   blocks  OWN..4095      free zone for our system (read/write)
 * Block = 256 KiB. nand erase/scrub/write/markbad outside "own" are refused until `fbnand unlock fbfree`.
 */
#include <config.h>
#include <command.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fbnand.h>

#define FB_BLOCK_SHIFT	18
#define FB_BOOT_END	14
#define FB_NK_END	210
#define FB_OWN_START	700	/* first writable block (plan: ~700, final value after measuring FAL on nav3) */
#define FB_TOTAL	4096

static int unlocked;

static const char *zone_of(u32 blk)
{
	if (blk < FB_BOOT_END)
		return "boot";
	if (blk < FB_NK_END)
		return "nk";
	if (blk < FB_OWN_START)
		return "fal";
	return "own";
}

int fbnand_check_write(const char *what, u64 off, u64 len)
{
	u64 end = off + len;
	u32 first = off >> FB_BLOCK_SHIFT;

	if (unlocked)
		return 0;
	if (len == 0)
		return 0;
	if (off >= ((u64)FB_OWN_START << FB_BLOCK_SHIFT) &&
	    end <= ((u64)FB_TOTAL << FB_BLOCK_SHIFT))
		return 0;

	if (first >= FB_OWN_START)
		first = (u32)((end - 1) >> FB_BLOCK_SHIFT);	/* range runs past the device */
	printf("fbnand: %s REFUSED at 0x%llx..0x%llx (block %u, zone '%s'); only blocks %u..%u are writable "
	       "(`fbnand unlock fbfree` overrides)\n",
	       what, (unsigned long long)off, (unsigned long long)end, first, zone_of(first),
	       FB_OWN_START, FB_TOTAL - 1);
	return -EPERM;
}

static int do_fbnand(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	if (argc >= 2 && !strcmp(argv[1], "unlock")) {
		if (argc < 3 || strcmp(argv[2], "fbfree"))
			return CMD_RET_USAGE;
		unlocked = 1;
		puts("fbnand: guard UNLOCKED (until reset)\n");
		return CMD_RET_SUCCESS;
	}
	if (argc >= 2 && !strcmp(argv[1], "lock")) {
		unlocked = 0;
		puts("fbnand: guard locked\n");
		return CMD_RET_SUCCESS;
	}
	if (argc == 1 || !strcmp(argv[1], "zones")) {
		printf("boot   %4u..%4u  RO\nnk     %4u..%4u  RO\nfal    %4u..%4u  RO\nown    %4u..%4u  %s\n",
		       0, FB_BOOT_END - 1, FB_BOOT_END, FB_NK_END - 1, FB_NK_END, FB_OWN_START - 1,
		       FB_OWN_START, FB_TOTAL - 1, "RW");
		printf("guard: %s\n", unlocked ? "UNLOCKED" : "locked");
		return CMD_RET_SUCCESS;
	}
	return CMD_RET_USAGE;
}

U_BOOT_CMD(fbnand, 3, 0, do_fbnand,
	   "NAND write protection zones",
	   "zones            - show zones and guard state\n"
	   "fbnand unlock fbfree - allow writes outside the 'own' zone (until reset)\n"
	   "fbnand lock          - re-enable the guard");
