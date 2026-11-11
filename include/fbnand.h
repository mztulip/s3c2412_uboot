/* SPDX-License-Identifier: GPL-2.0+ */
/* NAND write protection zones (see plan_zapis_nand.md, M2) */
#ifndef FBNAND_H
#define FBNAND_H

#include <linux/types.h>

/*
 * Returns 0 when [off, off+len) lies inside the writable "own" zone (or the guard is unlocked),
 * otherwise prints the refusal and returns -EPERM.
 */
int fbnand_check_write(const char *what, u64 off, u64 len);

#endif
