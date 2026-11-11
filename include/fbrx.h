/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef FBRX_H
#define FBRX_H
#include <linux/types.h>
int acm_rx_sink_start(void *dst, size_t len);
size_t acm_rx_sink_poll(void);
size_t acm_rx_sink_stop(size_t *extra);
#endif
