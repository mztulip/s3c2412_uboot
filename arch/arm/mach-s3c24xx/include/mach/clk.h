/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __ASM_ARM_ARCH_CLK_H__
#define __ASM_ARM_ARCH_CLK_H__

ulong get_FCLK(void);
ulong get_HCLK(void);
ulong get_PCLK(void);
ulong get_UCLK(void);
ulong get_ARMCLK(void);
ulong get_uart_clk(int dev_index);
ulong get_pwm_clk(void);

#endif /* __ASM_ARM_ARCH_CLK_H__ */
