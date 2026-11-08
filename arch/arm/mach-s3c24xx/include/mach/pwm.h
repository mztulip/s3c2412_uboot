/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __ASM_ARM_ARCH_PWM_H__
#define __ASM_ARM_ARCH_PWM_H__

struct s3c24xx_timers {
	unsigned int	tcfg0;
	unsigned int	tcfg1;
	unsigned int	tcon;
	unsigned int	tcntb0;
	unsigned int	tcmpb0;
	unsigned int	tcnto0;
	unsigned int	tcntb1;
	unsigned int	tcmpb1;
	unsigned int	tcnto1;
	unsigned int	tcntb2;
	unsigned int	tcmpb2;
	unsigned int	tcnto2;
	unsigned int	tcntb3;
	unsigned int	tcmpb3;
	unsigned int	tcnto3;
	unsigned int	tcntb4;
	unsigned int	tcnto4;
};

#endif /* __ASM_ARM_ARCH_PWM_H__ */
