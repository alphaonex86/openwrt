/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* BIT/GENMASK for 32-bit register fields, as <linux/bits.h> gives them to the kernel. */
#ifndef SHIM_LINUX_BITS_H
#define SHIM_LINUX_BITS_H
#define BIT(n)		(1u << (n))
#define GENMASK(h, l)	(((~0u) << (l)) & (~0u >> (31 - (h))))
#ifndef static_assert
#define static_assert _Static_assert	/* the kernel's, which the register maps use */
#endif
#endif
