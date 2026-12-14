/* SPDX-License-Identifier: GPL-2.0-or-later */
/* rtl8277c_e21_start.S -- the E21's entry: interrupts stay off (the firmware polls), gp and sp set, .bss zeroed. */
	.section .text.start, "ax"
	.globl	_start
_start:
	csrci	mstatus, 8
	csrw	mie, zero
	.option push
	.option norelax
	la	gp, __global_pointer$
	.option pop
	la	sp, __stack_top
	la	a0, __bss_start
	la	a1, __bss_end
1:	bgeu	a0, a1, 2f
	sw	zero, 0(a0)
	addi	a0, a0, 4
	j	1b
2:	call	e21_main
3:	j	3b
