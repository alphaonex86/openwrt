/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
	.section .text.start, "ax"
	.globl _start
_start:
	csrw	mie, zero
	la	sp, __stack_top
	la	t0, trap_entry
	csrw	mtvec, t0		/* direct mode: every trap lands in trap_entry */
	la	t0, __bss_start
	la	t1, __bss_end
1:	bgeu	t0, t1, 2f
	sw	zero, 0(t0)
	addi	t0, t0, 4
	j	1b
2:	call	main
3:	wfi
	j	3b

	.text
	.align	2
	.globl	trap_entry
trap_entry:
	la	sp, __stack_top		/* a fault never returns: reuse the stack top */
	csrr	a0, mcause
	csrr	a1, mepc
	csrr	a2, mtval
	call	trap_fatal
4:	wfi
	j	4b
