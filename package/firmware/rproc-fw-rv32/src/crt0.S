/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
	.section .text.start, "ax"
	.globl _start
_start:
	csrw	mie, zero
#ifdef MEM_ATTR
	li	t0, MEM_ATTR
	csrw	MEM_ATTR_CSR, t0	/* before any store: the image region is shared with the host */
#endif
	lui	t0, %hi(.Linked)		/* the core resets into a 64 KiB alias of this image: go to its link address */
	jr	%lo(.Linked)(t0)
.Linked:
#ifdef LOCAL_MEM_CSR
	/* open the core's own instruction and data memories, then fill them: the image runs from there */
	csrci	LOCAL_MEM_CSR, 6
	fence.i
	li	t0, LOCAL_MEM_ON
	csrs	LOCAL_MEM_CSR, t0
	fence.i
	la	t0, __local_text_start
	la	t1, __local_text_end
	la	t2, __local_text_load
	jal	t3, copy
	la	t0, __local_data_start
	la	t1, __local_data_end
	la	t2, __local_data_load
	jal	t3, copy
	fence.i
	la	t0, __ram_bss_start
	la	t1, __ram_bss_end
0:	bgeu	t0, t1, 0f
	sw	zero, 0(t0)
	addi	t0, t0, 4
	j	0b
0:
#endif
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

#ifdef LOCAL_MEM_CSR
copy:	bgeu	t0, t1, 4f		/* [t0, t1) from t2, back to t3 */
	lw	t4, 0(t2)
	sw	t4, 0(t0)
	addi	t0, t0, 4
	addi	t2, t2, 4
	j	copy
4:	jr	t3
#endif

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
