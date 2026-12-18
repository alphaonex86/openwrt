/* SPDX-License-Identifier: GPL-2.0-only */
/* Address 0 = the start of the core's RAM window; RAM_SIZE comes from the link line (--defsym). */
OUTPUT_ARCH(riscv)
ENTRY(_start)
MEMORY { ram (rwx) : ORIGIN = 0, LENGTH = RAM_SIZE }
SECTIONS {
	.text : { KEEP(*(.text.start)) *(.text .text.*) } > ram
	.rodata : { *(.rodata .rodata.* .srodata .srodata.*) } > ram
	.resource_table : { KEEP(*(.resource_table)) } > ram
	.data : { *(.data .data.* .sdata .sdata.*) } > ram
	.bss (NOLOAD) : { __bss_start = .; *(.bss .bss.* .sbss .sbss.* COMMON) __bss_end = .; } > ram
	/* written by the host before the core may have cleared .bss (rpmsg vrings): zeroed by the host's loader only */
	.host_shared (NOLOAD) : { *(.host_shared) } > ram
	__stack_top = ORIGIN(ram) + LENGTH(ram);
	/DISCARD/ : { *(.comment) *(.riscv.attributes) *(.note*) }
}
