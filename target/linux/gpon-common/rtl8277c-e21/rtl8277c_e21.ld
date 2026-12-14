/* SPDX-License-Identifier: GPL-2.0-or-later */
/* rtl8277c_e21.ld -- the E21 runs from its own RAM at 0x20800000; 192 KiB is the budget the image must fit. */
OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY
{
	RAM (rwx) : ORIGIN = 0x20800000, LENGTH = 192K
}

SECTIONS
{
	.text : {
		KEEP(*(.text.start))
		*(.text .text.*)
	} > RAM
	.rodata : ALIGN(4) {
		*(.rodata .rodata.* .srodata .srodata.*)
	} > RAM
	.data : ALIGN(4) {
		*(.data .data.*)
		__global_pointer$ = . + 0x800;
		*(.sdata .sdata.*)
	} > RAM
	.bss (NOLOAD) : ALIGN(4) {
		__bss_start = .;
		*(.sbss .sbss.* .bss .bss.* COMMON)
		. = ALIGN(4);
		__bss_end = .;
	} > RAM
	__stack_top = ORIGIN(RAM) + LENGTH(RAM);
	ASSERT(__stack_top - __bss_end >= 4096, "e21: less than 4 KiB left for the stack")
	/DISCARD/ : { *(.comment) }
}
