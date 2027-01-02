/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* As link.ld, for a core with its own fast memories: the RAM window keeps the start code, what the host reads or writes,
 * and the load copy of the rest, which crt0 moves to the instruction and data memories. */
OUTPUT_ARCH(riscv)
ENTRY(_start)
MEMORY {
	ram (rwx) : ORIGIN = 0, LENGTH = RAM_SIZE
	ilm (rx)  : ORIGIN = ILM_BASE, LENGTH = ILM_SIZE
	dlm (rw)  : ORIGIN = DLM_BASE, LENGTH = DLM_SIZE
}
/* .bss is the core's own to clear: no segment, the host's loader cannot reach it */
PHDRS { host PT_LOAD; code PT_LOAD; data PT_LOAD; shared PT_LOAD; own PT_NULL; }
SECTIONS {
	.start : { KEEP(*(.text.start)) } > ram :host
	.resource_table : { KEEP(*(.resource_table)) } > ram
	.text : ALIGN(4) { __local_text_start = .; *(.text .text.*) . = ALIGN(4); __local_text_end = .; } > ilm AT> ram :code
	__local_text_load = LOADADDR(.text);
	.data : ALIGN(4) { __local_data_start = .; *(.data .data.* .sdata .sdata.*) *(.rodata .rodata.* .srodata .srodata.*)
		. = ALIGN(4); __local_data_end = .; } > dlm AT> ram :data
	__local_data_load = LOADADDR(.data);
	/* the status block and the trace: the host reads them */
	.ram_bss (NOLOAD) : ALIGN(4) { __ram_bss_start = .; *(.bss.fw_status .bss.fw_log) . = ALIGN(4); __ram_bss_end = .; } > ram :shared
	.bss (NOLOAD) : ALIGN(4) { __bss_start = .; *(.bss .bss.* .sbss .sbss.* COMMON) . = ALIGN(4); __bss_end = .; } > dlm :own
	.host_shared (NOLOAD) : { *(.host_shared) } > ram :shared
	__stack_top = ORIGIN(dlm) + LENGTH(dlm);
	/DISCARD/ : { *(.comment) *(.riscv.attributes) *(.note*) }
}
