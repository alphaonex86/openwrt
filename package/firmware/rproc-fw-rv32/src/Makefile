# SPDX-License-Identifier: GPL-2.0-only
# FW = the image name, RAM_SIZE = the core's RAM window (linked at 0); both are per SoC, from the package Makefile.
CROSS ?= riscv32-unknown-elf-
FW ?= $(error FW is not set)
RAM_SIZE ?= $(error RAM_SIZE is not set)
CFLAGS := -march=rv32imc_zicsr_zifencei -mabi=ilp32 -Os -ffreestanding -nostdlib -fno-builtin \
	-Wall -Wextra -Werror -I$(ABI_DIR) -mcmodel=medlow -DFW_NAME='"$(FW)"'
OBJS := crt0.o main.o trap.o log.o

$(FW).elf: $(OBJS) link.ld
	$(CROSS)gcc $(CFLAGS) -T link.ld -Wl,--defsym=RAM_SIZE=$(RAM_SIZE) -Wl,--no-warn-rwx-segments -o $@ $(OBJS) -lgcc

%.o: %.c rproc_fw.h
	$(CROSS)gcc $(CFLAGS) -c -o $@ $<

%.o: %.S
	$(CROSS)gcc $(CFLAGS) -c -o $@ $<

clean:
	rm -f $(OBJS) $(FW).elf
