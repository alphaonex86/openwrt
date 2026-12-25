# SPDX-License-Identifier: GPL-2.0-only
# FW = the image name, RAM_SIZE = the core's RAM window (linked at 0); both are per SoC, from the package Makefile.
# MEM_ATTR_CSR/MEM_ATTR (optional, per SoC): the region-attribute CSR crt0 writes first, and its value.
CROSS ?= riscv32-unknown-elf-
FW ?= $(error FW is not set)
RAM_SIZE ?= $(error RAM_SIZE is not set)
CFLAGS := -march=rv32imc_zicsr_zifencei -mabi=ilp32 -Os -ffreestanding -nostdlib -fno-builtin \
	-Wall -Wextra -Werror -I$(ABI_DIR) -mcmodel=medlow -DFW_NAME='"$(FW)"' \
	$(if $(MEM_ATTR),-DMEM_ATTR_CSR=$(MEM_ATTR_CSR) -DMEM_ATTR=$(MEM_ATTR)) -DRAM_SIZE=$(RAM_SIZE) \
	-ffunction-sections -fdata-sections -Ishim $(addprefix -I,$(APP_DIRS))
# APP_OBJS = the image's own work (app_init/app_poll and its resource table); APP_DIRS = kernel source dirs it
# shares headers and pure logic with; RTW89_TXRX = the kernel's rtw89 txrx.h, for an image that parses AX RXDs
APP_OBJS ?= $(error APP_OBJS is not set)
OBJS := crt0.o main.o trap.o log.o $(APP_OBJS)
vpath %.c $(APP_DIRS)

$(FW).elf: $(OBJS) link.ld
	$(CROSS)gcc $(CFLAGS) -T link.ld -Wl,--defsym=RAM_SIZE=$(RAM_SIZE) -Wl,--no-warn-rwx-segments -Wl,--gc-sections -o $@ $(OBJS) -lgcc

rxd_ax.h: gen_rxd_ax.sh
	sh gen_rxd_ax.sh $(or $(RTW89_TXRX),$(error RTW89_TXRX is not set))

wfo_rx.o: rxd_ax.h

# the conversion on the host, ASan + UBSan
host-test: rxd_ax.h
	$(HOSTCC) -std=c11 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all \
		-I. -Ishim -o wfo_rx_test wfo_rx.c wfo_rx_test.c
	./wfo_rx_test

# -MMD: the .d files say which kernel files the image read (dev build_record.py)
%.o: %.c rproc_fw.h
	$(CROSS)gcc $(CFLAGS) -MMD -c -o $@ $<

%.o: %.S
	$(CROSS)gcc $(CFLAGS) -MMD -c -o $@ $<

clean:
	rm -f $(OBJS) $(OBJS:.o=.d) $(FW).elf rxd_ax.h wfo_rx_test
