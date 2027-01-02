# SPDX-License-Identifier: GPL-2.0-only
# FW = the image name, RAM_SIZE = the core's RAM window (linked at 0); both are per SoC, from the package Makefile.
# MEM_ATTR_CSR/MEM_ATTR (optional, per SoC): the region-attribute CSR crt0 writes first, and its value.
CROSS ?= riscv32-unknown-elf-
FW ?= $(error FW is not set)
RAM_SIZE ?= $(error RAM_SIZE is not set)
CFLAGS := -march=rv32imc_zicsr_zifencei -mabi=ilp32 -Os -ffreestanding -nostdlib -fno-builtin \
	-Wall -Wextra -Werror -mcmodel=medlow -DFW_NAME='"$(FW)"' \
	$(if $(MEM_ATTR),-DMEM_ATTR_CSR=$(MEM_ATTR_CSR) -DMEM_ATTR=$(MEM_ATTR)) -DRAM_SIZE=$(RAM_SIZE) \
	$(if $(ILM),-DLOCAL_MEM_CSR=$(LOCAL_MEM_CSR) -DLOCAL_MEM_ON=$(LOCAL_MEM_ON)) \
	-ffunction-sections -fdata-sections -Ishim -I$(ABI_DIR) $(addprefix -I,$(APP_DIRS))
# ILM/DLM (optional): the core's own memories, as "origin,length": code runs from the first, data and stack live in the
# second (link-local.ld), opened through LOCAL_MEM_CSR's LOCAL_MEM_ON bits; without them everything is in the RAM window
# APP_OBJS = the image's own work (app_init/app_poll and its resource table); APP_DIRS = kernel source dirs it
# shares headers and pure logic with; RTW89_TXRX = the kernel's rtw89 txrx.h, for an image that parses AX RXDs
APP_OBJS ?= $(error APP_OBJS is not set)
# one object directory per image: the same source is built with other flags for the next one
OBJS := $(addprefix $(FW).o/,crt0.o main.o trap.o log.o $(APP_OBJS))
vpath %.c $(APP_DIRS)

comma := ,
LDS := $(if $(ILM),link-local.ld,link.ld)
LOCAL_SYMS := $(if $(ILM),ILM_BASE=$(word 1,$(subst $(comma), ,$(ILM))) ILM_SIZE=$(word 2,$(subst $(comma), ,$(ILM))) \
	DLM_BASE=$(word 1,$(subst $(comma), ,$(DLM))) DLM_SIZE=$(word 2,$(subst $(comma), ,$(DLM))))

$(FW).elf: $(OBJS) $(LDS)
	$(CROSS)gcc $(CFLAGS) -T $(LDS) $(addprefix -Wl$(comma)--defsym=,RAM_SIZE=$(RAM_SIZE) $(LOCAL_SYMS)) -Wl,--no-warn-rwx-segments -Wl,--gc-sections -o $@ $(OBJS) -lgcc

rxd_ax.h: gen_rxd_ax.sh
	sh gen_rxd_ax.sh $(or $(RTW89_TXRX),$(error RTW89_TXRX is not set))

$(FW).o/wfo_rx.o: rxd_ax.h

# the conversion on the host, ASan + UBSan
host-test: rxd_ax.h
	$(HOSTCC) -std=c11 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all \
		-I. -Ishim -o wfo_rx_test wfo_rx.c wfo_rx_test.c
	./wfo_rx_test
	$(HOSTCC) -std=c11 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all -DRFW_HOST_TEST \
		-I. -Ishim -I$(ABI_DIR) $(addprefix -I,$(APP_DIRS)) -o rtl9607f_wifi_ring_test rtl9607f_wifi_ring.c rtl9607f_wifi_ring_test.c
	./rtl9607f_wifi_ring_test

# <image>-<object>.d beside the image: which kernel files it read (dev build_record.py)
$(FW).o/%.o: %.c rproc_fw.h bus.h
	@mkdir -p $(@D)
	$(CROSS)gcc $(CFLAGS) -MMD -MF $(FW)-$*.d -c -o $@ $<

$(FW).o/%.o: %.S
	@mkdir -p $(@D)
	$(CROSS)gcc $(CFLAGS) -MMD -MF $(FW)-$*.d -c -o $@ $<

clean:
	rm -f $(OBJS) $(OBJS:$(FW).o/%.o=$(FW)-%.d) $(FW).elf rxd_ax.h wfo_rx_test rtl9607f_wifi_ring_test
