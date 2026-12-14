# SPDX-License-Identifier: GPL-2.0-or-later
# Our firmware for the RTL8277C PON node's E21 core: the OLT core (../files-6.18/drivers/net/gpon) on its GPON MAC.
# make NODE_SHIMS=<the freestanding linux/ headers the core builds against> [LLVM=<llvm bin>] [OUT=<dir>]
LLVM ?= /usr/lib/llvm/23/bin
OUT ?= build
GPON_DIR := ../files-6.18/drivers/net/gpon
ifeq ($(NODE_SHIMS),)
$(error NODE_SHIMS is required: the freestanding linux/ headers the OLT core builds against)
endif

CFLAGS := --target=riscv32-unknown-elf -march=rv32imac -mabi=ilp32 -ffreestanding -nostdlibinc -Os -std=gnu11 \
	-Wall -Werror -ffunction-sections -fdata-sections -I$(NODE_SHIMS) -I$(GPON_DIR) -I.
SRCS := rtl8277c_e21_main.c rtl8277c_e21_ipc.c rtl8277c_e21_ponmac.c rtl8277c_e21_rt.c $(GPON_DIR)/gpon_olt_ploam.c
OBJS := $(OUT)/rtl8277c_e21_start.o $(addprefix $(OUT)/,$(notdir $(SRCS:.c=.o)))

$(OUT)/rtl8277c_e21.elf: $(OBJS) rtl8277c_e21.ld
	$(LLVM)/ld.lld -m elf32lriscv -T rtl8277c_e21.ld --gc-sections -o $@ $(OBJS)
	$(LLVM)/llvm-size $@

$(OUT)/%.o: %.c rtl8277c_e21.h | $(OUT)
	$(LLVM)/clang $(CFLAGS) -c -o $@ $<

$(OUT)/%.o: $(GPON_DIR)/%.c | $(OUT)
	$(LLVM)/clang $(CFLAGS) -c -o $@ $<

$(OUT)/%.o: %.S | $(OUT)
	$(LLVM)/clang --target=riscv32-unknown-elf -march=rv32imac -mabi=ilp32 -c -o $@ $<

$(OUT):
	mkdir -p $@

.PHONY: clean
clean:
	rm -f $(OBJS) $(OUT)/rtl8277c_e21.elf
