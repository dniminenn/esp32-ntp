# SPDX-License-Identifier: Unlicense
# Bare-metal build: the compiler and esptool only, no ESP-IDF.
# From an ESP-IDF install if there is one (the newest it holds), else from PATH.
TC ?= $(or $(patsubst %gcc,%,$(lastword $(sort $(wildcard \
  $(HOME)/.espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin/xtensa-esp32-elf-gcc)))),xtensa-esp32-elf-)
ESPTOOL ?= $(or $(lastword $(sort $(wildcard $(HOME)/.espressif/python_env/*/bin/esptool))),esptool)
PORT ?= /dev/ttyUSB0
VERSION ?= $(shell git describe --always --dirty 2>/dev/null || echo unknown)

B := build
SRC_C := main.c hw.c w5.c clock.c tcxo.c ds3231.c flash.c store.c disp.c proto.c ptp.c nmea.c ubx.c lib.c \
  sha256.c update.c ntpc.c
SRC_S := vectors.S start.S fire.S
OBJ := $(SRC_C:%.c=$(B)/%.o) $(SRC_S:%.S=$(B)/%.o)

CFLAGS := -std=gnu11 -O2 -g -ffreestanding -mtext-section-literals \
  -ffunction-sections -fdata-sections -fno-tree-loop-distribute-patterns \
  -Wall -Wextra -Werror -DVERSION='"$(VERSION)"' $(EXTRA)

all: $(B)/bare.bin

$(B)/%.o: %.c $(wildcard *.h) | $(B)
	$(TC)gcc $(CFLAGS) -c -o $@ $<

$(B)/%.o: %.S | $(B)
	$(TC)gcc -mtext-section-literals -c -o $@ $<

$(B)/bare.elf: $(OBJ) bare.ld
	$(TC)gcc -nostdlib -Wl,-T,bare.ld -Wl,--gc-sections -Wl,-Map,$(B)/bare.map \
	  -o $@ $(OBJ) -lgcc
	$(TC)size $@

$(B)/bare.bin: $(B)/bare.elf
	$(ESPTOOL) --chip esp32 elf2image --flash-mode dio --flash-freq 80m \
	  --flash-size 2MB -o $@ $<

$(B)/partitions.bin: tools/parttable.py | $(B)
	python3 tools/parttable.py $@

# No slot selected: the bootloader then starts the first.
$(B)/otadata.bin: | $(B)
	head -c 8192 /dev/zero | tr '\0' '\377' > $@

# The first slot. The bootloader and partition table already on the board are kept.
flash: $(B)/bare.bin $(B)/otadata.bin
	$(ESPTOOL) --chip esp32 -p $(PORT) -b 460800 write-flash 0xd000 $(B)/otadata.bin 0x10000 $<

# Once for a board: the bootloader built in boot/ and the two-slot layout.
BOOTLOADER ?= boot/build/bootloader/bootloader.bin
flash-first: $(B)/bare.bin $(B)/partitions.bin $(B)/otadata.bin
	$(ESPTOOL) --chip esp32 -p $(PORT) -b 460800 write-flash --flash-mode dio \
	  --flash-freq 80m --flash-size 2MB 0x1000 $(BOOTLOADER) 0x8000 $(B)/partitions.bin \
	  0xd000 $(B)/otadata.bin 0x10000 $<

# Over the network, to the board at HOST. Needs CFG_UPDATE_KEY in config.local.h.
update: $(B)/bare.bin
	python3 tools/update.py $(HOST) push $<

test: | $(B)
	$(CC) -std=gnu11 -O2 -Wall -Wextra -I. -o $(B)/host_test \
	  test/host_test.c clock.c tcxo.c store.c disp.c proto.c ptp.c nmea.c ubx.c -lm
	$(B)/host_test
	$(CC) -std=gnu11 -O2 -Wall -Wextra -fno-tree-loop-distribute-patterns -I. -o $(B)/update_test \
	  test/update_test.c update.c sha256.c lib.c
	$(B)/update_test
	$(CC) -std=gnu11 -O2 -Wall -Wextra -fno-tree-loop-distribute-patterns -I. -o $(B)/ntpc_test \
	  test/ntpc_test.c ntpc.c proto.c lib.c
	$(B)/ntpc_test

$(B):
	mkdir -p $(B)

clean:
	rm -rf $(B)

.PHONY: all flash flash-first update test clean
