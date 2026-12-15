# PreludeExtraGuages emulator core (simavr)
# Needs: simavr, libsimavr-dev (Debian/Ubuntu packages).

CC      ?= gcc
CFLAGS  ?= -O2 -g
SIMAVR_INC ?= /usr/include/simavr
CFLAGS  += -Wall -Wextra -std=gnu11 -I$(SIMAVR_INC) -I$(SIMAVR_INC)/avr
LDLIBS  += -lsimavr -lm

PROJECT  = ..
FIRMWARE = $(PROJECT)/.pio/build/nanoatmega328/firmware.elf
PIO     ?= $(shell command -v pio || echo $(HOME)/.platformio/penv/bin/pio)

all: prelude_sim

prelude_sim: prelude_sim.o parts.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

prelude_sim.o parts.o: parts.h

firmware:
	cd $(PROJECT) && $(PIO) run -e nanoatmega328

run: prelude_sim firmware
	python3 gui.py

test: prelude_sim firmware
	python3 -m pytest -q tests

clean:
	rm -f prelude_sim *.o

.PHONY: all firmware run test clean
