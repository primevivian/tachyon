# ============================================================
# TACHYON firmware: build + flash with avr-gcc and avrdude.
# Run from this folder (firmware/).
#
#   make                      build every test into build/
#   make check                read the chip signature (wiring test)
#   make fuses                NEW CHIP ONLY, once: 16 MHz crystal,
#                             no bootloader, 2.7 V brown-out
#   make flash T=test_motors  build + flash one program
#   make monitor              serial monitor at 115200 (CP2104)
#                             quit picocom with Ctrl-A then Ctrl-X
#
# T can be any tests/test_*.c name, or main (src/main.c).
#
# Programmer (default: Arduino Uno running the ArduinoISP sketch,
# with 10 uF between the Uno's RESET and GND):
#   make flash T=test_motors ISP_PORT=/dev/ttyUSB1   Uno on another port
#   make flash T=test_motors PROG=usbtiny            use the USBtinyISP
# Serial monitor on another port:
#   make monitor PORT=/dev/ttyUSB1
# ============================================================

MCU      = atmega328p
PORT    ?= /dev/ttyUSB0
BAUD     = 115200

PROG    ?= arduinoisp
ISP_PORT ?= /dev/ttyACM0

ifeq ($(PROG),usbtiny)
ISP      = -c usbtiny
SLOW     = -B 32
else
# ArduinoISP speaks the STK500v1 protocol at 19200 baud. Its SPI
# clock is fixed and slow enough for a new 1 MHz chip.
ISP      = -c stk500v1 -P $(ISP_PORT) -b 19200
SLOW     =
endif

CC      = avr-gcc
OBJCOPY = avr-objcopy
SIZE    = avr-size
AVRDUDE = avrdude

CFLAGS  = -mmcu=$(MCU) -Os -std=gnu99 -Wall -Wextra

# GCC 12+ warns "array subscript 0 is outside array bounds" on
# every AVR register access. This flag silences that false
# alarm; older compilers (Arduino's GCC 7) don't know it.
CFLAGS += $(shell echo 'int x;' | $(CC) --param=min-pagesize=0 -x c -c - -o /dev/null >/dev/null 2>&1 && echo --param=min-pagesize=0)

BUILD   = build
TESTS   = $(basename $(notdir $(wildcard tests/test_*.c)))

vpath %.c tests src

.PHONY: all check fuses flash monitor clean
.PRECIOUS: $(BUILD)/%.elf

all: $(TESTS:%=$(BUILD)/%.hex)

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/main.elf: LDFLAGS += -Wl,--section-start=.bootloader=0x7000

$(BUILD)/%.elf: %.c | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) $< -o $@
	$(SIZE) $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

check:
	$(AVRDUDE) $(ISP) -p $(MCU) $(SLOW)

# The 16 MHz crystal MUST be fitted before this: without it the
# chip stops responding until it gets an external clock.
fuses:
	$(AVRDUDE) $(ISP) -p $(MCU) $(SLOW) \
		-U lfuse:w:0xFF:m -U hfuse:w:0xD9:m -U efuse:w:0xFD:m

ifneq ($(filter flash,$(MAKECMDGOALS)),)
ifndef T
$(error say which program: make flash T=test_motors)
endif
endif

flash: $(BUILD)/$(T).hex
	$(AVRDUDE) $(ISP) -p $(MCU) -U flash:w:$<:i

monitor:
	picocom -b $(BAUD) $(PORT)

clean:
	rm -rf $(BUILD)
