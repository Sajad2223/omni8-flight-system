BUILD ?= ../../tmp/v2_flight/build
CROSS ?= arm-none-eabi-
CC_ARM := $(CROSS)gcc
CPU := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
FLAGS := $(CPU) -std=gnu11 -O2 -Wall -Wextra -Werror -ffile-prefix-map="$(CURDIR)"=. -ffunction-sections -fdata-sections -fno-common -I$(BUILD)
SRC := startup.c board.c main.c flight.c radio.c link.c
PAIR_HEADER ?=
ifneq ($(strip $(PAIR_HEADER)),)
FLAGS += -DOMNI_PAIR_HEADER='"$(abspath $(PAIR_HEADER))"'
endif

.PHONY: all hostcheck check-cal FORCE
all: $(BUILD)/omni2.bin

$(BUILD)/rotors.h: configure.py ../mechanical/geometry.json
	python3 configure.py geometry "$@"

# Always re-link on an explicit make so changes between paired/unpaired builds cannot reuse an old key.
$(BUILD)/omni2.elf: FORCE $(SRC) board.h flight.h radio.h link.h stm32f405.ld $(BUILD)/rotors.h $(PAIR_HEADER)
	$(CC_ARM) $(FLAGS) -g3 -nostartfiles -Tstm32f405.ld -Wl,--gc-sections,-Map,$(BUILD)/omni2.map $(SRC) -lm -lc -lgcc -o "$@"
	$(CROSS)size "$@"

$(BUILD)/omni2.bin: $(BUILD)/omni2.elf
	$(CROSS)objcopy -O binary "$<" "$@"

$(BUILD)/check: flight.c flight.h check.c $(BUILD)/rotors.h radio.h
	$(CC) -std=c11 -O2 -Wall -Wextra -Werror -I$(BUILD) flight.c check.c -lm -o "$(BUILD)/check"

hostcheck: $(BUILD)/check
	"$(BUILD)/check"

check-cal: $(BUILD)/check
	"$(BUILD)/check" "$(CAL)"
