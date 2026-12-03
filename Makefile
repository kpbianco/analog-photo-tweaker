TOOLCHAIN ?= arm-none-eabi-
CC := $(TOOLCHAIN)gcc
ARCH := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
INC := -Iinclude -isystem vendor/cmsis_core -isystem vendor/st_device -isystem vendor/fatfs
CFLAGS := $(ARCH) $(INC) -DSTM32H753xx -DUSE_PWR_LDO_SUPPLY -std=c11 -Os -g3 -ffunction-sections -fdata-sections -fno-builtin -fno-common -Wall -Wextra -Wshadow -Wconversion -Werror

UNITS := main platform app analog analog_hw display bench_protocol bench_uart diagnostic_logic act_core act_effects act_storage ff system_stm32h7xx memory startup
OBJ := $(addprefix build/,$(addsuffix .o,$(UNITS)))

.PHONY: all
all: build/firmware.hex

build:
	@mkdir -p build

$(OBJ): Makefile | build
# Keep the original optimization for the timing-sensitive analog driver.
build/analog_hw.o: CFLAGS += -O2

build/%.o: src/%.c
	$(CC) $(CFLAGS) -MMD -MP -c "$<" -o "$@"

build/ff.o: vendor/fatfs/ff.c
	$(CC) $(CFLAGS) -Wno-error -Wno-conversion -Wno-sign-conversion -Wno-unused-parameter -MMD -MP -c "$<" -o "$@"

build/startup.o: src/startup.s
	$(CC) $(ARCH) -DSTM32H753xx -x assembler-with-cpp -c "$<" -o "$@"

build/firmware.elf: $(OBJ) stm32h753.ld
	$(CC) $(ARCH) -nostdlib -Wl,--gc-sections -Tstm32h753.ld $(OBJ) -lgcc -o "$@"

build/firmware.hex: build/firmware.elf
	$(TOOLCHAIN)objcopy -O ihex "$<" "$@"

-include $(OBJ:.o=.d)
