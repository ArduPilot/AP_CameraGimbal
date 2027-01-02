# The flash writer that runs from RAM. Run through tools/dev.mk. Only the file named here is in it.
ARM_PREFIX ?= /opt/gcc-arm-none-eabi-10-2020-q4-major/bin/arm-none-eabi-
OUT ?= build/siyi_a8_flash_writer
A8 = gimbal_mcu/boards/siyi_a8
WRITER ?= $(A8)/flash_writer/flash_writer.cpp
# IMAGE_END has no meaning here.
FLAGS = -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -Os -g -ffunction-sections -fdata-sections -fno-common \
	-Wall -Wextra -Werror -Igimbal_mcu -I$(A8) -std=gnu++17 -fno-exceptions -fno-rtti -fno-threadsafe-statics \
	-fno-if-conversion -fno-if-conversion2 -ffile-prefix-map=$(CURDIR)=. -DSIYI_A8_IMAGE_END=0

$(OUT)/flash_writer.bin: $(WRITER) $(A8)/registers.h $(wildcard $(A8)/flash_writer/*)
	@mkdir -p $(OUT)
	$(ARM_PREFIX)g++ $(FLAGS) -nostartfiles -Wl,--gc-sections -Wl,--fatal-warnings \
		-T $(A8)/flash_writer/flash_writer.ld $(WRITER) -o $(OUT)/flash_writer.elf
	$(ARM_PREFIX)objcopy -O binary $(OUT)/flash_writer.elf $@
	$(ARM_PREFIX)size $(OUT)/flash_writer.elf
