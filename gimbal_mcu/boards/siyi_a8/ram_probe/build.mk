# The sensor test that runs from RAM. Run through tools/dev.mk. Only the files named here are in it.
ARM_PREFIX ?= /opt/gcc-arm-none-eabi-10-2020-q4-major/bin/arm-none-eabi-
OUT ?= build/siyi_a8_ram_probe
A8 = gimbal_mcu/boards/siyi_a8
PROBE ?= $(A8)/ram_probe/ram_probe.cpp
SOURCES = $(PROBE) $(A8)/clock.cpp $(A8)/sensors.cpp $(A8)/adc.cpp
# No conditional register stores: see the board's build.mk. IMAGE_END has no meaning here.
FLAGS = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os -g -ffunction-sections -fdata-sections \
	-fno-common -ffp-contract=off -Wall -Wextra -Werror -Wdouble-promotion -Igimbal_mcu -Iinclude -I$(A8) \
	-std=gnu++17 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-if-conversion -fno-if-conversion2 \
	-ffile-prefix-map=$(CURDIR)=. -DSIYI_A8_RAM_PROBE=1 -DSIYI_A8_IMAGE_END=0

$(OUT)/ram_probe.bin: $(SOURCES) $(wildcard $(A8)/*.h $(A8)/ram_probe/* gimbal_mcu/core/*.h gimbal_mcu/drivers/*.h)
	@mkdir -p $(OUT)
	$(ARM_PREFIX)g++ $(FLAGS) -nostartfiles -Wl,--gc-sections -Wl,--fatal-warnings -Wl,-Map,$(OUT)/ram_probe.map \
		-T $(A8)/ram_probe/ram_probe.ld $(SOURCES) -o $(OUT)/ram_probe.elf
	$(ARM_PREFIX)objcopy -O binary $(OUT)/ram_probe.elf $@
	$(ARM_PREFIX)size $(OUT)/ram_probe.elf
