# Share pinned CMSIS and memory layout with the other MB1364 example.
H7 := ../../usb-node-stm32h7
DEV := $(H7)/lib/cmsis_device_h7
CORE := $(H7)/lib/cmsis_core/CMSIS/Core/Include
FLAGS := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -DSTM32H753xx \
         -I.. -I$(DEV)/Include -I$(CORE) -O2 -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections
SRC := main.c bus.c ../env.c $(H7)/syscalls.c $(DEV)/Source/Templates/system_stm32h7xx.c \
       $(DEV)/Source/Templates/gcc/startup_stm32h753xx.s
BIN := build/process-node-h753
all: $(BIN).bin
$(BIN).bin: $(BIN).elf
	arm-none-eabi-objcopy -O binary $< $@
$(BIN).elf: $(SRC) bus.h ../env.h ../bmp280_comp.h $(H7)/link.ld Makefile
	mkdir -p build
	arm-none-eabi-gcc $(FLAGS) $(SRC) -T$(H7)/link.ld -Wl,--gc-sections --specs=nano.specs --specs=nosys.specs -o $@
	arm-none-eabi-size $@
.PHONY: all deps
deps:
	$(MAKE) -C $(H7) deps
