# Bare-metal STM32H753ZIT6 (NUCLEO-H753ZI) firmware build
CXX     := arm-none-eabi-g++
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

BUILD   := build
TARGET  := $(BUILD)/navpod_h753

CPUFLAGS := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
CXXFLAGS := $(CPUFLAGS) -std=c++23 -O2 -g3 -fno-math-errno \
            -Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion -Wshadow \
            -fno-exceptions -fno-rtti -fno-threadsafe-statics \
            -ffunction-sections -fdata-sections -MMD -MP \
            -I../.. -I.
LDFLAGS  := $(CPUFLAGS) -T stm32h753.ld -Wl,--gc-sections -Wl,-Map=$(TARGET).map \
            -nostartfiles --specs=nano.specs --specs=nosys.specs -lm

SRCS := startup.cpp main.cpp
OBJS := $(patsubst %.cpp,$(BUILD)/%.o,$(SRCS))

.PHONY: all clean flash size

all: $(TARGET).elf $(TARGET).bin size

-include $(OBJS:.o=.d)

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/%.o: %.cpp Makefile | $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(TARGET).elf: $(OBJS) stm32h753.ld
	$(CXX) $(OBJS) $(LDFLAGS) -o $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

size: $(TARGET).elf
	$(SIZE) --format=berkeley $<

flash: $(TARGET).elf
	openocd -f board/st_nucleo_h743zi.cfg \
	  -c "reset_config srst_only connect_assert_srst" \
	  -c "program $(TARGET).elf verify reset exit"

clean:
	rm -rf $(BUILD)
