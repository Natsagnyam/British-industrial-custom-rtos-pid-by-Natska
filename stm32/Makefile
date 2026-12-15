TARGET      := bldc_control_natska
BUILD_DIR   := build

CC          := arm-none-eabi-gcc
OBJCOPY     := arm-none-eabi-objcopy
OBJDUMP     := arm-none-eabi-objdump
SIZE        := arm-none-eabi-size

STARTUP_ASM ?= startup_stm32f302x8.s
LDSCRIPT    ?= STM32F302R8Tx_FLASH.ld

C_SRCS := \
	src/main.c \
	src/MultiTasking_BLDC.c \
	src/bldc_pid_can.c \
	src/stm32f302_hw.c \
	src/runtime_detector.c \
	src/cli_500ms.c \

INC_DIRS := -Iinclude

COMM_MODE   ?= 1
ENABLE_ID   ?= 0
PHASE_SHIFT ?= 2U

DEFS := \
	-DSTM32F302x8 \
	-DMOTOR_COMM_MODE=$(COMM_MODE) \
	-DENABLE_INT_DIFF_TERMS=$(ENABLE_ID) \
	-DPHASE_SHIFT_MULTITASK=$(PHASE_SHIFT)

MCU_FLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard

CFLAGS := $(MCU_FLAGS) $(DEFS) $(INC_DIRS) \
	-std=c11 -O2 -g3 \
	-Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion \
	-ffunction-sections -fdata-sections -fno-common -fstack-usage

ASFLAGS := $(MCU_FLAGS) -g3

LDFLAGS := $(MCU_FLAGS) -T$(LDSCRIPT) \
	-Wl,--gc-sections \
	-Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref \
	--specs=nano.specs --specs=nosys.specs

OBJS := $(addprefix $(BUILD_DIR)/,$(C_SRCS:.c=.o))
ifneq ($(wildcard $(STARTUP_ASM)),)
OBJS += $(BUILD_DIR)/$(notdir $(STARTUP_ASM:.s=.o))
endif

.PHONY: all clean flash flash-stlink disasm detector-check

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin $(BUILD_DIR)/$(TARGET).hex
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

detector-check:
	$(CC) $(MCU_FLAGS) $(DEFS) $(INC_DIRS) -std=c11 -O2 -Wall -Wextra -Werror -c src/runtime_detector.c -o /tmp/runtime_detector.o

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

disasm: $(BUILD_DIR)/$(TARGET).elf
	$(OBJDUMP) -d -S $< > $(BUILD_DIR)/$(TARGET).list

flash: $(BUILD_DIR)/$(TARGET).elf
	openocd -f interface/stlink.cfg -f target/stm32f3x.cfg \
		-c "program $< verify reset exit"

flash-stlink: $(BUILD_DIR)/$(TARGET).bin
	st-flash --reset write $< 0x08000000

clean:
	rm -rf $(BUILD_DIR) /tmp/runtime_detector.o