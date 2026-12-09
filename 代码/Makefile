CC := $(shell xcrun --find clang 2>/dev/null || which clang)
LD := $(shell xcrun --find ld 2>/dev/null || which ld)
HOST_CC ?= cc
PYTHON ?= python3
BUILD_DIR ?= .build

INCLUDES := -IStart -ISystem -IHARDWARE/MOTOR -IHARDWARE/SENSOR -IControl -IUser
CFLAGS := -target armv7m-apple-ios -std=c11 -Os -g -ffreestanding \
          -fno-pic -fno-pie -fno-stack-protector -fno-common \
          -DMOTOR_PINOUT=1 -DMOTOR_SLOW_DECAY=1 \
          -Wall -Wextra -Werror -MMD -MP
LDFLAGS := -arch armv7m -static -e _Reset_Handler -u _vector_table -dead_strip -no_uuid \
           -segalign 0x20 -segaddr __VECTORS 0x08000000 -segaddr __TEXT 0x08000400 \
           -segaddr __DATA 0x20000000

SRCS := Start/startup.c \
        System/sys_tick.c \
        System/debug_uart.c \
        System/vision_uart.c \
        HARDWARE/MOTOR/motor_stm32.c \
        HARDWARE/SENSOR/r08_avoidance.c \
        Control/car_control.c \
        Control/car_drive.c \
        Control/line_follow.c \
        Control/line_follow_motor.c \
        User/stm32f1xx_it.c \
        User/main.c

OBJS := $(patsubst %.c,$(BUILD_DIR)/%.o,$(SRCS))

all: car_firmware.hex

car_firmware.hex: $(BUILD_DIR)/car_firmware.macho Start/macho_to_hex.py
	$(PYTHON) Start/macho_to_hex.py $< $@

$(BUILD_DIR)/car_firmware.macho: $(OBJS) Makefile
	$(LD) $(LDFLAGS) -o $@ $(OBJS)

$(BUILD_DIR)/%.o: %.c Makefile
	@mkdir -p $(dir $@)
	$(CC) $(INCLUDES) $(CFLAGS) -c $< -o $@

test: $(BUILD_DIR)/test_line_follow $(BUILD_DIR)/test_avoidance
	$(BUILD_DIR)/test_line_follow
	$(BUILD_DIR)/test_avoidance

$(BUILD_DIR)/test_line_follow: Tests/test_line_follow.c Control/line_follow.c
	@mkdir -p $(BUILD_DIR)
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -IControl $^ -o $@

$(BUILD_DIR)/test_avoidance: Tests/test_avoidance.c Control/car_control.c Control/car_drive.c
	@mkdir -p $(BUILD_DIR)
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -IHARDWARE/MOTOR -IControl $^ -o $@

clean:
	rm -rf $(BUILD_DIR) car_firmware.hex

-include $(OBJS:.o=.d)

.PHONY: all test clean
