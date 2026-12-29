TARGET = drone_freertos_fc
CC     = arm-none-eabi-gcc
OBJCPY = arm-none-eabi-objcopy
SIZE   = arm-none-eabi-size

CPU_FLAGS = -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
CFLAGS    = $(CPU_FLAGS) -std=c11 -O2 -Wall -Wextra -ffunction-sections -fdata-sections
INCLUDES  = -Iinclude -Idrivers -Iflight -Isystem -Ithird_party/FreeRTOS-Kernel/include
LDFLAGS   = $(CPU_FLAGS) -Wl,--gc-sections -Wl,-Map=$(TARGET).map -lm

SRCS = \
	src/main.c \
	drivers/hal_bsp.c \
	drivers/imu_icm42688.c \
	drivers/baro_bmp388.c \
	drivers/mag_ist8310.c \
	drivers/gps_ublox.c \
	drivers/rc_crsf.c \
	drivers/esc_dshot.c \
	flight/attitude_ekf.c \
	flight/notch_filter.c \
	flight/pid_controller.c \
	flight/mixer_nav.c \
	system/flight_fsm.c \
	system/telemetry_mavlink.c \
	system/blackbox_logger.c \
	system/cli_config.c

OBJS = $(SRCS:.c=.o)

all: $(TARGET).elf $(TARGET).bin

$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

%.o: %.c
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCPY) -O binary $< $@

clean:
	rm -f $(OBJS) $(TARGET).elf $(TARGET).bin $(TARGET).map

.PHONY: all clean
