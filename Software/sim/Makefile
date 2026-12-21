CC      ?= gcc
CFLAGS  ?= -std=c11 -Wall -Wextra -O2 -g -D_POSIX_C_SOURCE=200809L
LDFLAGS ?= -lm -lpthread

INCLUDES := \
	-Isim \
	-Isim/freertos_shim \
	-Ibsp \
	-Ibsp/IO \
	-Ibsp/motion \
	-Ibsp/power \
	-Ibsp/sensors \
	-Iapp \
	-Iapp/app_io \
	-Iapp/app_motion \
	-Iapp/app_power \
	-Iapp/app_sensors \
	-Iapp/app_test

SRCS := \
	sim/sim_main.c \
	sim/bsp_sim.c \
	sim/freertos_shim/task.c \
	app/app.c \
	app/app_io/app_io.c \
	app/app_motion/app_motion.c \
	app/app_power/app_power.c \
	app/app_sensors/app_sensors.c \
	app/app_test/app_test.c

TARGET := sim/redoubot_sim

.PHONY: all run test interactive gui clean

all: $(TARGET)

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) $(INCLUDES) $(SRCS) -o $(TARGET) $(LDFLAGS)

run: $(TARGET)
	./$(TARGET)

test: $(TARGET)
	./$(TARGET) --tests

interactive: $(TARGET)
	./$(TARGET) --interactive

gui: $(TARGET)
	python3 sim/gui.py

clean:
	rm -f $(TARGET)
