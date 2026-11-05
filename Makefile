
# Yocto SDK
SDK_ENV := /opt/poky/5.0.16/environment-setup-cortexa7t2hf-neon-vfpv4-poky-linux-gnueabi
SHELL := /bin/bash
.SHELLFLAGS := -c

# Build output
BUILD_DIR   := build
RELEASE_DIR := $(BUILD_DIR)/release
TARGET_NAME := monitor-acquisition
TARGET      := $(RELEASE_DIR)/$(TARGET_NAME)

ACQUISITION_DIR := acquisition
DRIVERS_DIR     := drivers
PROCESSING_DIR  := processing

# Include paths
CPPFLAGS += -I$(ACQUISITION_DIR)/inc \
            -I$(DRIVERS_DIR)/inc \
            -I$(PROCESSING_DIR)/inc

# Compiler flags
CFLAGS += -std=c11 -Wall -Wextra -Wpedantic

# Linker flags and libraries
LDFLAGS +=
LDLIBS  += -lgpiod -lm

# Source files
SRCS := main.c \
        $(ACQUISITION_DIR)/src/acquisition_handler.c \
        $(ACQUISITION_DIR)/src/monitor_interface.c \
        $(ACQUISITION_DIR)/src/gpio_events.c \
        $(ACQUISITION_DIR)/src/i2c_bus.c \
        $(ACQUISITION_DIR)/src/sample_rate_monitor.c \
        $(ACQUISITION_DIR)/src/ppg_raw_ir_logger.c \
        $(DRIVERS_DIR)/src/max30100.c \
        $(DRIVERS_DIR)/src/ads1115.c \
        $(PROCESSING_DIR)/src/signal_processing.c


# Object files: preserve module directories, but not src/
OBJS := $(patsubst main.c,$(BUILD_DIR)/main.o,\
        $(filter main.c,$(SRCS))) \
        $(patsubst $(ACQUISITION_DIR)/src/%.c,$(BUILD_DIR)/$(ACQUISITION_DIR)/%.o,\
        $(filter $(ACQUISITION_DIR)/src/%.c,$(SRCS))) \
        $(patsubst $(DRIVERS_DIR)/src/%.c,$(BUILD_DIR)/$(DRIVERS_DIR)/%.o,\
        $(filter $(DRIVERS_DIR)/src/%.c,$(SRCS))) \
        $(patsubst $(PROCESSING_DIR)/src/%.c,$(BUILD_DIR)/$(PROCESSING_DIR)/%.o,\
        $(filter $(PROCESSING_DIR)/src/%.c,$(SRCS)))

# Load the SDK environment for compiler and linker
SDK_RUN = source "$(SDK_ENV)" &&

# Default target
all: $(TARGET)

# Link final executable
$(TARGET): $(OBJS)
	mkdir -p $(RELEASE_DIR)
	$(SDK_RUN) $${CC} $(LDFLAGS) -o $@ $^ $(LDLIBS)
	@echo ""
	@echo -e "\033[1;32m##### Build completed successfully! ##### \033[0m"
	@echo "Output: $(TARGET)"
	@echo ""

# Compile main.c
$(BUILD_DIR)/main.o: main.c
	mkdir -p $(BUILD_DIR)
	$(SDK_RUN) $${CC} $(CPPFLAGS) $(CFLAGS) -c $< -o $@

# Compile acquisition sources
$(BUILD_DIR)/$(ACQUISITION_DIR)/%.o: $(ACQUISITION_DIR)/src/%.c
	mkdir -p $(BUILD_DIR)/$(ACQUISITION_DIR)
	$(SDK_RUN) $${CC} $(CPPFLAGS) $(CFLAGS) -c $< -o $@

# Compile driver sources
$(BUILD_DIR)/$(DRIVERS_DIR)/%.o: $(DRIVERS_DIR)/src/%.c
	mkdir -p $(BUILD_DIR)/$(DRIVERS_DIR)
	$(SDK_RUN) $${CC} $(CPPFLAGS) $(CFLAGS) -c $< -o $@

# Compile processing sources
$(BUILD_DIR)/$(PROCESSING_DIR)/%.o: $(PROCESSING_DIR)/src/%.c
	mkdir -p $(BUILD_DIR)/$(PROCESSING_DIR)
	$(SDK_RUN) $${CC} $(CPPFLAGS) $(CFLAGS) -c $< -o $@

# Clean build artifacts
clean:
	rm -rf $(BUILD_DIR)

.PHONY: all clean
