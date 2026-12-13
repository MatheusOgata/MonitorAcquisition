
# Yocto SDK
SDK_ENV := /opt/poky/5.0.16/environment-setup-cortexa7t2hf-neon-vfpv4-poky-linux-gnueabi
SHELL := /bin/bash
.SHELLFLAGS := -c

# Build output
BUILD_DIR   := build
RELEASE_DIR := $(BUILD_DIR)/release
TARGET_NAME := monitor-acquisition
TARGET      := $(RELEASE_DIR)/$(TARGET_NAME)

# Modules: each one has <module>/inc and <module>/src
ACQUISITION_DIR   := acquisition
CONFIG_DIR        := config
INTERFACES_DIR    := interfaces
COMMUNICATION_DIR := communication
DEBUG_DIR         := debug
DRIVERS_DIR       := drivers
PROCESSING_DIR    := processing

MODULES := $(ACQUISITION_DIR) \
           $(CONFIG_DIR) \
           $(INTERFACES_DIR) \
           $(COMMUNICATION_DIR) \
           $(DEBUG_DIR) \
           $(DRIVERS_DIR) \
           $(PROCESSING_DIR)

# Include paths
CPPFLAGS += $(foreach module,$(MODULES),-I$(module)/inc)

# Compiler flags
CFLAGS += -std=c11 -Wall -Wextra -Wpedantic

# Linker flags and libraries
LDFLAGS +=
LDLIBS  += -lgpiod -lm

# Source files
SRCS := main.c \
        $(ACQUISITION_DIR)/src/acquisition_handler.c \
        $(CONFIG_DIR)/src/app_config.c \
        $(INTERFACES_DIR)/src/gpio_events.c \
        $(INTERFACES_DIR)/src/i2c_bus.c \
        $(COMMUNICATION_DIR)/src/monitor_interface.c \
        $(DEBUG_DIR)/src/sample_rate_monitor.c \
        $(DEBUG_DIR)/src/ppg_raw_ir_logger.c \
        $(DRIVERS_DIR)/src/max30100.c \
        $(DRIVERS_DIR)/src/ads1115.c \
        $(PROCESSING_DIR)/src/ppg_processing.c \
        $(PROCESSING_DIR)/src/ecg_processing.c


# Object files: preserve module directories, but not src/
OBJS := $(BUILD_DIR)/main.o \
        $(foreach module,$(MODULES),\
        $(patsubst $(module)/src/%.c,$(BUILD_DIR)/$(module)/%.o,\
        $(filter $(module)/src/%.c,$(SRCS))))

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

# Compile module sources (one rule per module)
define MODULE_RULE
$(BUILD_DIR)/$(1)/%.o: $(1)/src/%.c
	mkdir -p $(BUILD_DIR)/$(1)
	$$(SDK_RUN) $$$${CC} $$(CPPFLAGS) $$(CFLAGS) -c $$< -o $$@
endef

$(foreach module,$(MODULES),$(eval $(call MODULE_RULE,$(module))))

# Clean build artifacts
clean:
	rm -rf $(BUILD_DIR)

.PHONY: all clean
