# Omi CV1 FCT Firmware — Makefile
#
# Prerequisites:
#   - NCS v2.9.0 installed (west init + west update done)
#   - Zephyr SDK 0.16.8
#   - J-Link software (nrfjprog) for flashing
#
# Quick start:
#   make build          # build firmware
#   make flash          # flash to device (auto-detects J-Link)
#   make flash SERIAL=69730329   # flash to specific J-Link
#   make monitor        # open UART console
#   make clean          # remove build dir
#   make all            # build + flash + monitor

BOARD       := omi/nrf5340/cpuapp
BUILD_DIR   := build
APP_HEX     := $(BUILD_DIR)/merged.hex
NET_HEX     := $(BUILD_DIR)/merged_CPUNET.hex
CMAKE_EXTRA := -DCMAKE_POLICY_VERSION_MINIMUM=3.5
UART_BAUD   := 230400

# J-Link serial number (optional, auto-detects if one probe connected)
SERIAL      ?=
NRFJPROG    := nrfjprog -f NRF53 $(if $(SERIAL),--snr $(SERIAL),)

# UART device (macOS: J-Link VCOM, Linux: ttyACM)
UART_DEV    ?= $(shell ls /dev/cu.usbmodem*1 2>/dev/null | head -1)
ifeq ($(UART_DEV),)
UART_DEV    := $(shell ls /dev/ttyACM0 2>/dev/null | head -1)
endif

.PHONY: build flash flash-app flash-net recover reset monitor clean all info

# --- Build ---

build:
	west build -b $(BOARD) . -d $(BUILD_DIR) --sysbuild $(CMAKE_EXTRA)
	@echo ""
	@echo "=== Build complete ==="
	@arm-zephyr-eabi-size $(BUILD_DIR)/app/zephyr/zephyr.elf 2>/dev/null || true
	@echo "APP hex: $$(du -h $(APP_HEX) | cut -f1)"
	@echo "NET hex: $$(du -h $(NET_HEX) | cut -f1)"

# --- Flash ---

flash: flash-app flash-net reset
	@echo "=== Flash complete ==="

flash-app:
	@test -f "$(APP_HEX)" || { echo "ERROR: run 'make build' first"; exit 1; }
	$(NRFJPROG) --coprocessor CP_APPLICATION --recover
	$(NRFJPROG) --coprocessor CP_APPLICATION --program $(APP_HEX) --chiperase --verify
	@echo "APP core flashed OK"

flash-net:
	@test -f "$(NET_HEX)" || { echo "ERROR: run 'make build' first"; exit 1; }
	$(NRFJPROG) --coprocessor CP_NETWORK --recover
	$(NRFJPROG) --coprocessor CP_NETWORK --program $(NET_HEX) --chiperase --verify
	@echo "NET core flashed OK"

# --- Device control ---

recover:
	$(NRFJPROG) --coprocessor CP_APPLICATION --recover
	$(NRFJPROG) --coprocessor CP_NETWORK --recover
	@echo "Both cores recovered (APPROTECT cleared)"

reset:
	-pkill -9 -f jlinkarm_nrf 2>/dev/null
	-pkill -9 -f JLinkGUIServer 2>/dev/null
	sleep 1
	$(NRFJPROG) --reset
	@echo "Device reset"

monitor:
	@test -n "$(UART_DEV)" || { echo "ERROR: no UART device found (set UART_DEV=/dev/...)"; exit 1; }
	@echo "Connecting to $(UART_DEV) at $(UART_BAUD) baud (Ctrl-A then Ctrl-X to exit)"
	picocom -b $(UART_BAUD) $(UART_DEV)

# --- Info ---

info:
	@echo "Board:     $(BOARD)"
	@echo "Build dir: $(BUILD_DIR)"
	@echo "J-Link:    $(if $(SERIAL),$(SERIAL),auto-detect)"
	@echo "UART:      $(UART_DEV)"
	@echo ""
	@$(NRFJPROG) --com 2>/dev/null || echo "(no J-Link connected)"

# --- Utilities ---

clean:
	rm -rf $(BUILD_DIR)

all: build flash monitor
