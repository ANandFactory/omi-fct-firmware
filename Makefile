# Omi CV1 FCT Firmware
#
# First time:   make setup       (one-time, ~15 min — installs NCS + SDK)
# Daily:        make build       (incremental ~10s, clean ~60s)
#               make flash       (programs both cores)
#               make test        (runs autotest, prints PASS/FAIL)
#               make all         (build + flash + test)

# ─── Config ───────────────────────────────────────────────────────────

BOARD       := omi/nrf5340/cpuapp
BUILD_DIR   := build
APP_HEX     := $(BUILD_DIR)/merged.hex
NET_HEX     := $(BUILD_DIR)/merged_CPUNET.hex
CMAKE_EXTRA := -DCMAKE_POLICY_VERSION_MINIMUM=3.5
UART_BAUD   := 230400
NCS_VERSION := v2.9.0
SDK_VERSION := 0.16.8

# J-Link serial (leave empty to auto-detect)
SERIAL      ?=
NRFJPROG    := nrfjprog -f NRF53 $(if $(SERIAL),--snr $(SERIAL),)

# UART device (auto-detect macOS then Linux)
UART_DEV    ?= $(shell ls /dev/cu.usbmodem*1 2>/dev/null | head -1)
ifeq ($(UART_DEV),)
UART_DEV    := $(shell ls /dev/ttyACM0 2>/dev/null | head -1)
endif

.PHONY: setup build flash flash-app flash-net test monitor recover reset clean info all help

# ─── Setup (one-time) ────────────────────────────────────────────────

setup:
	@echo "=== Checking prerequisites ==="
	@command -v west  >/dev/null 2>&1 || { echo "Installing west..."; pip3 install west; }
	@command -v cmake >/dev/null 2>&1 || { echo "ERROR: cmake not found — install via brew/apt"; exit 1; }
	@command -v ninja >/dev/null 2>&1 || { echo "ERROR: ninja not found — install via brew/apt"; exit 1; }
	@command -v dtc   >/dev/null 2>&1 || { echo "ERROR: dtc not found — install via brew/apt"; exit 1; }
	@echo ""
	@echo "=== Checking Zephyr SDK ==="
	@if [ ! -d "$(HOME)/zephyr-sdk-$(SDK_VERSION)" ]; then \
		echo "Zephyr SDK not found. Download from:"; \
		echo "  https://github.com/zephyrproject-rtos/sdk-ng/releases/tag/v$(SDK_VERSION)"; \
		echo "  Extract to ~/zephyr-sdk-$(SDK_VERSION)/ and run setup.sh"; \
		exit 1; \
	fi
	@echo "  Zephyr SDK $(SDK_VERSION) OK"
	@echo ""
	@echo "=== Fetching NCS $(NCS_VERSION) + BSP (this takes ~15 min first time) ==="
	@if [ ! -f "../.west/config" ]; then \
		echo "ERROR: run from inside 'app/' after west init:"; \
		echo "  mkdir omi-fct && cd omi-fct"; \
		echo "  west init -m <repo-url>"; \
		echo "  west update"; \
		echo "  cd app && make setup"; \
		exit 1; \
	fi
	west update
	@echo ""
	@echo "=== Setup complete ==="
	@echo "Run: make build"

# ─── Build ────────────────────────────────────────────────────────────

build:
	west build -b $(BOARD) . -d $(BUILD_DIR) --sysbuild $(CMAKE_EXTRA)
	@echo ""
	@echo "=== Build complete ==="
	@arm-zephyr-eabi-size $(BUILD_DIR)/app/zephyr/zephyr.elf 2>/dev/null || true
	@echo "APP: $$(du -h $(APP_HEX) | cut -f1)  NET: $$(du -h $(NET_HEX) | cut -f1)"

# ─── Flash ────────────────────────────────────────────────────────────

flash: flash-app flash-net reset
	@echo "=== Flash complete ==="

flash-app:
	@test -f "$(APP_HEX)" || { echo "ERROR: run 'make build' first"; exit 1; }
	$(NRFJPROG) --coprocessor CP_APPLICATION --recover
	$(NRFJPROG) --coprocessor CP_APPLICATION --program $(APP_HEX) --chiperase --verify
	@echo "APP core: OK"

flash-net:
	@test -f "$(NET_HEX)" || { echo "ERROR: run 'make build' first"; exit 1; }
	$(NRFJPROG) --coprocessor CP_NETWORK --recover
	$(NRFJPROG) --coprocessor CP_NETWORK --program $(NET_HEX) --chiperase --verify
	@echo "NET core: OK"

# ─── Test ─────────────────────────────────────────────────────────────

test:
	@test -n "$(UART_DEV)" || { echo "ERROR: no UART device — set UART_DEV=/dev/..."; exit 1; }
	@echo "=== Running autotest on $(UART_DEV) ==="
	@echo "autotest" | picocom -b $(UART_BAUD) --noreset -qx 30000 $(UART_DEV) 2>/dev/null | \
		tee /tmp/fct-result.log | grep -E "^TEST |^FCT_"
	@echo ""
	@grep -q "FCT_END PASS" /tmp/fct-result.log && echo "RESULT: PASS" || echo "RESULT: FAIL (see /tmp/fct-result.log)"

# ─── Device control ──────────────────────────────────────────────────

recover:
	$(NRFJPROG) --coprocessor CP_APPLICATION --recover
	$(NRFJPROG) --coprocessor CP_NETWORK --recover
	@echo "Both cores recovered (APPROTECT cleared)"

reset:
	@-pkill -9 -f jlinkarm_nrf 2>/dev/null; true
	@-pkill -9 -f JLinkGUIServer 2>/dev/null; true
	@sleep 1
	$(NRFJPROG) --reset
	@echo "Device reset"

monitor:
	@test -n "$(UART_DEV)" || { echo "ERROR: no UART device — set UART_DEV=/dev/..."; exit 1; }
	@echo "$(UART_DEV) @ $(UART_BAUD) baud — Ctrl-A then Ctrl-X to exit"
	picocom -b $(UART_BAUD) $(UART_DEV)

# ─── Info ─────────────────────────────────────────────────────────────

info:
	@echo "Board:  $(BOARD)"
	@echo "Build:  $(BUILD_DIR)"
	@echo "J-Link: $(if $(SERIAL),$(SERIAL),auto)"
	@echo "UART:   $(or $(UART_DEV),(not found))"
	@echo ""
	@$(NRFJPROG) --ids 2>/dev/null && echo "" || echo "(no J-Link connected)"
	@$(NRFJPROG) --com 2>/dev/null || true

# ─── Utilities ────────────────────────────────────────────────────────

clean:
	rm -rf $(BUILD_DIR)

all: build flash test

help:
	@echo "Omi CV1 FCT Firmware"
	@echo ""
	@echo "  make setup          Check tools + fetch NCS (one-time)"
	@echo "  make build          Build firmware"
	@echo "  make flash          Flash to device (both cores)"
	@echo "  make test           Run autotest, print PASS/FAIL"
	@echo "  make monitor        Interactive UART shell"
	@echo "  make all            build + flash + test"
	@echo ""
	@echo "  make flash SERIAL=69730329   Flash specific J-Link"
	@echo "  make monitor UART_DEV=/dev/ttyACM0"
	@echo "  make recover        Clear APPROTECT on both cores"
	@echo "  make reset          Software reset device"
	@echo "  make info           Show board, J-Link, UART status"
	@echo "  make clean          Remove build directory"
