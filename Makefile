# Omi CV1 FCT Firmware
#
# First time:   make doctor      (check everything is ready)
#               make setup       (fetch NCS + BSP, ~15 min)
# Daily:        make build       (incremental ~10s, clean ~60s)
#               make flash       (programs both cores)
#               make test        (runs autotest, prints PASS/FAIL)
#               make all         (build + flash + test)

# ─── Pinned versions ──────────────────────────────────────────────────
# Change these when upgrading the toolchain. Doctor enforces them.

NCS_VERSION     := v2.9.0
SDK_VERSION     := 0.16.8
JLINK_VERSION   := 8.80
NRFJPROG_MIN    := 10.24
CMAKE_MIN       := 3.20
PYTHON_MIN      := 3.10
WEST_MIN        := 1.0

# ─── Config ───────────────────────────────────────────────────────────

BOARD       := omi/nrf5340/cpuapp
BUILD_DIR   := build
APP_HEX     := $(BUILD_DIR)/merged.hex
NET_HEX     := $(BUILD_DIR)/merged_CPUNET.hex
APP_ELF     := $(BUILD_DIR)/app/zephyr/zephyr.elf
CMAKE_EXTRA := -DCMAKE_POLICY_VERSION_MINIMUM=3.5
UART_BAUD   := 230400
LOG_DIR     := logs

SERIAL      ?=
NRFJPROG    := nrfjprog -f NRF53 $(if $(SERIAL),--snr $(SERIAL),)

UART_DEV    ?= $(shell ls /dev/cu.usbmodem*1 2>/dev/null | head -1)
ifeq ($(UART_DEV),)
UART_DEV    := $(shell ls /dev/ttyACM0 2>/dev/null | head -1)
endif

TIMESTAMP   := $(shell date +%Y%m%d-%H%M%S)
GREEN       := \033[32m
RED         := \033[31m
YELLOW      := \033[33m
CYAN        := \033[36m
BOLD        := \033[1m
RESET       := \033[0m
OK          := $(GREEN)✓$(RESET)
FAIL        := $(RED)✗$(RESET)
WARN        := $(YELLOW)!$(RESET)

.PHONY: doctor setup build rebuild flash flash-app flash-net test test-rf \
        test-acoustic test-slt monitor log recover reset read-id erase \
        size menuconfig clean info all help

# ─── Doctor ───────────────────────────────────────────────────────────

doctor:
	@ERRORS=0; \
	echo ""; \
	echo "$(BOLD)  Toolchain$(RESET)"; \
	echo "  ──────────────────────────────────────"; \
	if command -v west >/dev/null 2>&1; then \
		V=$$(west --version 2>/dev/null | grep -oE '[0-9]+\.[0-9]+\.[0-9]+' | head -1); \
		if printf '%s\n%s' "$(WEST_MIN)" "$$V" | sort -V | head -1 | grep -qx "$(WEST_MIN)"; then \
			echo "  $(OK) west: $$V (>= $(WEST_MIN))"; \
		else \
			echo "  $(FAIL) west: $$V — need >= $(WEST_MIN), run: pip3 install --upgrade west"; ERRORS=$$((ERRORS+1)); \
		fi; \
	else \
		echo "  $(FAIL) west: not found — pip3 install west"; ERRORS=$$((ERRORS+1)); \
	fi; \
	if command -v cmake >/dev/null 2>&1; then \
		V=$$(cmake --version 2>/dev/null | grep -oE '[0-9]+\.[0-9]+' | head -1); \
		if printf '%s\n%s' "$(CMAKE_MIN)" "$$V" | sort -V | head -1 | grep -qx "$(CMAKE_MIN)"; then \
			echo "  $(OK) cmake: $$V (>= $(CMAKE_MIN))"; \
		else \
			echo "  $(FAIL) cmake: $$V — need >= $(CMAKE_MIN)"; ERRORS=$$((ERRORS+1)); \
		fi; \
	else \
		echo "  $(FAIL) cmake: not found — brew install cmake"; ERRORS=$$((ERRORS+1)); \
	fi; \
	if command -v ninja >/dev/null 2>&1; then \
		echo "  $(OK) ninja: $$(ninja --version 2>/dev/null)"; \
	else \
		echo "  $(FAIL) ninja: not found — brew install ninja"; ERRORS=$$((ERRORS+1)); \
	fi; \
	if command -v dtc >/dev/null 2>&1; then \
		echo "  $(OK) dtc: $$(dtc --version 2>/dev/null | grep -oE '[0-9]+\.[0-9]+\.[0-9]+' | head -1)"; \
	else \
		echo "  $(FAIL) dtc: not found — brew install dtc"; ERRORS=$$((ERRORS+1)); \
	fi; \
	if command -v python3 >/dev/null 2>&1; then \
		V=$$(python3 --version 2>/dev/null | grep -oE '[0-9]+\.[0-9]+' | head -1); \
		if printf '%s\n%s' "$(PYTHON_MIN)" "$$V" | sort -V | head -1 | grep -qx "$(PYTHON_MIN)"; then \
			echo "  $(OK) python3: $$V (>= $(PYTHON_MIN))"; \
		else \
			echo "  $(FAIL) python3: $$V — need >= $(PYTHON_MIN)"; ERRORS=$$((ERRORS+1)); \
		fi; \
	else \
		echo "  $(FAIL) python3: not found"; ERRORS=$$((ERRORS+1)); \
	fi; \
	echo ""; \
	echo "$(BOLD)  Zephyr SDK (pinned: $(SDK_VERSION))$(RESET)"; \
	echo "  ──────────────────────────────────────"; \
	if [ -d "$(HOME)/zephyr-sdk-$(SDK_VERSION)" ]; then \
		echo "  $(OK) SDK $(SDK_VERSION): $(HOME)/zephyr-sdk-$(SDK_VERSION)"; \
		if [ -x "$(HOME)/zephyr-sdk-$(SDK_VERSION)/arm-zephyr-eabi/bin/arm-zephyr-eabi-gcc" ]; then \
			echo "  $(OK) arm-zephyr-eabi-gcc: $$($(HOME)/zephyr-sdk-$(SDK_VERSION)/arm-zephyr-eabi/bin/arm-zephyr-eabi-gcc --version 2>/dev/null | head -1)"; \
		else \
			echo "  $(FAIL) arm-zephyr-eabi-gcc: missing — re-run ~/zephyr-sdk-$(SDK_VERSION)/setup.sh"; ERRORS=$$((ERRORS+1)); \
		fi; \
	else \
		echo "  $(FAIL) SDK $(SDK_VERSION): not found at ~/zephyr-sdk-$(SDK_VERSION)/"; \
		echo "       Download: https://github.com/zephyrproject-rtos/sdk-ng/releases/tag/v$(SDK_VERSION)"; \
		ERRORS=$$((ERRORS+1)); \
	fi; \
	echo ""; \
	echo "$(BOLD)  NCS (pinned: $(NCS_VERSION))$(RESET)"; \
	echo "  ──────────────────────────────────────"; \
	if [ -f "../.west/config" ]; then \
		echo "  $(OK) west workspace: $$(cd .. && pwd)"; \
	else \
		echo "  $(FAIL) west workspace: not initialized"; \
		echo "       Run: mkdir omi-fct && cd omi-fct && west init -m <repo> && west update"; \
		ERRORS=$$((ERRORS+1)); \
	fi; \
	if [ -d "../zephyr" ]; then \
		NCS_TAG=$$(cd ../nrf 2>/dev/null && git describe --tags --exact-match 2>/dev/null || echo "unknown"); \
		if echo "$$NCS_TAG" | grep -q "$(NCS_VERSION)"; then \
			echo "  $(OK) nrf (NCS): $$NCS_TAG"; \
		elif [ "$$NCS_TAG" = "unknown" ]; then \
			echo "  $(WARN) nrf (NCS): version unknown — expected $(NCS_VERSION)"; \
		else \
			echo "  $(FAIL) nrf (NCS): $$NCS_TAG — expected $(NCS_VERSION)"; ERRORS=$$((ERRORS+1)); \
		fi; \
	else \
		echo "  $(FAIL) zephyr + nrf: not fetched — run make setup"; ERRORS=$$((ERRORS+1)); \
	fi; \
	if [ -d "../modules/omi-cv1-bsp/boards/omi" ]; then \
		echo "  $(OK) omi-cv1-bsp: present"; \
	else \
		echo "  $(FAIL) omi-cv1-bsp: not fetched — run make setup"; ERRORS=$$((ERRORS+1)); \
	fi; \
	echo ""; \
	echo "$(BOLD)  J-Link + Flash (pinned: J-Link V$(JLINK_VERSION))$(RESET)"; \
	echo "  ──────────────────────────────────────"; \
	if command -v nrfjprog >/dev/null 2>&1; then \
		NRF_V=$$(nrfjprog --version 2>/dev/null | grep -oE '[0-9]+\.[0-9]+' | head -1); \
		if printf '%s\n%s' "$(NRFJPROG_MIN)" "$$NRF_V" | sort -V | head -1 | grep -qx "$(NRFJPROG_MIN)"; then \
			echo "  $(OK) nrfjprog: $$NRF_V (>= $(NRFJPROG_MIN))"; \
		else \
			echo "  $(FAIL) nrfjprog: $$NRF_V — need >= $(NRFJPROG_MIN)"; ERRORS=$$((ERRORS+1)); \
		fi; \
	else \
		echo "  $(FAIL) nrfjprog: not found — install nRF Command Line Tools"; ERRORS=$$((ERRORS+1)); \
	fi; \
	if command -v JLinkExe >/dev/null 2>&1; then \
		JL_V=$$(JLinkExe --version 2>/dev/null | grep -oE 'V[0-9]+\.[0-9]+' | head -1 | tr -d 'V'); \
		if [ -n "$$JL_V" ]; then \
			if printf '%s\n%s' "$(JLINK_VERSION)" "$$JL_V" | sort -V | head -1 | grep -qx "$(JLINK_VERSION)"; then \
				echo "  $(OK) J-Link software: V$$JL_V (>= $(JLINK_VERSION))"; \
			else \
				echo "  $(FAIL) J-Link software: V$$JL_V — need >= V$(JLINK_VERSION)"; ERRORS=$$((ERRORS+1)); \
			fi; \
		else \
			echo "  $(WARN) J-Link software: version unknown"; \
		fi; \
	else \
		echo "  $(FAIL) JLinkExe: not found — install SEGGER J-Link Software"; ERRORS=$$((ERRORS+1)); \
	fi; \
	if command -v picocom >/dev/null 2>&1; then \
		echo "  $(OK) picocom: installed"; \
	else \
		echo "  $(WARN) picocom: not found — brew install picocom (needed for monitor/test)"; \
	fi; \
	echo ""; \
	echo "$(BOLD)  Hardware$(RESET)"; \
	echo "  ──────────────────────────────────────"; \
	if command -v nrfjprog >/dev/null 2>&1; then \
		PROBES=$$(nrfjprog --ids 2>/dev/null | grep -c .); \
		if [ "$$PROBES" -gt 0 ]; then \
			echo "  $(OK) J-Link probe: $$PROBES connected"; \
			nrfjprog --ids 2>/dev/null | while read id; do echo "       serial: $$id"; done; \
		else \
			echo "  $(WARN) J-Link probe: none detected (connect USB)"; \
		fi; \
		VTREF=$$(nrfjprog --readregs 2>/dev/null | grep VTref | awk '{print $$NF}' 2>/dev/null); \
		if [ -n "$$VTREF" ] && [ "$$VTREF" != "0.000V" ]; then \
			echo "  $(OK) Target power: $$VTREF"; \
		elif [ -n "$$VTREF" ]; then \
			echo "  $(FAIL) Target power: $$VTREF — board not powered (battery/USB?)"; ERRORS=$$((ERRORS+1)); \
		fi; \
	else \
		echo "  $(WARN) (skipped — nrfjprog not installed)"; \
	fi; \
	if [ -n "$(UART_DEV)" ]; then \
		echo "  $(OK) UART: $(UART_DEV)"; \
	else \
		echo "  $(WARN) UART: not found (connect J-Link or set UART_DEV=)"; \
	fi; \
	echo ""; \
	echo "$(BOLD)  Build$(RESET)"; \
	echo "  ──────────────────────────────────────"; \
	if [ -f "$(APP_HEX)" ]; then \
		echo "  $(OK) APP hex: $(APP_HEX) ($$(du -h $(APP_HEX) | cut -f1))"; \
	else \
		echo "  $(WARN) APP hex: not built — run make build"; \
	fi; \
	if [ -f "$(NET_HEX)" ]; then \
		echo "  $(OK) NET hex: $(NET_HEX) ($$(du -h $(NET_HEX) | cut -f1))"; \
	else \
		echo "  $(WARN) NET hex: not built — run make build"; \
	fi; \
	echo ""; \
	echo "  ──────────────────────────────────────"; \
	if [ "$$ERRORS" -eq 0 ]; then \
		echo "  $(GREEN)$(BOLD)All checks passed$(RESET)"; \
	else \
		echo "  $(RED)$(BOLD)$$ERRORS error(s) — fix above issues before building$(RESET)"; \
	fi; \
	echo ""

# ─── Setup (one-time) ────────────────────────────────────────────────

setup:
	@echo "=== Checking prerequisites ==="
	@command -v west  >/dev/null 2>&1 || { echo "Installing west..."; pip3 install west; }
	@command -v cmake >/dev/null 2>&1 || { echo "$(FAIL) cmake not found — brew install cmake"; exit 1; }
	@command -v ninja >/dev/null 2>&1 || { echo "$(FAIL) ninja not found — brew install ninja"; exit 1; }
	@command -v dtc   >/dev/null 2>&1 || { echo "$(FAIL) dtc not found — brew install dtc"; exit 1; }
	@if [ ! -d "$(HOME)/zephyr-sdk-$(SDK_VERSION)" ]; then \
		echo "$(FAIL) Zephyr SDK not found at ~/zephyr-sdk-$(SDK_VERSION)/"; \
		echo "   Download: https://github.com/zephyrproject-rtos/sdk-ng/releases/tag/v$(SDK_VERSION)"; \
		echo "   Extract to ~/zephyr-sdk-$(SDK_VERSION)/ and run: ./setup.sh"; \
		exit 1; \
	fi
	@if [ ! -f "../.west/config" ]; then \
		echo "$(FAIL) Not inside a west workspace. Run:"; \
		echo "   mkdir omi-fct && cd omi-fct"; \
		echo "   west init -m <this-repo-url>"; \
		echo "   west update"; \
		echo "   cd app && make setup"; \
		exit 1; \
	fi
	@echo "=== Fetching NCS $(NCS_VERSION) + BSP ==="
	west update
	@echo ""
	@echo "$(GREEN)=== Setup complete ===$(RESET)"
	@echo "Next: make build"

# ─── Build ────────────────────────────────────────────────────────────

build:
	west build -b $(BOARD) . -d $(BUILD_DIR) --sysbuild $(CMAKE_EXTRA)
	@echo ""
	@echo "$(GREEN)=== Build complete ===$(RESET)"
	@$(MAKE) --no-print-directory size 2>/dev/null || true

rebuild: clean build

menuconfig:
	west build -b $(BOARD) . -d $(BUILD_DIR) -t menuconfig

# ─── Size / Memory ───────────────────────────────────────────────────

size:
	@if [ -f "$(APP_ELF)" ]; then \
		arm-zephyr-eabi-size $(APP_ELF) 2>/dev/null || \
		$(HOME)/zephyr-sdk-$(SDK_VERSION)/arm-zephyr-eabi/bin/arm-zephyr-eabi-size $(APP_ELF) 2>/dev/null || \
		echo "(arm-zephyr-eabi-size not on PATH)"; \
		echo ""; \
		echo "APP hex: $$(du -h $(APP_HEX) 2>/dev/null | cut -f1 || echo 'not built')"; \
		echo "NET hex: $$(du -h $(NET_HEX) 2>/dev/null | cut -f1 || echo 'not built')"; \
	else \
		echo "No build found — run make build"; \
	fi

# ─── Flash ────────────────────────────────────────────────────────────

flash: flash-app flash-net reset
	@echo "$(GREEN)=== Flash complete ===$(RESET)"

flash-app:
	@test -f "$(APP_HEX)" || { echo "$(FAIL) No APP hex — run make build first"; exit 1; }
	$(NRFJPROG) --coprocessor CP_APPLICATION --recover
	$(NRFJPROG) --coprocessor CP_APPLICATION --program $(APP_HEX) --chiperase --verify
	@echo "$(OK) APP core programmed"

flash-net:
	@test -f "$(NET_HEX)" || { echo "$(FAIL) No NET hex — run make build first"; exit 1; }
	$(NRFJPROG) --coprocessor CP_NETWORK --recover
	$(NRFJPROG) --coprocessor CP_NETWORK --program $(NET_HEX) --chiperase --verify
	@echo "$(OK) NET core programmed"

# ─── Test ─────────────────────────────────────────────────────────────

test:
	@test -n "$(UART_DEV)" || { echo "$(FAIL) No UART device — set UART_DEV=/dev/..."; exit 1; }
	@mkdir -p $(LOG_DIR)
	@echo "=== autotest on $(UART_DEV) ==="
	@printf "autotest\r\n" > /tmp/.fct-cmd
	@timeout 60 picocom -b $(UART_BAUD) --noreset --send-cmd "cat /tmp/.fct-cmd" \
		--exit-after 30000 -q $(UART_DEV) 2>/dev/null | \
		tee $(LOG_DIR)/autotest-$(TIMESTAMP).log | grep -E "^TEST |^FCT_"
	@echo ""
	@if grep -q "FCT_END PASS" $(LOG_DIR)/autotest-$(TIMESTAMP).log 2>/dev/null; then \
		echo "$(GREEN)$(BOLD)RESULT: PASS$(RESET)"; \
	else \
		echo "$(RED)$(BOLD)RESULT: FAIL$(RESET)  (log: $(LOG_DIR)/autotest-$(TIMESTAMP).log)"; \
	fi

test-rf:
	@test -n "$(UART_DEV)" || { echo "$(FAIL) No UART device"; exit 1; }
	@mkdir -p $(LOG_DIR)
	@echo "=== rf_test on $(UART_DEV) ==="
	@echo "rf_test" | picocom -b $(UART_BAUD) --noreset --exit-after 120000 -q $(UART_DEV) 2>/dev/null | \
		tee $(LOG_DIR)/rf-$(TIMESTAMP).log | grep -E "^TEST |^RF_"
	@echo ""

test-acoustic:
	@test -n "$(UART_DEV)" || { echo "$(FAIL) No UART device"; exit 1; }
	@mkdir -p $(LOG_DIR)
	@echo "=== acoustic_test on $(UART_DEV) ==="
	@echo "acoustic_test" | picocom -b $(UART_BAUD) --noreset --exit-after 60000 -q $(UART_DEV) 2>/dev/null | \
		tee $(LOG_DIR)/acoustic-$(TIMESTAMP).log | grep -E "^TEST |^ACOUSTIC_"
	@echo ""

test-slt:
	@test -n "$(UART_DEV)" || { echo "$(FAIL) No UART device"; exit 1; }
	@mkdir -p $(LOG_DIR)
	@echo "=== slt on $(UART_DEV) ==="
	@echo "slt mic_to_sd 5" | picocom -b $(UART_BAUD) --noreset --exit-after 30000 -q $(UART_DEV) 2>/dev/null | \
		tee $(LOG_DIR)/slt-$(TIMESTAMP).log | grep -E "^TEST |^SLT_"
	@echo ""

# ─── Monitor ──────────────────────────────────────────────────────────

monitor:
	@test -n "$(UART_DEV)" || { echo "$(FAIL) No UART device — set UART_DEV=/dev/..."; exit 1; }
	@echo "$(CYAN)$(UART_DEV) @ $(UART_BAUD) baud — Ctrl-A then Ctrl-X to exit$(RESET)"
	picocom -b $(UART_BAUD) $(UART_DEV)

log:
	@test -n "$(UART_DEV)" || { echo "$(FAIL) No UART device"; exit 1; }
	@mkdir -p $(LOG_DIR)
	@echo "Logging $(UART_DEV) → $(LOG_DIR)/uart-$(TIMESTAMP).log (Ctrl-A then Ctrl-X to stop)"
	picocom -b $(UART_BAUD) --logfile $(LOG_DIR)/uart-$(TIMESTAMP).log $(UART_DEV)

# ─── Device control ──────────────────────────────────────────────────

recover:
	$(NRFJPROG) --coprocessor CP_APPLICATION --recover
	$(NRFJPROG) --coprocessor CP_NETWORK --recover
	@echo "$(OK) Both cores recovered (APPROTECT cleared)"

reset:
	@-pkill -9 -f jlinkarm_nrf 2>/dev/null; true
	@-pkill -9 -f JLinkGUIServer 2>/dev/null; true
	@sleep 1
	$(NRFJPROG) --reset
	@echo "$(OK) Device reset"

erase:
	$(NRFJPROG) --coprocessor CP_APPLICATION --recover --eraseall
	$(NRFJPROG) --coprocessor CP_NETWORK --recover --eraseall
	@echo "$(OK) Both cores erased"

read-id:
	@echo "=== Device ID (FICR.INFO.DEVICEID) ==="
	@$(NRFJPROG) --memrd 0x00FF0204 --n 8 2>/dev/null | grep -v '^\[error\]' | \
		sed -n 's/.*: \([0-9A-Fa-f]*\).*/\1/p' | tr -d '\n'; echo ""
	@echo ""
	@echo "=== FICR.INFO ==="
	@echo -n "PART:    "; $(NRFJPROG) --memrd 0x00FF020C --n 4 2>/dev/null | grep -v '^\[error\]' | sed -n 's/.*: \([0-9A-Fa-f]*\).*/\1/p'
	@echo -n "VARIANT: "; $(NRFJPROG) --memrd 0x00FF0210 --n 4 2>/dev/null | grep -v '^\[error\]' | sed -n 's/.*: \([0-9A-Fa-f]*\).*/\1/p'
	@echo -n "RAM:     "; $(NRFJPROG) --memrd 0x00FF0218 --n 4 2>/dev/null | grep -v '^\[error\]' | sed -n 's/.*: \([0-9A-Fa-f]*\).*/\1/p'
	@echo -n "FLASH:   "; $(NRFJPROG) --memrd 0x00FF021C --n 4 2>/dev/null | grep -v '^\[error\]' | sed -n 's/.*: \([0-9A-Fa-f]*\).*/\1/p'

# ─── Info ─────────────────────────────────────────────────────────────

info:
	@echo ""
	@echo "$(BOLD)Board$(RESET):     $(BOARD)"
	@echo "$(BOLD)Build$(RESET):     $(BUILD_DIR)  $(if $(wildcard $(APP_HEX)),$(GREEN)built$(RESET),$(YELLOW)not built$(RESET))"
	@echo "$(BOLD)J-Link$(RESET):    $(if $(SERIAL),$(SERIAL),auto-detect)"
	@echo "$(BOLD)UART$(RESET):      $(or $(UART_DEV),$(YELLOW)not found$(RESET))"
	@echo "$(BOLD)Logs$(RESET):      $(LOG_DIR)/"
	@echo ""
	@if command -v nrfjprog >/dev/null 2>&1; then \
		$(NRFJPROG) --ids 2>/dev/null | while read id; do echo "J-Link: $$id"; done; \
		$(NRFJPROG) --com 2>/dev/null || true; \
	fi

# ─── Utilities ────────────────────────────────────────────────────────

clean:
	rm -rf $(BUILD_DIR)

all: build flash test

help:
	@echo ""
	@echo "$(BOLD)Omi CV1 FCT Firmware$(RESET)"
	@echo ""
	@echo "$(CYAN)Setup$(RESET)"
	@echo "  make doctor             Check all tools, SDK, hardware"
	@echo "  make setup              Fetch NCS + BSP (one-time, ~15 min)"
	@echo ""
	@echo "$(CYAN)Build$(RESET)"
	@echo "  make build              Build firmware (incremental)"
	@echo "  make rebuild            Clean + build"
	@echo "  make size               Show memory usage"
	@echo "  make menuconfig         Interactive Kconfig editor"
	@echo "  make clean              Remove build directory"
	@echo ""
	@echo "$(CYAN)Flash$(RESET)"
	@echo "  make flash              Flash both cores (APP + NET)"
	@echo "  make flash-app          Flash APP core only"
	@echo "  make flash-net          Flash NET core only"
	@echo "  make flash SERIAL=xxx   Flash specific J-Link probe"
	@echo ""
	@echo "$(CYAN)Test$(RESET)"
	@echo "  make test               Run full autotest → PASS/FAIL"
	@echo "  make test-rf            Run RF (BLE throughput/PER)"
	@echo "  make test-acoustic      Run acoustic (mic SNR/tone)"
	@echo "  make test-slt           Run SLT (audio path e2e)"
	@echo "  make all                Build + flash + test"
	@echo ""
	@echo "$(CYAN)Monitor$(RESET)"
	@echo "  make monitor            Interactive UART shell"
	@echo "  make log                UART shell with file logging"
	@echo ""
	@echo "$(CYAN)Device$(RESET)"
	@echo "  make recover            Clear APPROTECT (both cores)"
	@echo "  make reset              Software reset"
	@echo "  make erase              Full chip erase (both cores)"
	@echo "  make read-id            Read device ID + FICR info"
	@echo "  make info               Show board, build, J-Link, UART"
	@echo ""
	@echo "$(CYAN)Variables$(RESET)"
	@echo "  SERIAL=69730329         Target specific J-Link probe"
	@echo "  UART_DEV=/dev/ttyACM0   Override UART device"
	@echo ""
