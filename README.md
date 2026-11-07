# Omi CV1 FCT Firmware

Functional Component Test firmware for the Omi CV1 nRF5340 wearable.

## Quick Start

```bash
# 1. Install NCS v2.9.0 (one-time)
# Follow: https://docs.nordicsemi.com/bundle/ncs-latest/page/nrf/installation.html
# Default location: ~/ncs/v2.9.0

# 2. Place BSP alongside this directory
#    (already done if you extracted the source archive)
ls ../omi-cv1-bsp/boards/omi   # should exist

# 3. Build
make build

# 4. Flash (connect J-Link to Omi board)
make flash

# 5. Run tests
make test

# Or do it all at once:
make all
```

If NCS is installed elsewhere:
```bash
make build NCS_DIR=/path/to/ncs/v2.9.0
```

## Prerequisites

| Tool | Version | Notes |
|------|---------|-------|
| **nRF Connect SDK** | **v2.9.0** | [Install guide](https://docs.nordicsemi.com/bundle/ncs-latest/page/nrf/installation.html) |
| **Zephyr SDK** | **0.16.8** | [Download](https://github.com/zephyrproject-rtos/sdk-ng/releases/tag/v0.16.8) → extract → run `setup.sh` |
| west, cmake, ninja, dtc | any | Installed with NCS |
| python3 | 3.10+ | Required by NCS build system |
| **nRF Command Line Tools** | any | [Download](https://www.nordicsemi.com/Products/Development-tools/nrf-command-line-tools/download) (includes nrfjprog) |
| **J-Link** | **>= 8.80** | [Download](https://www.segger.com/downloads/jlink/) |
| Serial terminal | any | picocom (Linux/macOS), PuTTY (Windows) — set `UART_TERM=<name>` |

Run `make doctor` to verify your environment.

## Directory Layout

```
omi-fct-firmware-source/         ← source archive root
├── omi-fct-firmware/            ← this repo (you work here)
│   ├── Makefile                 # build / flash / test / monitor
│   ├── CMakeLists.txt           # Zephyr project
│   ├── prj.conf                 # Kconfig (BLE, WiFi, sensors, ...)
│   ├── west.yml                 # dependency reference (NCS + BSP)
│   └── src/                     # firmware source
└── omi-cv1-bsp/                 ← board support package
    ├── boards/omi/nrf5340/      # board definition
    └── lib/opus-1.2.1/          # shared Opus library
```

## Daily Workflow

```
  edit src/     →     make build     →     make flash     →     make test
     ↑                                                              │
     └──────────────── fix & iterate ───────────────────────────────┘
```

```bash
make build              # incremental ~10s, clean ~60s
make flash              # programs both APP + NET cores
make test               # sends 'autotest' command, prints PASS/FAIL summary
make monitor            # interactive UART shell (manual commands)
make all                # build + flash + test in one shot
```

## Multiple J-Links

```bash
make flash SERIAL=69730329      # flash specific probe
make test SERIAL=69730329       # test specific device
```

## Windows / Cross-Platform Notes

UART auto-detect works on macOS and Linux. On Windows, set the port explicitly:

```bash
make test UART_DEV=COM3
make monitor UART_DEV=COM3 UART_TERM=putty
```

## Shell Commands

Connect via `make monitor` (230400 baud). Type `help` for all commands.

| Command | What it tests |
|---------|---------------|
| `autotest` | Full test suite (runs all below) |
| `fct battery` | Battery voltage + charge state |
| `fct ble` | BLE identity + scan |
| `fct flash` | SPI NOR flash read/write |
| `fct imu` | Accelerometer / gyroscope |
| `fct led` | RGB LED |
| `fct mic` | PDM microphone |
| `fct motor` | Vibration motor |
| `fct sd` | SD card read/write |
| `fct sys` | Device ID, FICR info |

## Test Output Format

```
FCT_START
TEST battery_v PASS 4150
TEST imu_accel PASS x=-0.02 y=0.01 z=9.81
TEST ble_identity PASS addr=DE:AD:BE:EF:12:34
...
FCT_END PASS 23 1 0
```

`FCT_END <verdict> <pass_count> <fail_count> <skip_count>`

## Adding a New Test

1. Create `src/shell_mytest.c` — register a shell command under `fct`
2. Add it to `CMakeLists.txt` → `target_sources(app PRIVATE src/shell_mytest.c)`
3. Add the call to `src/autotest.c` → `run_test("mytest", ...)`
4. `make all` to build, flash, and verify

## Submitting Changes

```bash
# Make your changes, commit with git
git add -A && git commit -m "fix: describe your change"

# Submit patches via the omi-fct CLI
omi-fct patch
```
