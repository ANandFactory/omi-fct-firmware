# Omi CV1 FCT Firmware

Functional Component Test firmware for the Omi CV1 nRF5340 wearable.

## Quick Start

```bash
# 1. One-time setup (~15 min — downloads NCS + BSP)
mkdir omi-fct && cd omi-fct
west init -m ssh://vps/home/claude/git/omi-fct-firmware.git
west update
cd app

# 2. Build
make build

# 3. Flash (connect J-Link to Omi board)
make flash

# 4. Run tests
make test

# Or do it all at once:
make all
```

## Prerequisites

| Tool | Version | Notes |
|------|---------|-------|
| west | any | `pip3 install west` |
| cmake, ninja, dtc | any | Use your OS package manager |
| python3 | 3.10+ | Required by NCS build system |
| **Zephyr SDK** | **0.16.8** | [Download](https://github.com/zephyrproject-rtos/sdk-ng/releases/tag/v0.16.8) → extract → run `setup.sh` |
| **nRF Command Line Tools** | any | [Download](https://www.nordicsemi.com/Products/Development-tools/nrf-command-line-tools/download) (includes nrfjprog) |
| **J-Link** | **>= 8.80** | [Download](https://www.segger.com/downloads/jlink/) |
| Serial terminal | any | picocom (Linux/macOS), PuTTY (Windows), or any tool — set `UART_TERM=<name>` |

Run `make doctor` to verify your environment.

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
make info                       # shows connected J-Link serial numbers
make flash SERIAL=69730329      # flash specific probe
make test SERIAL=69730329       # test specific device
```

## Windows / Cross-Platform Notes

UART auto-detect works on macOS and Linux. On Windows, set the port explicitly:

```bash
make test UART_DEV=COM3
make monitor UART_DEV=COM3 UART_TERM=putty
```

All build, flash, and device commands work identically across OSes — only the serial terminal and UART port differ.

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
| `rf_test` | BLE throughput, PER, stability |
| `acoustic_test` | Mic SNR, tone analysis |
| `slt` | Audio path end-to-end |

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

## Project Structure

```
omi-fct-firmware/           ← this repo (west manifest + app source)
├── west.yml                # pulls NCS v2.9.0 + omi-cv1-bsp
├── Makefile                # build / flash / test / monitor
├── CMakeLists.txt          # Zephyr project
├── prj.conf                # main Kconfig (BLE, WiFi, sensors, ...)
├── Kconfig                 # custom options (Opus disable)
├── Kconfig.sysbuild        # NET core: ipc_radio + hci_ipc
├── sysbuild.conf           # MCUboot=n, WiFi scan-only
├── app.overlay             # UART 230400 baud
├── pm_static.yml           # partition map (no MCUboot)
├── sysbuild/
│   ├── ipc_radio.conf      # NET core BLE HCI config
│   └── mcuboot.conf        # MCUboot overlay
└── src/
    ├── main.c              # shell init, BLE setup
    ├── autotest.c          # full auto-test sequencer
    ├── shell_battery.c     # battery voltage + charge
    ├── shell_ble.c         # BLE identity, scan, throughput
    ├── shell_flash.c       # SPI NOR flash
    ├── shell_imu.c         # LSM6DS3TR-C accelerometer
    ├── shell_led.c         # RGB LED control
    ├── shell_mic.c         # PDM microphone capture
    ├── shell_motor.c       # vibration motor
    ├── shell_rf_test.c     # BLE RF (PER, stability)
    ├── shell_acoustic_test.c # mic SNR, tone
    ├── shell_sd.c          # SD card
    ├── shell_sys.c         # system info (FICR, device ID)
    ├── slt.c               # audio path e2e tests
    ├── shared_mic_slab.c   # DMA slab allocator
    └── *.h                 # headers
```

After `west init + west update`, the workspace looks like:

```
omi-fct/                    ← workspace root
├── .west/                  # west metadata
├── app/                    ← this repo (you work here)
├── modules/
│   └── omi-cv1-bsp/       # board definition (auto-fetched)
├── nrf/                    # NCS v2.9.0 (auto-fetched)
├── zephyr/                 # Zephyr RTOS (auto-fetched)
├── bootloader/             # MCUboot (auto-fetched)
└── ...                     # other NCS modules
```
