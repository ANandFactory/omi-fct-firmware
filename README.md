# Omi CV1 FCT Firmware

Functional Component Test firmware for the Omi CV1 nRF5340 wearable.
Tests all hardware components: BLE, WiFi, IMU, flash, SD card, mic, LEDs, motor.

## Board

Omi CV1 — nRF5340 dual-core (APP + NET), built with the
[omi-cv1-bsp](ssh://vps/home/claude/git/omi-cv1-bsp.git) board definition.

## Prerequisites

- [nRF Connect SDK v2.9.0](https://docs.nordicsemi.com/bundle/ncs-2.9.0/page/nrf/installation.html)
- [Zephyr SDK 0.16.8](https://docs.zephyrproject.org/latest/develop/toolchains/zephyr_sdk.html)
- `west` (installed with NCS)

## Setup

```bash
mkdir omi-fct && cd omi-fct
west init -m ssh://vps/home/claude/git/omi-fct-firmware.git
west update
```

## Build

```bash
cd app
make build
```

Or directly:

```bash
cd app
west build -b omi/nrf5340/cpuapp . --sysbuild -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

## Flash

```bash
make flash
```

Or with nrfjprog:

```bash
nrfjprog --program build/merged.hex --chiperase --verify -f NRF53 --coprocessor CP_APPLICATION
nrfjprog --program build/ipc_radio/zephyr/merged_CPUNET.hex --chiperase --verify -f NRF53 --coprocessor CP_NETWORK
nrfjprog --reset -f NRF53
```

## Shell Commands

Connect via UART at 230400 baud. Available commands:

| Command | Description |
|---------|-------------|
| `autotest` | Run full component test suite |
| `fct battery` | Battery voltage and charge state |
| `fct ble` | BLE identity and scan |
| `fct flash` | SPI NOR flash read/write |
| `fct imu` | Accelerometer/gyroscope |
| `fct led` | RGB LED control |
| `fct mic` | PDM microphone capture |
| `fct motor` | Vibration motor |
| `fct power` | Power management |
| `fct sd` | SD card read/write |
| `fct sys` | System info (device ID, FICR) |
| `rf_test` | BLE RF throughput/PER/stability |
| `acoustic_test` | Mic SNR and tone analysis |
| `slt` | Audio path end-to-end (mic→SD, mic→BLE, SD→BLE) |

## Test Protocol

The FCT station host sends shell commands and parses structured output:

```
FCT_START
TEST battery_v PASS 4150
TEST imu_accel PASS x=-0.02 y=0.01 z=9.81
...
FCT_END PASS 23 1 0
```

Format: `TEST <name> <PASS|FAIL|SKIP> [details]`

## Project Structure

```
├── CMakeLists.txt       # Zephyr project definition
├── Kconfig              # Custom Kconfig (Opus disable)
├── Kconfig.sysbuild     # Sysbuild: ipc_radio + hci_ipc
├── Makefile             # Build wrapper
├── app.overlay          # DTS overlay (UART 230400)
├── pm_static.yml        # Partition map
├── prj.conf             # Main Kconfig
├── sysbuild.conf        # MCUboot=n, WiFi scan-only
├── sysbuild/
│   ├── ipc_radio.conf   # NET core (BLE HCI)
│   └── mcuboot.conf     # MCUboot overlay
├── src/
│   ├── main.c           # Shell init, BLE setup
│   ├── autotest.c       # Full auto-test sequencer
│   ├── shell_*.c        # Per-component test commands
│   ├── slt.c            # Audio path tests
│   └── shared_mic_slab.c
└── west.yml             # Manifest (NCS v2.9.0 + BSP)
```
