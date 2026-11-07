set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(omi_fct_test)

enable_language(C ASM)

target_sources(app PRIVATE
    src/main.c
    src/autotest.c
    src/shared_mic_slab.c
    src/shell_battery.c
    src/shell_ble.c
    src/shell_flash.c
    src/shell_imu.c
    src/shell_led.c
    src/shell_mic.c
    src/shell_motor.c
    src/shell_power.c
    src/shell_rf_test.c
    src/shell_acoustic_test.c
    src/shell_sd.c
    src/shell_sys.c
)
