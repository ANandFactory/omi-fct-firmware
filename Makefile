BOARD       := omi/nrf5340/cpuapp
BUILD_DIR   := build
CMAKE_EXTRA := -DCMAKE_POLICY_VERSION_MINIMUM=3.5

.PHONY: build flash clean menuconfig

build:
	west build -b $(BOARD) . -d $(BUILD_DIR) --sysbuild $(CMAKE_EXTRA)

flash:
	west flash -d $(BUILD_DIR)

clean:
	rm -rf $(BUILD_DIR)

menuconfig:
	west build -b $(BOARD) . -d $(BUILD_DIR) -t menuconfig
