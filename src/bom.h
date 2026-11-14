#ifndef MFG_BOM_H
#define MFG_BOM_H

/*
 * BOM expected values for Omi CV1 hardware component validation.
 * Source: omi_nrf5340_cpuapp.dts + datasheet specs.
 * Update these when BOM changes (new flash vendor, different IMU, etc).
 */

/* SPI NOR Flash — Puya P25Q16H */
#define BOM_FLASH_JEDEC_0  0x85
#define BOM_FLASH_JEDEC_1  0x60
#define BOM_FLASH_JEDEC_2  0x15
#define BOM_FLASH_SIZE_BITS (16 * 1024 * 1024)  /* 16 Mbit */

/* SD NAND — Omi CV1 ships 512 MB; accept ≥256 MB to catch wrong part */
#define BOM_SD_MIN_SIZE_MB 256

/* SD performance — write speed varies with FTL state on SD NAND.
 * Fresh sectors: ~500 KB/s; worn sectors: ~40 KB/s (GC overhead).
 * FCT threshold catches defective/missing cards, not peak throughput.
 * Read speed is stable and representative of raw bus performance. */
#define BOM_SD_MIN_WRITE_KBS   20  /* KB/s sequential write — catches dead/defective cards */
#define BOM_SD_MIN_READ_KBS   100  /* KB/s sequential read  (32 sectors) */

/* IMU — ST LSM6DS3TR-C */
#define BOM_IMU_I2C_ADDR   0x6A
#define BOM_IMU_WHOAMI_REG 0x0F
#define BOM_IMU_WHOAMI_VAL 0x6A  /* LSM6DS3TR-C WHO_AM_I */

/* Battery — LiPo single cell */
#define BOM_BAT_MIN_MV  2800   /* below this = missing or dead cell */
#define BOM_BAT_MAX_MV  4300   /* above this = bad ADC or no divider */

/* Microphone — T5838 PDM */
#define BOM_MIC_MIN_RMS    20   /* silence self-noise floor — catches dead/disconnected mic */
#define BOM_MIC_MAX_RMS 20000   /* clipping threshold */
#define BOM_MIC_STABILITY_PCT  50  /* max % RMS difference between two consecutive captures */
#define BOM_MIC_HUM_RATIO_MAX 65   /* max % at 50/60 Hz — bench noise 30-56%, dead mic 0% or >80% */
#define BOM_MIC_TONE_SNR_MIN  15   /* min dB SNR for reference tone test — needs calibration */

/* SPI NOR Flash performance — OTA upload speed ~10 KB/s over SMP.
 * FCT threshold set at 50 KB/s (well above OTA requirement). */
#define BOM_FLASH_MIN_WRITE_KBS  40   /* KB/s erase+page-program (4 KB block) */
#define BOM_FLASH_MIN_READ_KBS  200   /* KB/s sequential read (4 KB) */

/* BLE */
#define BOM_BLE_MIN_RSSI (-95)  /* dBm, worst acceptable during mfg */

#endif /* MFG_BOM_H */
