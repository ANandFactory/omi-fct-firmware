#ifndef MFG_AUTOTEST_H
#define MFG_AUTOTEST_H

#include <zephyr/shell/shell.h>

#define FCT_FW_VERSION "3.0.26"
#define FCT_BOARD_NAME "omi_cv1"

enum test_verdict { TEST_PASS, TEST_FAIL, TEST_SKIP };

/* Structured result with measured value and limits for test station parsing.
 * Output: RESULT|<id>|<P/F/S>|<measured>|<lo>|<hi>|<units>|<dur_ms>|<detail>
 * Use measured=lo=hi=0 and units="n/a" for qualitative-only tests. */
void autotest_result(const struct shell *sh, const char *test_id,
                     enum test_verdict v, int32_t measured,
                     int32_t lo, int32_t hi, const char *units,
                     uint32_t dur_ms, const char *detail);

void autotest_counters_reset(void);
void autotest_counters_get(int *pass, int *fail, int *skip);

int autotest_flash(const struct shell *sh);
int autotest_sd(const struct shell *sh);
int autotest_imu(const struct shell *sh);
int autotest_mic(const struct shell *sh);
int autotest_audio_snr(const struct shell *sh);
int autotest_battery(const struct shell *sh);
int autotest_ble(const struct shell *sh);
int autotest_ble_rf(const struct shell *sh);
int autotest_nrf7002(const struct shell *sh);
int autotest_led(const struct shell *sh);
int autotest_motor(const struct shell *sh);
int autotest_button(const struct shell *sh);

#endif /* MFG_AUTOTEST_H */
