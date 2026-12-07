#ifndef OMNI_BOARD_H
#define OMNI_BOARD_H
#include "flight.h"
void board_console_write(const char *bytes,unsigned size);
bool board_init(void);
uint64_t board_nonce(void);
bool imu_init(void);
bool imu_read(float accel_g[3],float gyro_rad[3]);
bool barometer_init(void);
bool barometer_read(float *pressure_pa);
bool board_power(uint16_t *voltage_count,uint16_t *current_count);
bool board_local_enable(void);
void board_outputs(bool enable,const uint16_t pulse_us[8]);
void board_watchdog_start(void);
void board_watchdog_feed(void);
#endif
