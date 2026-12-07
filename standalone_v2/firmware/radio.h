#ifndef OMNI_RADIO_H
#define OMNI_RADIO_H
#include <stdbool.h>
#include <stdint.h>

enum { RADIO_DISARM, RADIO_ARM, RADIO_DRIVE, RADIO_KILL };
typedef struct {
    uint8_t action;
    int16_t acceleration_mg[3]; /* world FLU, milli-g */
    int16_t attitude_cd[3];     /* roll, pitch, yaw relative to start, centidegrees */
} radio_command_t;
typedef struct {
    uint8_t state, flags;
    uint16_t battery_mv;
    int16_t current_ca, attitude_cd[3], altitude_cm;
} radio_status_t;

bool radio_init(uint64_t boot_nonce);
bool radio_poll(uint32_t now_ms, const radio_status_t *status, radio_command_t *command);
void board_radio_select(bool selected);
uint8_t board_radio_transfer(uint8_t value);
void board_radio_reset(bool asserted);
uint32_t board_millis(void);
#endif
