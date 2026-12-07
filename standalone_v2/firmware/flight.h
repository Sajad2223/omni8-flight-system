#ifndef OMNI_FLIGHT_H
#define OMNI_FLIGHT_H
#include <stdbool.h>
#include <stdint.h>
#include "radio.h"

enum { DISARMED, ARMED, FAULT, CAL_NEEDED };
enum { F_IMU=1, F_BARO=2, F_POWER=4, F_LOCAL=8, F_RADIO=16, F_DRIVE=32, F_CAL=64, F_ATT=128 };
#define CAL_MAGIC UINT32_C(0x3243564f)
#define CAL_VERSION 1u
#define CAL_ADDRESS UINT32_C(0x080e0000)
#define GRAVITY 9.80665f

typedef struct {
    float drag_m;           /* Positive Q/T magnitude, spin supplied by the geometry. */
    float force_n[5];       /* Negative max, negative mid, zero, positive mid, positive max. */
    float pwm_us[5];        /* Measured pulses at those force knots; may decrease with force. */
    float slew_n_s, reverse_neutral_ms;
} motor_cal_t;
typedef struct { float force_n, zero_time_s; int last_sign; } motor_lag_t;
typedef struct {
    uint32_t magic, version;
    float mass_kg, cg_m[3], axis_map[3], accel_bias_g[3], accel_gain[3];
    float attitude_gain[3], rate_gain[3], max_torque_nm[3];
    float max_accel_g, max_tilt_deg, max_rotation_error_deg;
    float adc_v_per_count, adc_a_per_count, adc_zero_current_count;
    float min_v, max_v, max_a;
    motor_cal_t motor[8];
    uint32_t crc;
} cal_t;
typedef struct {
    float inverse[8][6], nullspace[8][2];
} mixer_t;
typedef struct {
    float q[4], bias[3], accum_accel[3], accum_gyro[3];
    unsigned still_samples;
    bool ready;
} attitude_t;
typedef struct {
    unsigned state;
    bool low_seen, handshake, driving;
    uint32_t lease, armed_at;
    radio_command_t target;
} interlock_t;

uint32_t cal_crc(const void *data, unsigned size);
bool cal_check(const cal_t *cal);
bool mixer_init(mixer_t *m, const cal_t *cal);
bool mixer_solve(const mixer_t *m, const cal_t *cal, const float wrench[6], float force[8]);
float motor_limit(motor_lag_t *state,const motor_cal_t *m,float requested_n,float dt);
float motor_pulse(const motor_cal_t *m, float force_n);
void attitude_step(attitude_t *a, const float accel_g[3], const float gyro_rad[3], float dt, bool trust_gravity);
void attitude_angles(const float q[4], float degrees[3]);
bool flight_wrench(const cal_t *cal, const radio_command_t *target, const float q[4], const float omega[3], float wrench[6]);
void interlock_update(interlock_t *s, uint32_t now, bool cal_valid, bool healthy, bool local, const radio_command_t *new_command);
void interlock_fault(interlock_t *s);
#endif
