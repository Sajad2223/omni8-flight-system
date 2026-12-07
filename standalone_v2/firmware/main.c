#include "board.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static const cal_t *const cal=(const cal_t *)(uintptr_t)CAL_ADDRESS;
static mixer_t mixer;
static attitude_t estimate;
static interlock_t safety;
static radio_status_t status;
static uint16_t pulses[8];
static float omega[3], latest_a[3], latest_g[3];
static motor_lag_t lag[8];
static bool cal_ok;

/* Exposed as a single symbol for SWD observation with all motor phases unplugged. */
volatile struct {
    uint32_t milliseconds, sample_count, scheduler_misses, imu_errors;
    uint16_t voltage_adc, current_adc, last_pulse_us[8];
    uint8_t state, flags, rate_limited_mask;
    float pressure_pa, body_accel_g[3], body_gyro_rad_s[3];
} omni_debug;

static bool sample(float dt) {
    float a[3],g[3], body_a[3],body_g[3];
    if(!imu_read(a,g)) return false;
    memcpy(latest_a,a,sizeof(a)); memcpy(latest_g,g,sizeof(g));
    for(unsigned i=0;i<3;i++) {
        int map=cal_ok?(int)cal->axis_map[i]:(int)i+1;
        int sign=map<0?-1:1; unsigned index=(unsigned)(map*sign-1);
        float offset=cal_ok?cal->accel_bias_g[index]:0, gain=cal_ok?cal->accel_gain[index]:1;
        body_a[i]=sign*(a[index]-offset)*gain; body_g[i]=sign*g[index];
        omni_debug.body_accel_g[i]=body_a[i]; omni_debug.body_gyro_rad_s[i]=body_g[i];
    }
    attitude_step(&estimate,body_a,body_g,dt,!safety.driving);
    float deg[3]; attitude_angles(estimate.q,deg);
    for(unsigned i=0;i<3;i++) {
        omega[i]=body_g[i]-estimate.bias[i];status.attitude_cd[i]=(int16_t)lroundf(100*deg[i]);
    }
    omni_debug.sample_count++;
    return true;
}
static bool power_check(bool *valid) {
    uint16_t v=0,a=0;
    if(!board_power(&v,&a)) { *valid=false;return false; }
    omni_debug.voltage_adc=v; omni_debug.current_adc=a;
    /* Nominal scales are diagnostic only. Arming always requires qualified scales. */
    float volts=v*(cal_ok?cal->adc_v_per_count:3.3f*11.f/4095.f);
    float amps=(a-(cal_ok?cal->adc_zero_current_count:0))*(cal_ok?cal->adc_a_per_count:3.3f/(4095.f*.012f));
    status.battery_mv=(uint16_t)fminf(volts*1000,65535);
    status.current_ca=(int16_t)fminf(32767,fmaxf(-32768,amps*100));
    *valid=cal_ok && v>0 && v<4095 && a<4095 && volts>=cal->min_v && volts<=cal->max_v && amps<=cal->max_a;
    return true;
}
/* Decimal exporter avoids variadic floating point/newlib heap use on the MCU. */
static void number(char *buf,unsigned *at,int32_t n,unsigned digits) {
    if(n<0) {buf[(*at)++]='-';n=-n;}
    char tmp[16]; unsigned count=0;
    do {tmp[count++]=(char)('0'+n%10);n/=10;} while(n || count<=digits);
    while(count) {buf[(*at)++]=tmp[--count];if(digits && count==digits) buf[(*at)++]='.';}
}
static void diagnostics(uint32_t now,bool fresh,bool baro_ok) {
    static unsigned line;
    static const char names[]="ms,accel_x_g,accel_y_g,accel_z_g,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s,v_adc,i_adc,pressure_pa,state,flags\r\n";
    char b[330];unsigned n=0;
    if(line++%20==0) {memcpy(b,names,sizeof(names)-1);n=sizeof(names)-1;}
    /* Limit uptime to signed range for the fixed-width integer formatter. */
    number(b,&n,(int32_t)(now&0x7fffffffu),0);
    for(unsigned i=0;i<6;i++) {
        b[n++]=',';
        if(!fresh) {memcpy(b+n,"nan",3);n+=3;continue;}
        number(b,&n,(int32_t)lroundf(100000*(i<3?latest_a[i]:latest_g[i-3])),5);
    }
    b[n++]=',';number(b,&n,omni_debug.voltage_adc,0);b[n++]=',';number(b,&n,omni_debug.current_adc,0);
    b[n++]=',';
    if(baro_ok) number(b,&n,(int32_t)lroundf(10*omni_debug.pressure_pa),1);
    else {memcpy(b+n,"nan",3);n+=3;}
    b[n++]=',';number(b,&n,(int32_t)safety.state,0);b[n++]=',';number(b,&n,status.flags,0);b[n++]='\r';b[n++]='\n';
    board_console_write(b,n);
}
static void drive(float dt) {
    if(safety.state!=ARMED) { board_outputs(false,pulses);memset(lag,0,sizeof(lag));omni_debug.rate_limited_mask=0;return; }
    if(!safety.driving) {
        for(unsigned i=0;i<8;i++) pulses[i]=(uint16_t)lroundf(cal->motor[i].pwm_us[2]);
    } else {
        float wrench[6],force[8];
        if(!flight_wrench(cal,&safety.target,estimate.q,omega,wrench) || !mixer_solve(&mixer,cal,wrench,force)) {
            interlock_fault(&safety);board_outputs(false,pulses);return;
        }
        omni_debug.rate_limited_mask=0;
        for(unsigned i=0;i<8;i++) {
            float actual=motor_limit(&lag[i],&cal->motor[i],force[i],dt);
            if(fabsf(actual-force[i])>1e-4f) omni_debug.rate_limited_mask|=(uint8_t)(1u<<i);
            pulses[i]=(uint16_t)lroundf(motor_pulse(&cal->motor[i],actual));
        }
    }
    board_outputs(true,pulses);
}
int main(void) {
    if(!board_init()) for(;;) {}
    cal_ok=cal_check(cal) && mixer_init(&mixer,cal);
    bool imu=imu_init(),baro=barometer_init(),rf=radio_init(board_nonce()),power=false,fresh=false;
    uint32_t now=board_millis(),last_sample=now,next_sample=now+4,baro_time=now,last_baro=now;
    uint32_t console_time=now;
    float reference=0;
    safety.state=cal_ok?DISARMED:CAL_NEEDED;
    board_watchdog_start();
    for(;;) {
        now=board_millis();
        bool tick=(int32_t)(now-next_sample)>=0;
        float control_dt=0;
        if(tick) {
            uint32_t delta=now-last_sample;
            if(delta>8) { omni_debug.scheduler_misses++; if(safety.state==ARMED) interlock_fault(&safety); }
            control_dt=.001f*delta; next_sample=now+4; last_sample=now;
            fresh=imu && delta<=8 && sample(.001f*delta);
            if(!fresh) {omni_debug.imu_errors++; if(safety.state!=ARMED) memset(&estimate,0,sizeof(estimate));}
            (void)power_check(&power);
        }
        bool local=board_local_enable();
        status.state=(uint8_t)safety.state;
        status.flags=(fresh?F_IMU:0)|(reference>0 && now-last_baro<500 ? F_BARO:0)|(power?F_POWER:0)|
            (local?F_LOCAL:0)|(rf?F_RADIO:0)|(safety.driving?F_DRIVE:0)|(cal_ok?F_CAL:0)|(estimate.ready?F_ATT:0);
        radio_command_t command;
        bool received=rf && radio_poll(now,&status,&command);
        interlock_update(&safety,now,cal_ok,fresh&&power&&estimate.ready&&rf,local,received?&command:NULL);
        if(safety.state!=ARMED || tick || (received && !safety.driving)) drive(control_dt);
        if(baro && now-baro_time>=50) {
            baro_time=now;float p=0;
            if(barometer_read(&p)) {
                if(reference==0) reference=p;
                omni_debug.pressure_pa=p; last_baro=now;
                /* Local linearization, metres relative to boot near room pressure. */
                float z=8434.5f*(reference-p)/reference;
                status.altitude_cm=(int16_t)lroundf(fmaxf(-32768,fminf(32767,100*z)));
            }
        }
        omni_debug.milliseconds=now; omni_debug.state=(uint8_t)safety.state; omni_debug.flags=status.flags;
        for(unsigned i=0;i<8;i++) omni_debug.last_pulse_us[i]=safety.state==ARMED?pulses[i]:0;
        if(now-console_time>=100) {console_time=now;diagnostics(now,fresh,(status.flags&F_BARO)!=0);}
        if(tick) board_watchdog_feed();
        __asm volatile("wfi");
    }
}
