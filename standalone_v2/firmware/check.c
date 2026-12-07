/* Deterministic desktop regression of the exact on-MCU controller math and arming logic. */
#include "flight.h"
#include "rotors.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static cal_t fixture(void) {
    cal_t c={.magic=CAL_MAGIC,.version=CAL_VERSION,.mass_kg=2.5f,.axis_map={1,2,3},
             .accel_gain={1,1,1},.attitude_gain={4,4,4},.rate_gain={.1f,.1f,.1f},.max_torque_nm={1,1,1},
             .max_accel_g=.5f,.max_tilt_deg=180,.max_rotation_error_deg=180,
             .adc_v_per_count=.008865f,.adc_a_per_count=.06716f,.min_v=12,.max_v=16.8f,.max_a=45};
    for(unsigned i=0;i<8;i++) {
        motor_cal_t m={.drag_m=.015f,.force_n={-9,-4,0,5,13},.pwm_us={1080,1290,1500,1740,1940},
                       .slew_n_s=10,.reverse_neutral_ms=100};
        c.motor[i]=m;
    }
    c.crc=cal_crc(&c,offsetof(cal_t,crc));return c;
}
static void wrench(const cal_t *c,const float t[8],float w[6]) {
    memset(w,0,6*sizeof(float));
    for(unsigned i=0;i<8;i++) {
        const float *r=rotor[i],*a=r+3;
        float x=r[0]-c->cg_m[0],y=r[1]-c->cg_m[1],z=r[2]-c->cg_m[2];
        float moments[]={y*a[2]-z*a[1],z*a[0]-x*a[2],x*a[1]-y*a[0]};
        for(unsigned k=0;k<3;k++) {w[k]+=t[i]*a[k];w[k+3]+=t[i]*(moments[k]+r[6]*a[k]*c->motor[i].drag_m);}
    }
}
static void allocator(const cal_t *c) {
    mixer_t m;assert(mixer_init(&m,c));
    unsigned rng=1327;
    for(unsigned n=0;n<400;n++) {
        float original[8],target[6],t[8],achieved[6];
        for(unsigned k=0;k<8;k++) {rng=1664525u*rng+1013904223u;original[k]=-9+22*(rng/4294967296.f);}
        wrench(c,original,target); assert(mixer_solve(&m,c,target,t));wrench(c,t,achieved);
        for(unsigned k=0;k<6;k++) assert(fabsf(achieved[k]-target[k])<.0001f);
        for(unsigned k=0;k<8;k++) assert(t[k]>=-9.00011f&&t[k]<=13.00011f);
    }
    for(unsigned i=0;i<6;i++) for(int sign=-1;sign<=1;sign+=2) {
        float target[6]={0},t[8],achieved[6];target[i]=.5f*sign;
        assert(mixer_solve(&m,c,target,t));wrench(c,t,achieved);
        for(unsigned k=0;k<6;k++) assert(fabsf(achieved[k]-target[k])<.0001f);
    }
    float impossible[6]={1000,0,0,0,0,0},t[8];assert(!mixer_solve(&m,c,impossible,t));
}
static void arm_checks(void) {
    interlock_t s={0};radio_command_t off={.action=RADIO_DISARM},arm={.action=RADIO_ARM},drive={.action=RADIO_DRIVE},kill={.action=RADIO_KILL};
    interlock_update(&s,1,true,true,true,&arm);assert(s.state==DISARMED);
    interlock_update(&s,2,true,true,false,&off);interlock_update(&s,150,true,true,true,&arm);assert(s.state==ARMED&&!s.driving);
    for(unsigned t=300;t<2850;t+=150) interlock_update(&s,t,true,true,true,&arm);
    interlock_update(&s,2850,true,true,true,&drive);assert(s.driving);
    interlock_update(&s,3249,true,true,true,NULL);assert(s.driving);
    interlock_update(&s,3250,true,true,true,&drive);assert(!s.driving&&s.state==FAULT);
    interlock_update(&s,3400,true,true,true,&off);assert(s.state==FAULT);
    interlock_update(&s,3500,true,true,false,&off);interlock_update(&s,3600,true,true,true,&arm);assert(s.state==ARMED);
    interlock_update(&s,3700,true,true,true,&drive);assert(s.state==FAULT);
    interlock_update(&s,3900,true,true,false,&off);interlock_update(&s,4000,true,true,true,&arm);
    interlock_update(&s,4050,true,true,false,NULL);assert(s.state==FAULT);
    interlock_update(&s,4100,true,true,false,&off);interlock_update(&s,4200,true,true,true,&arm);
    interlock_update(&s,4300,true,false,true,NULL);assert(s.state==FAULT);
    interlock_update(&s,4500,true,true,false,&off);interlock_update(&s,4600,true,true,true,&arm);
    interlock_update(&s,4650,true,true,true,&kill);assert(s.state==FAULT);
    interlock_update(&s,UINT32_MAX-250,true,true,false,&off);
    interlock_update(&s,UINT32_MAX-50,true,true,true,&arm);interlock_update(&s,350,true,true,true,&drive);assert(s.state==FAULT);
    interlock_update(&s,0,false,true,true,&arm);assert(s.state==CAL_NEEDED);
}
static void controller(const cal_t *c) {
    attitude_t a={0};float g[3]={0,0,1},gyro[3]={0};
    for(unsigned i=0;i<500;i++) attitude_step(&a,g,gyro,.004f,true);
    assert(a.ready&&fabsf(a.q[0]-1)<1e-5f);
    float w[6];radio_command_t target={.action=RADIO_DRIVE,.attitude_cd={1500,0,0}};
    assert(flight_wrench(c,&target,a.q,gyro,w)&&w[3]>0&&fabsf(w[2]-GRAVITY*c->mass_kg)<.001f);
    /* Ideal restrained roll plant follows the actual attitude law and estimator. */
    float position=0,rate=0;
    for(unsigned k=0;k<2000;k++) {
        gyro[0]=rate;g[1]=sinf(position);g[2]=cosf(position);
        attitude_step(&a,g,gyro,.004f,true);assert(flight_wrench(c,&target,a.q,gyro,w));
        rate+=.004f*w[3]/.05f;position+=.004f*rate;
    }
    assert(fabsf(position-0.2617994f)<.0003f);
    float inverted[4]={0,1,0,0};target.attitude_cd[0]=18000;target.acceleration_mg[0]=100;
    assert(flight_wrench(c,&target,inverted,gyro,w)&&w[2]<0&&w[0]>0);
    target.acceleration_mg[0]=1000;assert(!flight_wrench(c,&target,inverted,gyro,w));
    motor_lag_t lag={0};motor_cal_t m=c->motor[0];
    for(unsigned k=0;k<25;k++) motor_limit(&lag,&m,1,.004f);
    assert(fabsf(lag.force_n-1)<.0001f);
    unsigned negative=0,first_zero=0;float last=lag.force_n;
    for(unsigned k=1;k<=100;k++) {
        float v=motor_limit(&lag,&m,-1,.004f);
        if(v==0&&!first_zero) first_zero=k;
        if(v<0&&!negative) negative=k;
        assert(fabsf(v-last)<=.04001f);last=v;
    }
    assert(first_zero>=25 && negative-first_zero>=25);
    assert(motor_pulse(&m,0)==1500 && motor_pulse(&m,100)==1940);
}
/* Deterministic free rigid-body example with an initialized hover. Motor force
 * follows the same firmware slew + reversal dwell; no measured rotor model. */
static void motion_example(const cal_t *c) {
    const float dt=.004f, inertia[]={.070f,.070f,.11f}, zeros[3]={0};
    mixer_t m; assert(mixer_init(&m,c));
    attitude_t body={.q={1,0,0,0},.ready=true};motor_lag_t motor[8]={0};
    float t[8],want[6]={0,0,c->mass_kg*GRAVITY,0,0,0},actual[6],omega[3]={0},pos[3]={0},vel[3]={0};
    assert(mixer_solve(&m,c,want,t));
    for(unsigned k=0;k<8;k++){motor[k].force_n=t[k];motor[k].last_sign=(t[k]>0)-(t[k]<0);}
    unsigned limited=0;
    for(unsigned n=0;n<5000;n++) {
        float time=n*dt,s=fminf(1,time/12);
        radio_command_t cmd={.action=RADIO_DRIVE,.attitude_cd={(int16_t)lroundf(18000*s*s*(3-2*s)),0,0}};
        cmd.acceleration_mg[0]=time>=15 && time<16 ? 100 : time>=16 && time<17 ? -100 : 0;
        assert(flight_wrench(c,&cmd,body.q,omega,want)&&mixer_solve(&m,c,want,t));
        bool capped=false;
        for(unsigned k=0;k<8;k++) {
            float shaped=motor_limit(&motor[k],&c->motor[k],t[k],dt);
            capped|=fabsf(shaped-t[k])>.0001f;t[k]=shaped;
        }
        if(capped) limited++;
        wrench(c,t,actual);
        float q=body.q[0],x=body.q[1],y=body.q[2],z=body.q[3];
        float r[3][3]={{1-2*(y*y+z*z),2*(x*y-q*z),2*(x*z+q*y)},
                       {2*(x*y+q*z),1-2*(x*x+z*z),2*(y*z-q*x)},
                       {2*(x*z-q*y),2*(y*z+q*x),1-2*(x*x+y*y)}};
        float next[3];
        for(unsigned k=0;k<3;k++) {
            float acc=(r[k][0]*actual[0]+r[k][1]*actual[1]+r[k][2]*actual[2])/c->mass_kg-(k==2?GRAVITY:0);
            pos[k]+=vel[k]*dt+.5f*acc*dt*dt;vel[k]+=acc*dt;
            unsigned j=(k+1)%3,h=(k+2)%3;
            next[k]=omega[k]+dt*(actual[3+k]-(inertia[h]-inertia[j])*omega[j]*omega[h])/inertia[k];
        }
        memcpy(omega,next,sizeof(next));attitude_step(&body,zeros,omega,dt,false);
    }
    float angles[3];attitude_angles(body.q,angles);
    printf("Illustrative 20 s gravity + rigid-body run: final roll %.3f deg, FLU displacement [%.3f, %.3f, %.3f] m, slew/dwell active %.3f s.\n",
           angles[0],pos[0],pos[1],pos[2],limited*dt);
    assert(fabsf(angles[0])>179 && limited>0);
}
int main(int argc,char **argv) {
    if(argc==2) {
        cal_t input;mixer_t m;
        FILE *file=fopen(argv[1],"rb");
        if(!file) return 2;
        bool valid=fread(&input,1,sizeof(input),file)==sizeof(input) && fgetc(file)==EOF;
        fclose(file);
        if(!valid || !cal_check(&input) || !mixer_init(&m,&input)) {
            fputs("Calibration size, CRC, parameter bounds, axis map or mixer invalid.\n",stderr);return 1;
        }
        printf("Calibration accepted by flight firmware checks (%zu bytes).\n",sizeof(input));return 0;
    }
    if(argc!=1) return 2;
    cal_t c=fixture();printf("Calibration structure: %zu bytes, CRC offset %zu.\n",sizeof(c),offsetof(cal_t,crc));
    assert(cal_check(&c));allocator(&c);controller(&c);arm_checks();motion_example(&c);
    c.mass_kg=2;assert(!cal_check(&c)); memset(&c,0xff,sizeof(c));assert(!cal_check(&c));
    puts("Passed 400 feasible mixed wrenches, 12 axial signs, saturation, signed reversals, quaternion roll response, calibration and arming/kill/loss checks.");
    return 0;
}
