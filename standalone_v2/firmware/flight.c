#include "flight.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#include "rotors.h"

static const float rad=0.0174532925199433f;

uint32_t cal_crc(const void *data, unsigned size) {
    uint32_t crc=UINT32_MAX;
    const uint8_t *bytes=data;
    for(unsigned i=0;i<size;i++) {
        crc ^= bytes[i];
        for(unsigned b=0;b<8;b++) crc=(crc>>1)^((0u-(crc&1u))&UINT32_C(0xedb88320));
    }
    return ~crc;
}
static bool in(float x,float lo,float hi) { return isfinite(x) && x>=lo && x<=hi; }
bool cal_check(const cal_t *c) {
    if(c->magic!=CAL_MAGIC || c->version!=CAL_VERSION || cal_crc(c,offsetof(cal_t,crc))!=c->crc)
        return false;
    if(!in(c->mass_kg,.3f,5) || !in(c->max_accel_g,.005f,1) || !in(c->max_tilt_deg,1,180) ||
       !in(c->max_rotation_error_deg,1,180) || !in(c->adc_v_per_count,.001f,.02f) ||
       !in(c->adc_a_per_count,.001f,1) || !in(c->adc_zero_current_count,-100,100) ||
       !in(c->min_v,10,16) || !in(c->max_v,15,18) || c->min_v>=c->max_v || !in(c->max_a,.05f,180))
        return false;
    int axis[3], sign=1;
    unsigned mask=0;
    for(unsigned i=0;i<3;i++) {
        if(!in(c->axis_map[i],-3,3) || !in(c->cg_m[i],-.10f,.10f) ||
           !in(c->accel_bias_g[i],-.2f,.2f) || !in(c->accel_gain[i],.8f,1.2f) ||
           !in(c->attitude_gain[i],.05f,20) || !in(c->rate_gain[i],.001f,10) ||
           !in(c->max_torque_nm[i],.005f,5)) return false;
        int v=(int)c->axis_map[i];
        if(!v || (float)v!=c->axis_map[i]) return false;
        if(v<0) { v=-v; sign=-sign; }
        axis[i]=v; mask |= 1u<<(v-1);
    }
    for(unsigned i=0;i<3;i++) for(unsigned j=i+1;j<3;j++) if(axis[i]>axis[j]) sign=-sign;
    if(mask!=7 || sign!=1) return false;
    for(unsigned i=0;i<8;i++) {
        const motor_cal_t *m=&c->motor[i];
        if(!in(m->slew_n_s,.05f,1000) || !in(m->reverse_neutral_ms,1,3000) || !in(m->drag_m,0,.1f) || m->force_n[2]!=0 || !in(m->pwm_us[2],1450,1550)) return false;
        bool inc=m->pwm_us[4]>m->pwm_us[0];
        for(unsigned k=0;k<5;k++) {
            if(!in(m->force_n[k],-30,30) || !in(m->pwm_us[k],950,2050)) return false;
            if(k && (m->force_n[k]<=m->force_n[k-1] ||
               (inc?m->pwm_us[k]<=m->pwm_us[k-1]:m->pwm_us[k]>=m->pwm_us[k-1]))) return false;
        }
    }
    return true;
}
static void cross(const float a[3],const float b[3],float out[3]) {
    out[0]=a[1]*b[2]-a[2]*b[1]; out[1]=a[2]*b[0]-a[0]*b[2]; out[2]=a[0]*b[1]-a[1]*b[0];
}
/* Row-reduce [B|I] once. Pivot columns give a particular inverse, and the two
 * remaining columns parameterize every exact solution to the six constraints. */
bool mixer_init(mixer_t *m,const cal_t *cal) {
    float a[6][14]={0};
    int pivots[6], free_col[2], rank=0, nfree=0;
    memset(m,0,sizeof(*m));
    for(unsigned i=0;i<8;i++) {
        float lever[3], moment[3];
        for(unsigned k=0;k<3;k++) lever[k]=rotor[i][k]-cal->cg_m[k];
        cross(lever,rotor[i]+3,moment);
        for(unsigned k=0;k<3;k++) {
            a[k][i]=rotor[i][k+3];
            a[k+3][i]=moment[k]+rotor[i][6]*cal->motor[i].drag_m*rotor[i][k+3];
        }
    }
    for(unsigned k=0;k<6;k++) a[k][8+k]=1;
    for(int col=0;col<8;col++) {
        int p=rank;
        for(int j=rank+1;j<6;j++) if(fabsf(a[j][col])>fabsf(a[p][col])) p=j;
        if(rank>=6 || fabsf(a[p][col])<1e-5f) {
            if(nfree==2) return false;
            free_col[nfree++]=col; continue;
        }
        for(int j=0;j<14;j++) { float v=a[p][j]; a[p][j]=a[rank][j]; a[rank][j]=v; }
        float d=a[rank][col];
        for(int j=0;j<14;j++) a[rank][j]/=d;
        for(int r=0;r<6;r++) if(r!=rank) {
            float v=a[r][col];
            for(int j=0;j<14;j++) a[r][j]-=v*a[rank][j];
        }
        pivots[rank++]=col;
    }
    if(rank!=6 || nfree!=2) return false;
    for(int r=0;r<6;r++) {
        memcpy(m->inverse[pivots[r]],a[r]+8,6*sizeof(float));
        for(int j=0;j<2;j++) m->nullspace[pivots[r]][j]=-a[r][free_col[j]];
    }
    for(int j=0;j<2;j++) m->nullspace[free_col[j]][j]=1;
    return true;
}
static bool candidate(const mixer_t *m,const cal_t *cal,const float base[8],float u,float v,float out[8]) {
    for(unsigned i=0;i<8;i++) {
        out[i]=base[i]+m->nullspace[i][0]*u+m->nullspace[i][1]*v;
        if(!in(out[i],cal->motor[i].force_n[0]-1e-4f,cal->motor[i].force_n[4]+1e-4f)) return false;
    }
    return true;
}
bool mixer_solve(const mixer_t *m,const cal_t *cal,const float w[6],float out[8]) {
    float base[8]={0}, gram00=0,gram01=0,gram11=0, rhs0=0,rhs1=0;
    for(unsigned i=0;i<8;i++) {
        for(unsigned j=0;j<6;j++) base[i]+=m->inverse[i][j]*w[j];
        float x=m->nullspace[i][0],y=m->nullspace[i][1];
        gram00+=x*x; gram01+=x*y; gram11+=y*y; rhs0-=x*base[i]; rhs1-=y*base[i];
    }
    float det=gram00*gram11-gram01*gram01;
    float u=(rhs0*gram11-gram01*rhs1)/det, v=(rhs1*gram00-gram01*rhs0)/det;
    if(candidate(m,cal,base,u,v,out)) return true;
    /* The minimum-norm bounded solution is on an edge or at a vertex.
       Project in the metric induced by the two nullspace columns. */
    float best=INFINITY, trial[8], saved[8];
    for(int i=0;i<8;i++) {
        float x=m->nullspace[i][0], y=m->nullspace[i][1];
        float nx=gram11*x-gram01*y, ny=gram00*y-gram01*x,den=x*nx+y*ny;
        if(den<1e-10f) continue;
        for(int k=0;k<=4;k+=4) {
            float step=(cal->motor[i].force_n[k]-base[i]-x*u-y*v)/den;
            float f=u+step*nx,g=v+step*ny,cost=step*step*den*det;
            if(cost<best && candidate(m,cal,base,f,g,trial)) {best=cost;memcpy(saved,trial,sizeof(saved));}
        }
    }
    for(int i=0;i<8;i++) for(int j=i+1;j<8;j++) {
        float x=m->nullspace[i][0], y=m->nullspace[i][1], a=m->nullspace[j][0], b=m->nullspace[j][1];
        float d=x*b-y*a;
        if(fabsf(d)<1e-7f) continue;
        for(int k=0;k<=4;k+=4) for(int l=0;l<=4;l+=4) {
            float t=cal->motor[i].force_n[k]-base[i], q=cal->motor[j].force_n[l]-base[j];
            float f=(b*t-y*q)/d,g=(x*q-a*t)/d;
            float du=f-u,dv=g-v,cost=du*du*gram00+2*du*dv*gram01+dv*dv*gram11;
            if(cost<best && candidate(m,cal,base,f,g,trial)) { best=cost; memcpy(saved,trial,sizeof(saved)); }
        }
    }
    if(!isfinite(best)) return false;
    memcpy(out,saved,sizeof(saved)); return true;
}
float motor_limit(motor_lag_t *s,const motor_cal_t *m,float requested,float dt) {
    int sign=(requested>0)-(requested<0);
    bool reversing=s->last_sign!=0 && sign!=0 && sign!=s->last_sign;
    float goal=requested;
    if(reversing && (s->force_n!=0 || 1000*s->zero_time_s<m->reverse_neutral_ms)) goal=0;
    float step=m->slew_n_s*dt, previous=s->force_n;
    float delta=goal-previous;
    s->force_n=fabsf(delta)<=step ? goal : previous+copysignf(step,delta);
    if(s->force_n==0) {
        /* Count complete neutral intervals only; reaching zero starts the dwell. */
        s->zero_time_s=previous==0 ? s->zero_time_s+dt : 0;
    } else {
        s->zero_time_s=0; s->last_sign=s->force_n>0?1:-1;
    }
    return s->force_n;
}
float motor_pulse(const motor_cal_t *m,float f) {
    f=fmaxf(m->force_n[0],fminf(f,m->force_n[4]));
    unsigned k=0;
    while(k<3 && f>m->force_n[k+1]) k++;
    float t=(f-m->force_n[k])/(m->force_n[k+1]-m->force_n[k]);
    return m->pwm_us[k]+t*(m->pwm_us[k+1]-m->pwm_us[k]);
}
static void quaternion(float roll,float pitch,float yaw,float q[4]) {
    float s=sinf(roll/2),c=cosf(roll/2),p=sinf(pitch/2),t=cosf(pitch/2),y=sinf(yaw/2),z=cosf(yaw/2);
    q[0]=c*t*z+s*p*y; q[1]=s*t*z-c*p*y; q[2]=c*p*z+s*t*y; q[3]=c*t*y-s*p*z;
}
void attitude_angles(const float q[4],float d[3]) {
    float w=q[0],x=q[1],y=q[2],z=q[3];
    d[0]=atan2f(2*(w*x+y*z),1-2*(x*x+y*y))/rad;
    d[1]=asinf(fmaxf(-1,fminf(1,2*(w*y-x*z))))/rad;
    d[2]=atan2f(2*(w*z+x*y),1-2*(y*y+z*z))/rad;
}
static float len3(const float v[3]) { return sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]); }
void attitude_step(attitude_t *a,const float accel[3],const float gyro[3],float dt,bool trust) {
    float norm=len3(accel);
    if(!a->ready) {
        if(!in(norm,.96f,1.04f) || len3(gyro)>.05f) {
            memset(a,0,sizeof(*a)); return;
        }
        for(unsigned k=0;k<3;k++) { a->accum_accel[k]+=accel[k]; a->accum_gyro[k]+=gyro[k]; }
        if(++a->still_samples<500) return;
        float *t=a->accum_accel;
        quaternion(atan2f(t[1],t[2]),atan2f(-t[0],hypotf(t[1],t[2])),0,a->q);
        for(unsigned k=0;k<3;k++) a->bias[k]=a->accum_gyro[k]/a->still_samples;
        a->ready=true; return;
    }
    float w=a->q[0],x=a->q[1],y=a->q[2],z=a->q[3];
    float up[3]={2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)}, corr[3]={0,0,0};
    if(trust && in(norm,.95f,1.05f)) {
        cross(accel,up,corr);
        for(unsigned k=0;k<3;k++) corr[k]*=1.8f/norm;
    }
    for(unsigned k=0;k<3;k++) corr[k]=(gyro[k]-a->bias[k]+corr[k])*dt*.5f;
    a->q[0]+=-x*corr[0]-y*corr[1]-z*corr[2];
    a->q[1]+= w*corr[0]+y*corr[2]-z*corr[1];
    a->q[2]+= w*corr[1]+z*corr[0]-x*corr[2];
    a->q[3]+= w*corr[2]+x*corr[1]-y*corr[0];
    float n=sqrtf(a->q[0]*a->q[0]+a->q[1]*a->q[1]+a->q[2]*a->q[2]+a->q[3]*a->q[3]);
    if(!in(n,.8f,1.2f)) {memset(a,0,sizeof(*a));return;}
    for(unsigned k=0;k<4;k++) a->q[k]/=n;
}
bool flight_wrench(const cal_t *cal,const radio_command_t *cmd,const float q[4],const float omega[3],float wrench[6]) {
    float accel[3], desired[4];
    for(unsigned i=0;i<3;i++) accel[i]=.001f*cmd->acceleration_mg[i];
    if(len3(accel)>cal->max_accel_g) return false;
    quaternion(rad*.01f*cmd->attitude_cd[0],rad*.01f*cmd->attitude_cd[1],rad*.01f*cmd->attitude_cd[2],desired);
    float w=q[0],x=q[1],y=q[2],z=q[3], d=desired[0],i=desired[1],j=desired[2],k=desired[3];
    float dot=w*d+x*i+y*j+z*k;
    if(1-2*(i*i+j*j)<cosf(cal->max_tilt_deg*rad)-1e-6f ||
       1-2*(x*x+y*y)<cosf(cal->max_tilt_deg*rad)-1e-6f ||
       fabsf(dot)<cosf(.5f*rad*cal->max_rotation_error_deg)-1e-6f) return false;
    float error[3]={w*i-x*d-y*k+z*j,w*j-y*d-z*i+x*k,w*k-z*d-x*j+y*i};
    /* R(body->world) transpose multiplies earth force. */
    accel[2]+=1;
    float R[3][3]={{1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)},
                     {2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)},
                     {2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)}};
    for(unsigned n=0;n<3;n++) {
        wrench[n]=cal->mass_kg*GRAVITY*(R[0][n]*accel[0]+R[1][n]*accel[1]+R[2][n]*accel[2]);
        float rate_target=(dot<0?-2:2)*error[n]*cal->attitude_gain[n];
        float torque=cal->rate_gain[n]*(rate_target-omega[n]);
        wrench[3+n]=fmaxf(-cal->max_torque_nm[n],fminf(cal->max_torque_nm[n],torque));
    }
    return true;
}
void interlock_fault(interlock_t *s) {
    s->state=FAULT; s->handshake=false; s->low_seen=false; s->driving=false;
}
void interlock_update(interlock_t *s,uint32_t now,bool cal_valid,bool healthy,bool local,const radio_command_t *cmd) {
    if(!cal_valid) {s->state=CAL_NEEDED;s->driving=false;return;}
    if(s->state==CAL_NEEDED) s->state=DISARMED;
    if(cmd && cmd->action==RADIO_KILL) {interlock_fault(s);return;}
    if(s->state==ARMED && (!healthy || !local || now-s->lease>=400u)) {
        interlock_fault(s); return;
    }
    if(!local) s->low_seen=true;
    if(cmd && cmd->action==RADIO_DISARM) {
        s->driving=false;
        if(s->state!=FAULT || (s->low_seen && !local)) {
            s->state=DISARMED; s->handshake=s->low_seen; s->lease=now;
        }
        return;
    }
    if(s->state==DISARMED && s->handshake && now-s->lease>=400u) s->handshake=false;
    if(!cmd || !healthy || !local) return;
    if(s->state==DISARMED && s->handshake && cmd->action==RADIO_ARM) {
        s->state=ARMED; s->armed_at=now; s->lease=now; s->driving=false; s->handshake=false; return;
    }
    if(s->state==ARMED && cmd->action==RADIO_ARM) {
        if(s->driving) {interlock_fault(s);return;}
        s->lease=now; return;
    }
    if(s->state==ARMED && cmd->action==RADIO_DRIVE) {
        if(now-s->armed_at<2500u) {interlock_fault(s);return;}
        s->driving=true; s->lease=now; s->target=*cmd;
    }
}
