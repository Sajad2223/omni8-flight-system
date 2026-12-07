/* All wire fields are little-endian and independent of compiler padding. */
#include "link.h"
static void put(uint8_t *p, uint64_t value, unsigned n) {
    for (unsigned i=0; i<n; ++i) { p[i]=(uint8_t)value; value>>=8; }
}
static uint64_t get(const uint8_t *p, unsigned n) {
    uint64_t x=0;
    for (unsigned i=0; i<n; ++i) x |= (uint64_t)p[i] << (8*i);
    return x;
}
static uint64_t rot(uint64_t v, unsigned n) { return (v<<n)|(v>>(64-n)); }
static void sip_round(uint64_t v[4]) {
    v[0]+=v[1]; v[1]=rot(v[1],13)^v[0]; v[0]=rot(v[0],32);
    v[2]+=v[3]; v[3]=rot(v[3],16)^v[2];
    v[0]+=v[3]; v[3]=rot(v[3],21)^v[0];
    v[2]+=v[1]; v[1]=rot(v[1],17)^v[2]; v[2]=rot(v[2],32);
}
uint64_t link_tag(const uint8_t key[16], const uint8_t *msg, unsigned len) {
    uint64_t a=get(key,8), b=get(key+8,8);
    uint64_t v[4]={a^UINT64_C(0x736f6d6570736575),b^UINT64_C(0x646f72616e646f6d),
                   a^UINT64_C(0x6c7967656e657261),b^UINT64_C(0x7465646279746573)};
    unsigned pos=0;
    for (; pos+8<=len; pos+=8) {
        uint64_t m=get(msg+pos,8);
        v[3]^=m; sip_round(v); sip_round(v); v[0]^=m;
    }
    uint64_t tail=((uint64_t)(len&255u)<<56)|get(msg+pos,len-pos);
    v[3]^=tail; sip_round(v); sip_round(v); v[0]^=tail; v[2]^=0xff;
    for (unsigned i=0;i<4;i++) sip_round(v);
    return v[0]^v[1]^v[2]^v[3];
}
void link_beacon(link_t *l, uint32_t now, const radio_status_t *s, uint8_t p[LINK_BYTES]) {
    for (unsigned i=0;i<LINK_BYTES;i++) p[i]=0;
    l->issued_ms=now; l->awaiting=false;
    if (l->challenge==UINT32_MAX || !l->boot || !l->pair_id) return;
    l->challenge++; l->awaiting=true;
    p[0]='O'; p[1]='2'; p[2]=1; p[3]=1;
    put(p+4,l->pair_id,4); put(p+8,l->boot,8); put(p+16,l->challenge,4);
    put(p+20,now,4); p[24]=s->state; p[25]=s->flags;
    put(p+26,s->battery_mv,2); put(p+28,(uint16_t)s->current_ca,2);
    for(unsigned i=0;i<3;i++) put(p+30+2*i,(uint16_t)s->attitude_cd[i],2);
    put(p+36,(uint16_t)s->altitude_cm,2);
    put(p+40,link_tag(l->key,p,40),8);
}
bool link_accept(link_t *l, uint32_t now, const uint8_t p[LINK_BYTES], radio_command_t *out) {
    if (!l->awaiting || now-l->issued_ms>LINK_RESPONSE_MS || p[0]!='O' || p[1]!='2' ||
        p[2]!=1 || p[3]!=2 || get(p+4,4)!=l->pair_id || get(p+8,8)!=l->boot ||
        get(p+16,4)!=l->challenge || get(p+20,4)!=l->issued_ms) return false;
    uint64_t difference=get(p+40,8)^link_tag(l->key,p,40);
    if (difference || p[24]>RADIO_KILL || p[25] || get(p+38,2)) return false;
    radio_command_t candidate={0}; candidate.action=p[24];
    for (unsigned i=0;i<3;i++) {
        int16_t acc=(int16_t)get(p+26+2*i,2), angle=(int16_t)get(p+32+2*i,2);
        if(acc < -1000 || acc > 1000 || angle < -18000 || angle > 18000 ||
           (candidate.action!=RADIO_DRIVE && (acc || angle))) return false;
        candidate.acceleration_mg[i]=acc; candidate.attitude_cd[i]=angle;
    }
    l->awaiting=false; *out=candidate; return true;
}
