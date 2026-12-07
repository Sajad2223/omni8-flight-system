/* STM32F405RG peripheral bindings. Only board_outputs() raises the hardware permit. */
#include "board.h"
#include <math.h>
#include <string.h>
#define USART1 UINT32_C(0x40011000)
#define REG(base,offset) (*(volatile uint32_t *)((uintptr_t)(base)+(offset)))
#define GPIOA UINT32_C(0x40020000)
#define GPIOB UINT32_C(0x40020400)
#define GPIOC UINT32_C(0x40020800)
#define RCC UINT32_C(0x40023800)
#define SPI1 UINT32_C(0x40013000)
#define SPI2 UINT32_C(0x40003800)
#define TIM3 UINT32_C(0x40000400)
#define TIM4 UINT32_C(0x40000800)
#define ADC1 UINT32_C(0x40012000)
#define RNG UINT32_C(0x50060800)
#define IWDG UINT32_C(0x40003000)
#define DWT UINT32_C(0xe0001000)
static volatile uint32_t ms;
static bool spi_fault;
void SysTick_Handler(void) { ms++; }
uint32_t board_millis(void) { return ms; }
static void delay(uint32_t n) { uint32_t t=ms; while(ms-t<n) {} }
static void set(uint32_t port,unsigned pin,bool high) {REG(port,0x18)=1u<<(pin+(high?0:16));}
static void pin(uint32_t port,unsigned n,unsigned mode,unsigned af,unsigned pull,bool open_drain) {
    uint32_t mask=3u<<(2*n);
    REG(port,0x0c)=(REG(port,0x0c)&~mask)|(pull<<(2*n));
    REG(port,0x08)=(REG(port,0x08)&~mask)|(2u<<(2*n));
    if(open_drain) REG(port,4)|=1u<<n; else REG(port,4)&=~(1u<<n);
    unsigned shift=4*(n%8), addr=0x20+4*(n/8);
    REG(port,addr)=(REG(port,addr)&~(15u<<shift))|(af<<shift);
    REG(port,0)=(REG(port,0)&~mask)|(mode<<(2*n));
}
static bool waitbit(uint32_t base,unsigned reg,uint32_t mask,bool wanted) {
    for(unsigned i=0;i<150000;i++) if(((REG(base,reg)&mask)!=0)==wanted) return true;
    return false;
}
static void timer_init(uint32_t timer) {
    REG(timer,0x28)=83; REG(timer,0x2c)=4999;     /* 200 Hz with 1 us tick */
    REG(timer,0x18)=0x6868; REG(timer,0x1c)=0x6868;
    for(unsigned i=0;i<4;i++) REG(timer,0x34+4*i)=1500;
    REG(timer,0x20)=0x1111; REG(timer,0x14)=1; REG(timer,0)=0x81;
}
bool board_init(void) {
    REG(RCC,0x30)|=7; (void)REG(RCC,0x30);
    set(GPIOC,5,false); pin(GPIOC,5,1,0,2,false); pin(GPIOC,4,0,0,2,false);
    REG(UINT32_C(0xe000ed00),0x88)|=15u<<20; __asm volatile("dsb\n isb":::"memory");
    /* HSI16 -> 336 MHz VCO -> SYSCLK 84 MHz, PLLQ 48 MHz, APB1 /2. */
    REG(UINT32_C(0x40023c00),0)=0x702;
    REG(RCC,8)=4u<<10;
    REG(RCC,4)=16u|(336u<<6)|(1u<<16)|(7u<<24);
    REG(RCC,0)|=1u<<24;
    if(!waitbit(RCC,0,1u<<25,true)) return false;
    REG(RCC,8)|=2;
    if(!waitbit(RCC,8,1u<<3,true)) return false;
    REG(UINT32_C(0xe000e010),4)=83999; REG(UINT32_C(0xe000e010),8)=0; REG(UINT32_C(0xe000e010),0)=7;
    REG(UINT32_C(0xe000ed00),0xfc)|=1u<<24; REG(DWT,4)=0; REG(DWT,0)|=1;
    REG(RCC,0x40)|=(1u<<1)|(1u<<2)|(1u<<14);          /* TIM3, TIM4, SPI2 */
    REG(RCC,0x44)|=(1u<<8)|(1u<<12)|(1u<<4);                  /* ADC1, SPI1 */
    REG(RCC,0x34)|=1u<<6; (void)REG(RCC,0x34);
    for(unsigned i=0;i<4;i++) {pin(GPIOC,6+i,2,2,2,false); pin(GPIOB,6+i,2,2,2,false);}
    timer_init(TIM3); timer_init(TIM4);
    set(GPIOA,4,true); pin(GPIOA,4,1,0,1,false);
    set(GPIOB,12,true); pin(GPIOB,12,1,0,1,false);
    set(GPIOC,2,true); pin(GPIOC,2,1,0,1,false);
    pin(GPIOC,3,0,0,0,false); pin(GPIOC,13,0,0,0,false);
    for(unsigned i=0;i<3;i++) {pin(GPIOA,5+i,2,5,0,false);pin(GPIOB,13+i,2,5,0,false);}
    REG(SPI1,0)=0x0344|(4u<<3);                      /* Mode 0, software NSS, 2.625 MHz */
    REG(SPI2,0)=0x0344|(3u<<3);
    /* Software I2C on I2C2 pads allows individually timed/recoverable transactions. */
    set(GPIOB,10,true);set(GPIOB,11,true);pin(GPIOB,10,1,0,1,true);pin(GPIOB,11,1,0,1,true);
    pin(GPIOA,9,2,7,1,false); pin(GPIOA,10,2,7,1,false);
    REG(USART1,8)=729; REG(USART1,12)=(1u<<13)|(1u<<3); /* 84 MHz, 115200 8N1 */
    REG(UINT32_C(0xe000e100),4)=1u<<(37-32);
    pin(GPIOC,0,3,0,0,false);pin(GPIOC,1,3,0,0,false);
    REG(UINT32_C(0x40012300),4)=1u<<16;               /* PCLK2/4 = 21 MHz */
    REG(ADC1,0x0c)=5u|(5u<<3); REG(ADC1,8)=1; delay(2);
    return true;
}
static void finish_spi(uint32_t base) {
    if(!waitbit(base,8,1u<<7,false)) spi_fault=true;
}
void board_radio_select(bool selected) {
    if(!selected) finish_spi(SPI2);
    set(GPIOB,12,!selected);
}
void board_radio_reset(bool asserted) {set(GPIOC,2,!asserted);}
static uint8_t spi(uint32_t base,uint8_t byte) {
    if(!waitbit(base,8,2,true)) {spi_fault=true;return 0;}
    *(volatile uint8_t *)(uintptr_t)(base+12)=byte;
    if(!waitbit(base,8,1,true)) {spi_fault=true;return 0;}
    return *(volatile uint8_t *)(uintptr_t)(base+12);
}
uint8_t board_radio_transfer(uint8_t val) {return spi(SPI2,val);}
static void icm_write(uint8_t reg,uint8_t v) {
    set(GPIOA,4,false);spi(SPI1,reg);spi(SPI1,v);finish_spi(SPI1);set(GPIOA,4,true);
}
static void icm_read(uint8_t reg,uint8_t *bytes,unsigned n) {
    set(GPIOA,4,false);spi(SPI1,reg|0x80);for(unsigned i=0;i<n;i++) bytes[i]=spi(SPI1,0);finish_spi(SPI1);set(GPIOA,4,true);
}
bool imu_init(void) {
    uint8_t id=0,a=0,g=0;
    delay(5);icm_read(0x75,&id,1); if(id!=0x47) return false;
    icm_write(0x11,1);delay(5);
    icm_write(0x4f,0x26);                              /* +/-1000 dps, 1 kHz */
    icm_write(0x50,0x26);                              /* +/-8 g, 1 kHz */
    icm_write(0x4e,0x0f); delay(50);
    icm_read(0x50,&a,1);icm_read(0x4f,&g,1);icm_read(0x75,&id,1);
    return !spi_fault && id==0x47 && a==0x26 && g==0x26;
}
static int16_t be16(const uint8_t *v) {return (int16_t)((v[0]<<8)|v[1]);}
bool imu_read(float accel[3],float gyro[3]) {
    uint8_t b[12],status=0;
    icm_read(0x2d,&status,1);
    if(spi_fault || !(status&8)) return false;          /* Only accept a fresh conversion. */
    icm_read(0x1f,b,12);
    for(unsigned i=0;i<3;i++){
        int a=be16(b+2*i), g=be16(b+6+2*i);
        if(a<=-32767 || a>=32767 || g<=-32767 || g>=32767) return false;
        accel[i]=a/4096.f;gyro[i]=g*(0.01745329252f/32.8f);
    }
    return !spi_fault;
}
uint64_t board_nonce(void) {
    REG(RNG,0)=4;
    uint32_t val[3]={0};
    for(unsigned i=0;i<3;i++) {
        if(!waitbit(RNG,4,1,true) || (REG(RNG,4)&6u)) return 0;
        val[i]=REG(RNG,8);
        if(i && val[i]==val[i-1]) return 0;
    }
    return ((uint64_t)val[1]<<32)|val[2];
}
bool board_power(uint16_t *v,uint16_t *a) {
    uint16_t *out[]={v,a};
    for(unsigned i=0;i<2;i++) {
        REG(ADC1,0x34)=10+i; REG(ADC1,8)|=1u<<30;
        if(!waitbit(ADC1,0,2,true)) return false;
        *out[i]=(uint16_t)REG(ADC1,0x4c);
    }
    return true;
}
bool board_local_enable(void) {return (REG(GPIOC,0x10)&(1u<<4))!=0;}
void board_outputs(bool enable,const uint16_t pulse[8]) {
    if(!enable || !board_local_enable()) {
        /* When software owns shutdown, finish the last complete PWM high period
         * before dropping OE. The physical permit line still acts immediately. */
        if((REG(GPIOC,0x14)&(1u<<5)) && board_local_enable()) {
            uint32_t start=REG(DWT,4);
            while((REG(TIM3,0x24)<=2050u || REG(TIM4,0x24)<=2050u) &&
                  board_local_enable() && REG(DWT,4)-start<180600u) {}
        }
        set(GPIOC,5,false);return;
    }
    for(unsigned i=0;i<8;i++) if(pulse[i]<950 || pulse[i]>2050) {set(GPIOC,5,false);return;}
    for(unsigned i=0;i<4;i++) {REG(TIM3,0x34+4*i)=pulse[i]; REG(TIM4,0x34+4*i)=pulse[i+4];}
    if(!(REG(GPIOC,0x14)&(1u<<5))) {REG(TIM3,0x14)=1;REG(TIM4,0x14)=1;}
    set(GPIOC,5,true);
}
void board_watchdog_start(void) {
    REG(IWDG,0)=0x5555;REG(IWDG,4)=3;REG(IWDG,8)=99; /* ~100 ms, nominal 32 kHz LSI */
    REG(IWDG,0)=0xaaaa; REG(IWDG,0)=0xcccc;
}
void board_watchdog_feed(void) {REG(IWDG,0)=0xaaaa;}

/* Polled open-drain I2C, SCL <=100 kHz. A stuck line returns an error. */
static void pause_i2c(void) {uint32_t t=REG(DWT,4);while(REG(DWT,4)-t<420u) {}}
static bool scl_high(void) {
    uint32_t setup=REG(DWT,4); while(REG(DWT,4)-setup<84u) {} /* SDA setup > 250 ns */
    set(GPIOB,10,true);
    uint32_t t=REG(DWT,4);
    while(!(REG(GPIOB,0x10)&(1u<<10))) if(REG(DWT,4)-t>8400u) return false;
    pause_i2c(); return true;
}
static void scl_low(void) {set(GPIOB,10,false);pause_i2c();}
static bool i2c_start(void) {
    set(GPIOB,11,true);if(!scl_high() || !(REG(GPIOB,0x10)&(1u<<11))) return false;
    set(GPIOB,11,false);pause_i2c();scl_low();return true;
}
static void i2c_stop(void) {set(GPIOB,11,false);pause_i2c();(void)scl_high();set(GPIOB,11,true);pause_i2c();}
static bool i2c_send(uint8_t b) {
    for(unsigned k=0;k<8;k++){
        set(GPIOB,11,(b&0x80)!=0);b<<=1;if(!scl_high()) return false;scl_low();
    }
    set(GPIOB,11,true);if(!scl_high()) return false;
    bool ack=!(REG(GPIOB,0x10)&(1u<<11));scl_low();return ack;
}
static bool i2c_get(uint8_t *v,bool more) {
    uint8_t b=0;set(GPIOB,11,true);
    for(unsigned k=0;k<8;k++){
        if(!scl_high()) return false;
        b=(uint8_t)((b<<1)|((REG(GPIOB,0x10)>>11)&1));scl_low();
    }
    set(GPIOB,11,!more);if(!scl_high()) return false;scl_low();set(GPIOB,11,true);*v=b;return true;
}
static bool bmp_register(uint8_t addr,uint8_t *v,unsigned n,bool read) {
    bool ok=i2c_start() && i2c_send(0xec) && i2c_send(addr);
    if(read) {
        ok=ok && i2c_start() && i2c_send(0xed);
        for(unsigned i=0;ok && i<n;i++) ok=i2c_get(v+i,i+1<n);
    } else ok=ok && i2c_send(*v);
    i2c_stop(); return ok;
}
static float tcoef[3],pcoef[11];
static unsigned le16(const uint8_t *b) {return b[0]|((unsigned)b[1]<<8);}
static unsigned le24(const uint8_t *b) {return le16(b)|((unsigned)b[2]<<16);}
bool barometer_init(void) {
    uint8_t id=0,b[21],rate=2,osr=2,power=0x33;
    if(!bmp_register(0,&id,1,true) || id!=0x60 || !bmp_register(0x31,b,21,true)) return false;
    tcoef[0]=ldexpf((float)le16(b),8); tcoef[1]=ldexpf((float)le16(b+2),-30); tcoef[2]=ldexpf((int8_t)b[4],-48);
    pcoef[0]=ldexpf((int16_t)le16(b+5)-16384,-20); pcoef[1]=ldexpf((int16_t)le16(b+7)-16384,-29);
    pcoef[2]=ldexpf((int8_t)b[9],-32);pcoef[3]=ldexpf((int8_t)b[10],-37);
    pcoef[4]=ldexpf(le16(b+11),3);pcoef[5]=ldexpf(le16(b+13),-6);
    pcoef[6]=ldexpf((int8_t)b[15],-8);pcoef[7]=ldexpf((int8_t)b[16],-15);
    pcoef[8]=ldexpf((int16_t)le16(b+17),-48);pcoef[9]=ldexpf((int8_t)b[19],-48);pcoef[10]=ldexpf((int8_t)b[20],-65);
    return bmp_register(0x1c,&osr,1,false) && bmp_register(0x1d,&rate,1,false) && bmp_register(0x1b,&power,1,false);
}
bool barometer_read(float *pressure_pa) {
    uint8_t b[6],ready=0;
    if(!bmp_register(3,&ready,1,true) || (ready&0x60)!=0x60 || !bmp_register(4,b,6,true)) return false;
    float u=(float)le24(b), delta=(float)le24(b+3)-tcoef[0], t=delta*(tcoef[1]+delta*tcoef[2]);
    float off=pcoef[4]+t*(pcoef[5]+t*(pcoef[6]+t*pcoef[7]));
    float gain=pcoef[0]+t*(pcoef[1]+t*(pcoef[2]+t*pcoef[3]));
    *pressure_pa=off+u*(gain+u*(pcoef[8]+t*pcoef[9]+u*pcoef[10]));
    return isfinite(*pressure_pa) && *pressure_pa>=30000 && *pressure_pa<=125000 && t>=-40 && t<=85;
}

static char uart_buf[330];
static volatile unsigned tx_pos,tx_size;
void board_console_write(const char *bytes,unsigned size) {
    if(size>sizeof(uart_buf) || tx_pos!=tx_size) return;
    REG(USART1,12)&=~(1u<<7);
    memcpy(uart_buf,bytes,size);tx_pos=0;tx_size=size;
    __asm volatile("dmb" ::: "memory");
    REG(USART1,12)|=1u<<7;
}
void USART1_IRQHandler(void) {
    if(REG(USART1,0)&(1u<<7)) {
        if(tx_pos<tx_size) REG(USART1,4)=(uint8_t)uart_buf[tx_pos++];
        if(tx_pos>=tx_size) REG(USART1,12)&=~(1u<<7);
    }
}
