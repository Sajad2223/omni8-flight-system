/* Point-to-point SX1276/RFM95W, serviced without waits after boot. */
#include "radio.h"
#include "link.h"
#ifdef OMNI_PAIR_HEADER
#include OMNI_PAIR_HEADER
#else
#define OMNI_PAIR_ID 0u
#define OMNI_PAIR_KEY {0}
#endif
static link_t link_state={.key=OMNI_PAIR_KEY,.pair_id=OMNI_PAIR_ID};
static bool transmitting, online;
static uint32_t last_beacon;

enum { FIFO=0x00, MODE=0x01, FIFO_PTR=0x0d, RX_BASE=0x0f, RX_ADDR=0x10,
       IRQ=0x12, RX_SIZE=0x13, LENGTH=0x22, SLEEP=0x80, STANDBY=0x81,
       TX=0x83, RX=0x85, TX_DONE=8, CRC_ERROR=32, RX_DONE=64 };
static void write_register(uint8_t reg, uint8_t value) {
    board_radio_select(true); board_radio_transfer(reg|0x80);
    board_radio_transfer(value); board_radio_select(false);
}
static uint8_t read_register(uint8_t reg) {
    board_radio_select(true); board_radio_transfer(reg&0x7f);
    uint8_t v=board_radio_transfer(0); board_radio_select(false); return v;
}
static void fifo(uint8_t *p, bool send) {
    board_radio_select(true); board_radio_transfer(send?0x80:0);
    for(unsigned i=0;i<LINK_BYTES;i++) {
        uint8_t v=board_radio_transfer(send?p[i]:0);
        if(!send) p[i]=v;
    }
    board_radio_select(false);
}
static void delay_boot(uint32_t ms) {
    uint32_t start=board_millis();
    while(board_millis()-start<ms) { }
}
static void listen(void) { write_register(IRQ,0xff); write_register(MODE,RX); }
bool radio_init(uint64_t boot_nonce) {
    online=false;
    if(!link_state.pair_id || !boot_nonce) return false;
    board_radio_reset(true); delay_boot(2); board_radio_reset(false); delay_boot(8);
    if(read_register(0x42)!=0x12) return false;
    write_register(MODE,0x00); write_register(MODE,SLEEP);
    write_register(MODE,STANDBY); delay_boot(2);
    /* 915 MHz with 32 MHz crystal, high-frequency PA_BOOST at +5 dBm. */
    const uint8_t config[][2]={{6,0xe4},{7,0xc0},{8,0},{9,0x83},{0x0c,0x23},
        {0x0e,0},{RX_BASE,0},{0x1d,0x92},{0x1e,0x74},{0x20,0},{0x21,8},
        {0x26,4},{0x31,0x83},{0x36,0x02},{0x3a,0x64},{0x39,0x12}};
    for (unsigned i=0;i<sizeof(config)/sizeof(config[0]);i++)
        write_register(config[i][0],config[i][1]);
    if(read_register(0x1d)!=0x92 || read_register(6)!=0xe4 || read_register(MODE)!=STANDBY)
        return false;
    link_state.boot=boot_nonce; link_state.challenge=0; link_state.awaiting=false;
    transmitting=false; online=true; last_beacon=board_millis()-LINK_PERIOD_MS;
    listen(); return true;
}
bool radio_poll(uint32_t now, const radio_status_t *status, radio_command_t *cmd) {
    if(!online) return false;
    uint8_t flags=read_register(IRQ);
    uint8_t frame[LINK_BYTES];
    bool accepted=false;
    if(transmitting) {
        if(flags&TX_DONE) { listen(); transmitting=false; }
        else if(now-last_beacon>80u) {
            write_register(MODE,STANDBY); listen(); transmitting=false;
            link_state.awaiting=false;
        }
    } else if(flags&RX_DONE) {
        write_register(MODE,STANDBY);
        if(!(flags&CRC_ERROR) && read_register(RX_SIZE)==LINK_BYTES) {
            write_register(FIFO_PTR,read_register(RX_ADDR)); fifo(frame,false);
            accepted=link_accept(&link_state,now,frame,cmd);
        }
        listen();
    }
    if(!transmitting && now-last_beacon>=LINK_PERIOD_MS) {
        last_beacon=now; link_beacon(&link_state,now,status,frame);
        if(!link_state.awaiting) { online=false; return false; }
        write_register(MODE,STANDBY); write_register(IRQ,0xff); write_register(FIFO_PTR,0);
        fifo(frame,true); write_register(LENGTH,LINK_BYTES);
        write_register(MODE,TX); transmitting=true;
    }
    return accepted;
}
