// USB ground radio for Adafruit Feather M0 LoRa 900 MHz (RFM95/SX1276).
#include <Arduino.h>
#include <SPI.h>
static const uint8_t CS_PIN=8, RESET_PIN=4, FRAME=48;
static bool online=false, transmitting=false, pending=false, overflow=false;
static uint8_t previous[FRAME], encoded[FRAME+1], count=0;
static uint32_t received_at=0, tx_at=0;

static void select_radio() {
  SPI.beginTransaction(SPISettings(4000000,MSBFIRST,SPI_MODE0));
  digitalWrite(CS_PIN,LOW);
}
static void release_radio() { digitalWrite(CS_PIN,HIGH); SPI.endTransaction(); }
static void wr(uint8_t reg,uint8_t v) {
  select_radio(); SPI.transfer(reg|0x80); SPI.transfer(v); release_radio();
}
static uint8_t rd(uint8_t reg) {
  select_radio(); SPI.transfer(reg); uint8_t v=SPI.transfer(0); release_radio(); return v;
}
static void receive() { wr(0x12,0xff); wr(1,0x85); }
static bool setup_radio() {
  digitalWrite(RESET_PIN,LOW); delay(2); digitalWrite(RESET_PIN,HIGH); delay(8);
  if(rd(0x42)!=0x12) return false;
  wr(1,0); wr(1,0x80); wr(1,0x81); delay(2);
  const uint8_t conf[][2]={{6,0xe4},{7,0xc0},{8,0},{9,0x83},{0x0c,0x23},{0x0e,0},{0x0f,0},
      {0x1d,0x92},{0x1e,0x74},{0x20,0},{0x21,8},{0x26,4},{0x31,0x83},{0x36,2},{0x3a,0x64},{0x39,0x12}};
  for(auto &entry:conf) wr(entry[0],entry[1]);
  if(rd(0x1d)!=0x92 || rd(6)!=0xe4 || rd(1)!=0x81) return false;
  receive(); return true;
}
static void send_usb(const uint8_t *p) {
  uint8_t buf[FRAME+2],start=0,end=1,code=1;
  for(uint8_t i=0;i<FRAME;i++) {
    if(!p[i]) { buf[start]=code; start=end++; code=1; }
    else { buf[end++]=p[i]; code++; }
  }
  buf[start]=code; buf[end++]=0;
  if(Serial && Serial.availableForWrite()>=end) Serial.write(buf,end);
}
static bool decode_usb(uint8_t *p) {
  unsigned pos=0,end=0;
  while(pos<count) {
    unsigned n=encoded[pos++];
    if(!n || n-1>count-pos || n-1>FRAME-end) return false;
    for(unsigned j=1;j<n;j++) p[end++]=encoded[pos++];
    if(pos<count){ if(end==FRAME) return false; p[end++]=0; }
  }
  return end==FRAME;
}
static void reply(const uint8_t *p) {
  if(!pending || transmitting || millis()-received_at>95u || p[0]!='O' || p[1]!='2' ||
     p[2]!=1 || p[3]!=2 || memcmp(previous+4,p+4,20)!=0) return;
  pending=false; wr(1,0x81); wr(0x12,0xff); wr(0x0d,0);
  select_radio(); SPI.transfer(0x80);
  for(uint8_t i=0;i<FRAME;i++) SPI.transfer(p[i]);
  release_radio(); wr(0x22,FRAME); wr(1,0x83); tx_at=millis(); transmitting=true;
}
void setup() {
  pinMode(CS_PIN,OUTPUT); digitalWrite(CS_PIN,HIGH); pinMode(RESET_PIN,OUTPUT);
  pinMode(LED_BUILTIN,OUTPUT); Serial.begin(115200); SPI.begin(); online=setup_radio();
}
void loop() {
  if(!online){ digitalWrite(LED_BUILTIN,(millis()/150)%2); return; }
  uint8_t flags=rd(0x12);
  if(transmitting){
    if((flags&8) || millis()-tx_at>80){ wr(1,0x81); receive(); transmitting=false; }
  } else if(flags&0x40){
    wr(1,0x81);
    if(!(flags&0x20) && rd(0x13)==FRAME){
      wr(0x0d,rd(0x10)); select_radio(); SPI.transfer(0);
      for(uint8_t &v:previous) v=SPI.transfer(0);
      release_radio(); received_at=millis();
      pending=previous[0]=='O' && previous[1]=='2' && previous[2]==1 && previous[3]==1;
      if(pending) send_usb(previous);
    }
    receive();
  }
  for(unsigned handled=0;handled<64 && Serial.available();++handled){
    uint8_t v=(uint8_t)Serial.read();
    if(v==0){
      uint8_t p[FRAME]; if(!overflow && decode_usb(p)) reply(p);
      count=0; overflow=false;
    } else if(count<sizeof(encoded)) encoded[count++]=v;
    else overflow=true;
  }
  digitalWrite(LED_BUILTIN,transmitting);
}
