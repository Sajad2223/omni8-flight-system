#include <stdint.h>
extern uint32_t _estack,_sidata,_sdata,_edata,_sbss,_ebss;
extern int main(void);
extern void SysTick_Handler(void);
extern void USART1_IRQHandler(void);
static void trap(void) {
    /* Immediate reset drives the externally pulled-down enable low. */
    *(volatile uint32_t *)UINT32_C(0xe000ed0c)=UINT32_C(0x05fa0004);
    for(;;) {}
}
void Reset_Handler(void) {
    *(volatile uint32_t *)UINT32_C(0xe000ed08)=UINT32_C(0x08000000);
    uint32_t *source=&_sidata;
    for(uint32_t *out=&_sdata;out<&_edata;) *out++=*source++;
    for(uint32_t *out=&_sbss;out<&_ebss;) *out++=0;
    (void)main();trap();
}
typedef void (*vector_fn)(void);
__attribute__((section(".isr_vector"),used)) const vector_fn vectors[16+82]={
    (vector_fn)(uintptr_t)&_estack,Reset_Handler,trap,trap,trap,trap,trap,0,0,0,0,
    trap,trap,0,trap,SysTick_Handler,[16 ... 52]=trap,[53]=USART1_IRQHandler,[54 ... 97]=trap
};
