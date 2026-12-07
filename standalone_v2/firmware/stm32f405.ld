ENTRY(Reset_Handler)
MEMORY {
   FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 896K
   RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) } >FLASH
  .text : { *(.text*) *(.rodata*) *(.glue_7*) } >FLASH
  .ARM.exidx : { *(.ARM.exidx*) } >FLASH
  .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } >RAM AT> FLASH
  _sidata = LOADADDR(.data);
  .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } >RAM
  ASSERT(_ebss + 8192 <= _estack, "need 8 KiB stack headroom")
}
