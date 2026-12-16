ENTRY(Reset_Handler)
MEMORY {
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 384K
  RAM (rwx)   : ORIGIN = 0x20000000, LENGTH = 128K
  CCM (rw)    : ORIGIN = 0x10000000, LENGTH = 64K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) } >FLASH
  .text : {
    *(.text*) *(.rodata*)
    KEEP(*(.init)) KEEP(*(.fini))
    . = ALIGN(4);
  } >FLASH
  .ARM.extab : { *(.ARM.extab*) } >FLASH
  .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } >FLASH
  .data : {
    . = ALIGN(4); _sdata = .;
    *(.data*)
    . = ALIGN(4); _edata = .;
  } >RAM AT>FLASH
  _sidata = LOADADDR(.data);
  .bss (NOLOAD) : {
    . = ALIGN(4); _sbss = .;
    *(.bss*) *(COMMON)
    . = ALIGN(8); _ebss = .; end = .; _end = .;
  } >RAM
  .ccm (NOLOAD) : { *(.ccm) } >CCM
  ASSERT(_ebss + 8192 <= _estack, "Need 8 KiB stack headroom in DMA SRAM")
  ASSERT(SIZEOF(.isr_vector) >= 392, "Missing STM32F407 vector table")
}
