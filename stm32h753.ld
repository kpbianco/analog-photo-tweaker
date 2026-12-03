ENTRY(Reset_Handler)

_Min_Stack_Size = 0x2000;

MEMORY
{
  FLASH (rx)     : ORIGIN = 0x08000000, LENGTH = 2048K
  DTCMRAM (xrw)  : ORIGIN = 0x20000000, LENGTH = 128K
  RAM_D1 (xrw)   : ORIGIN = 0x24000000, LENGTH = 512K
  RAM_D2 (xrw)   : ORIGIN = 0x30000000, LENGTH = 256K
  RAM_D3 (xrw)   : ORIGIN = 0x38000000, LENGTH = 64K
}

_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(0x400);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } > FLASH

  .text :
  {
    . = ALIGN(4);
    KEEP(*(.target_api))
    *(.text .text.*)
    *(.rodata .rodata.*)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } > FLASH

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
  .ARM.exidx :
  {
    __exidx_start = .;
    *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    __exidx_end = .;
  } > FLASH

  _sidata = LOADADDR(.data);
  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data .data.*)
    . = ALIGN(4);
    _edata = .;
  } > DTCMRAM AT > FLASH

  .bss (NOLOAD) :
  {
    . = ALIGN(8);
    _sbss = .;
    *(.bss .bss.*)
    *(COMMON)
    . = ALIGN(8);
    _ebss = .;
  } > DTCMRAM

  .dma_buffer (NOLOAD) :
  {
    . = ALIGN(32);
    __dma_start__ = .;
    *(.dma_buffer .dma_buffer.*)
    *(.image_input .image_input.*)
    . = ALIGN(32);
    __dma_end__ = .;
  } > RAM_D2

  .framebuffer (NOLOAD) :
  {
    . = ALIGN(32);
    __framebuffer_start__ = .;
    *(.framebuffer .framebuffer.*)
    . = ALIGN(32);
    __framebuffer_end__ = .;
  } > RAM_D1

  /* DEC-023: two CPU-only workspace blocks; not ADC DMA targets. */
  .workspace_dtcm ALIGN(_ebss, 32) (NOLOAD) :
  {
    . = ALIGN(32);
    __workspace_dtcm_start__ = .;
    . += 65536;
    __workspace_dtcm_end__ = .;
  } > DTCMRAM

  .workspace_d3 (NOLOAD) :
  {
    __workspace_d3_start__ = .;
    . += 65536;
    __workspace_d3_end__ = .;
  } > RAM_D3

  .stack_dummy (_estack - _Min_Stack_Size) (NOLOAD) :
  {
    . = ALIGN(8);
    . += _Min_Stack_Size;
    . = ALIGN(8);
  } > DTCMRAM

  /DISCARD/ : { *(.comment) *(.note*) }

  ASSERT(ADDR(.isr_vector) == ORIGIN(FLASH), "vector table must start at flash base")
  ASSERT(SIZEOF(.framebuffer) <= LENGTH(RAM_D1), "frame buffers exceed AXI SRAM")
  ASSERT(SIZEOF(.dma_buffer) <= LENGTH(RAM_D2), "DMA buffers exceed D2 SRAM")
  ASSERT((_ebss + _Min_Stack_Size) <= _estack, "DTCM data/BSS collides with stack")
  ASSERT(__workspace_dtcm_end__ <= (_estack - _Min_Stack_Size), "workspace collides with runtime stack")
  ASSERT(SIZEOF(.workspace_dtcm) == 65536, "DTCM workspace size changed")
  ASSERT(SIZEOF(.workspace_d3) == 65536, "D3 workspace size changed")
}
