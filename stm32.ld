ENTRY(reset)
MEMORY {
 FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 1M
 RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
SECTIONS {
 .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) } > FLASH
 .ARM.exidx : { *(.ARM.exidx*) } > FLASH
 .data : { _data = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT> FLASH
 _data_load = LOADADDR(.data);
 .bss (NOLOAD) : { _bss = .; *(.bss*) *(COMMON) . = ALIGN(4); _end = .; end = .; } > RAM
}
