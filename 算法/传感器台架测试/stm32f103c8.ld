ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 64K
    RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 20K
}

SECTIONS
{
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : { *(.text*) *(.rodata*) } > FLASH
    .ARM.extab : { *(.ARM.extab*) } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH

    .data :
    {
        data_start = .;
        *(.data*)
        data_end = .;
    } > RAM AT> FLASH
    data_load = LOADADDR(.data);

    .bss (NOLOAD) :
    {
        bss_start = .;
        *(.bss*)
        *(COMMON)
        bss_end = .;
    } > RAM
}
