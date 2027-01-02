/* The flash writer, which runs from RAM. One section, so that the loaded file also holds the zeroed variables. */
ENTRY(writer_entry)
MEMORY { RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 0x4000 }
_stack_top = 0x20006000;
SECTIONS
{
    .image :
    {
        LONG(_stack_top) LONG(writer_entry + 1)     /* only read by the tool, never used as vectors */
        . = 0x200;
        KEEP(*(.block))     /* a8_swd_flash.py uses it at 0x20000200 */
        *(.text*) *(.rodata*) *(.data*) *(.bss*) *(COMMON)
        . = ALIGN(4);
    } > RAM
    /DISCARD/ : { *(.comment) *(.ARM.attributes) *(.ARM.exidx*) *(.ARM.extab*) }
    .init_array : { *(.preinit_array* .init_array*) } > RAM
}
ASSERT(SIZEOF(.init_array) == 0, "static constructors are not run")
