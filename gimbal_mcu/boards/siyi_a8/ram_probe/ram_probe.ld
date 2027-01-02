/* The sensor test that runs from RAM. Everything is one section, so that the file the debugger loads
   also holds the zeroed variables. All of it lies in RAM that stock uses, so that RAM exists. */
ENTRY(probe_entry)
MEMORY { RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 0x8000 }
_stack_top = 0x2000C000;
SECTIONS
{
    .image :
    {
        KEEP(*(.vectors)) . = 0x200;
        KEEP(*(.block))     /* a8_ram_probe.py reads it at 0x20000200 */
        *(.text*) *(.rodata*) *(.data*) *(.bss*) *(COMMON)
        . = ALIGN(4);
    } > RAM
    /DISCARD/ : { *(.comment) *(.ARM.attributes) *(.ARM.exidx*) *(.ARM.extab*) }
    .init_array : { *(.preinit_array* .init_array*) } > RAM
}
ASSERT(SIZEOF(.init_array) == 0, "static constructors are not run")
