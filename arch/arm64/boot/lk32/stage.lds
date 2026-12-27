SECTIONS
{
	/* the page tables go last so that their alignment wastes no space */
	.text : {
		*(.head) *(.text*) *(.rodata*) *(.data*) *(.bss*) *(COMMON)
		*(.page)
	}
	/DISCARD/ : { *(*) }
}
