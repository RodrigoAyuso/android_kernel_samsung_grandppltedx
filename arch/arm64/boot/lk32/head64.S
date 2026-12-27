	.section .head, "ax"
	.globl _start64
_start64:				// x0 = dtb from LK
	msr	daifset, #0xf
	mov	x19, x0
	ldr	x1, =0x40010000
	mov	sp, x1
	adr	x1, vectors
	mrs	x2, CurrentEL
	cmp	x2, #8
	b.ne	1f
	msr	vbar_el2, x1
	b	2f
1:	msr	vbar_el1, x1
2:	isb
	mov	x0, x19
	bl	stage64			// returns the dtb copy, or 0 on failure
	cbz	x0, 9f
	mov	x19, x0
	// Caches are on. From here until they are off there are no stores.
	bl	flush_all
	mrs	x2, CurrentEL
	cmp	x2, #8
	b.ne	3f
	mrs	x1, sctlr_el2
	bic	x1, x1, #4
	bic	x1, x1, #1
	bic	x1, x1, #0x1000
	msr	sctlr_el2, x1
	isb
	tlbi	alle2
	b	4f
3:	mrs	x1, sctlr_el1
	bic	x1, x1, #4
	bic	x1, x1, #1
	bic	x1, x1, #0x1000
	msr	sctlr_el1, x1
	isb
	tlbi	vmalle1
4:	dsb	sy
	isb
	bl	flush_all
	ic	iallu
	dsb	sy
	isb
	bl	stage64_done		// MMU off again: paint and wait
	mov	x0, x19
	mov	x1, xzr
	mov	x2, xzr
	mov	x3, xzr
	ldr	x4, =0x40080000
	br	x4
9:	wfi
	b	9b

	// clean+invalidate everything the shim touched, no stack use
flush_all:
	mov	x9, x30
	ldr	x0, =0x40000000
	ldr	x1, =0x41e00000
	bl	flush
	ldr	x0, =0x45e00000
	ldr	x1, =0x47000000
	bl	flush
	ret	x9
	.globl flush
flush:	bic	x0, x0, #63
1:	dc	civac, x0
	add	x0, x0, #64
	cmp	x0, x1
	b.lo	1b
	dsb	sy
	ret

	.globl flush_all_c
flush_all_c:
	stp	x29, x30, [sp, #-16]!
	bl	flush_all
	ldp	x29, x30, [sp], #16
	ret

	// void mmu_on(u64 ttbr)
	.globl mmu_on
mmu_on:	ldr	x1, =0xff00		// attr0 device nGnRnE, attr1 normal WB
	mrs	x2, CurrentEL
	cmp	x2, #8
	b.ne	1f
	msr	mair_el2, x1
	ldr	x1, =0x80803519		// T0SZ=25, 4K, WB, inner shareable, 32-bit PA
	msr	tcr_el2, x1
	msr	ttbr0_el2, x0
	isb
	tlbi	alle2
	dsb	sy
	isb
	mrs	x1, sctlr_el2
	orr	x1, x1, #4
	orr	x1, x1, #1
	orr	x1, x1, #0x1000
	msr	sctlr_el2, x1
	isb
	ret
1:	msr	mair_el1, x1
	ldr	x1, =0x00803519		// same, plus EPD1
	msr	tcr_el1, x1
	msr	ttbr0_el1, x0
	isb
	tlbi	vmalle1
	dsb	sy
	isb
	mrs	x1, sctlr_el1
	orr	x1, x1, #4
	orr	x1, x1, #1
	orr	x1, x1, #0x1000
	msr	sctlr_el1, x1
	isb
	ret

	.balign	2048
vectors:
	.rept	16
	b	fault
	.balign	128
	.endr
fault:	ldr	x1, =0x40010000
	mov	sp, x1
	mrs	x2, CurrentEL		// caches off so that the paint is visible
	cmp	x2, #8
	b.ne	1f
	mrs	x1, sctlr_el2
	bic	x1, x1, #4
	bic	x1, x1, #1
	msr	sctlr_el2, x1
	b	2f
1:	mrs	x1, sctlr_el1
	bic	x1, x1, #4
	bic	x1, x1, #1
	msr	sctlr_el1, x1
2:	isb
	bl	paint_error
3:	wfi
	b	3b
	.ltorg
