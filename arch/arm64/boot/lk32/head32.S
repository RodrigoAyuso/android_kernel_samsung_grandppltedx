	.syntax unified
	.arm
	.section .head, "ax"
	.globl _start
_start:					@ r0 = 0, r1 = machine, r2 = dtb
	.rept 8
	nop
	.endr
	b	1f
	.word	0x016f2818		@ zImage magic at 0x24
	.word	0x40004000		@ load address
	.word	0			@ end address, filled in by blob.S
1:	cpsid	aif
	mov	r8, r2
	mrc	p15, 0, r0, c1, c0, 0	@ LK should have done this already
	bic	r0, r0, #0x5		@ MMU, D-cache
	bic	r0, r0, #0x1000		@ I-cache
	mcr	p15, 0, r0, c1, c0, 0
	isb
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 0	@ ICIALLU
	mcr	p15, 0, r0, c8, c7, 0	@ TLBIALL
	dsb	sy
	isb
	ldr	sp, =0x40007ff0
	mov	r0, r8
	bl	stage32
	ldr	r0, =0x82000200		@ ATF: enter the kernel in AArch64
	ldr	r1, =0x40008000
	mov	r2, r8
	mov	r3, #0
	mov	r4, #1
	dsb	sy
	isb
	.arch_extension sec
	smc	#0
	mov	r0, r8			@ only reached if the ATF refused
	bl	refused
2:	wfi
	b	2b
	.ltorg
