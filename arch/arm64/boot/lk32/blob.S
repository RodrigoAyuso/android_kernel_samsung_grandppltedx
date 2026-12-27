/*
 * Final layout, loaded by LK at 0x40004000:
 *   0x40004000 AArch32 half, 0x40008000 AArch64 half,
 *   0x40010000 magic, size, 0, 0 and then Image.gz
 */
	.section .blob, "a"
	.globl _start
_start:
	.incbin "arch/arm64/boot/lk32/stage32.bin", 0, 0x2c
	.word	0x40004000 + (payload_end - _start)
	.incbin "arch/arm64/boot/lk32/stage32.bin", 0x30
	.org	0x4000
	.incbin "arch/arm64/boot/lk32/stage64.bin"
	.org	0xc000
	.word	0x34364b47, payload_end - payload, 0, 0
payload:
	.incbin "arch/arm64/boot/Image.gz"
payload_end:
