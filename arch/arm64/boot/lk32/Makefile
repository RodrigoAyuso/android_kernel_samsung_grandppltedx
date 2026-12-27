#
# Wrapper that lets the stock 32-bit-only LK of the Galaxy J2 Prime start an
# arm64 kernel. LK always enters the image in AArch32 at 0x40004000. The first
# half asks the ATF to switch the CPU to AArch64, the second half unpacks
# Image.gz to its final address and jumps to it.
#
# The 32-bit half needs an arm compiler: set CROSS_COMPILE_ARM32 if the
# default is not in the PATH.
#
CROSS_COMPILE_ARM32 ?= arm-linux-androidkernel-

lk32-flags := -Os -Wall -ffreestanding -fno-builtin -fno-pic -fno-common \
	-fno-stack-protector -fno-asynchronous-unwind-tables \
	-fno-tree-loop-distribute-patterns -nostdlib -I$(srctree)/$(src)
lk32-arm := -marm -march=armv7-a -mfloat-abi=soft
lk32-arm64 := -mgeneral-regs-only -mstrict-align -mcmodel=small

lk32-obj32 := head32.o main32.o
lk32-obj64 := head64.o main64.o
targets := $(lk32-obj32) $(lk32-obj64) stage32.elf stage64.elf \
	stage32.bin stage64.bin blob.o Image.gz-lk32
clean-files := *.elf *.bin

quiet_cmd_cc32 = CC32    $@
      cmd_cc32 = $(CROSS_COMPILE_ARM32)gcc $(lk32-flags) $(lk32-arm) -mno-unaligned-access -c -o $@ $<
quiet_cmd_cc64 = CC64    $@
      cmd_cc64 = $(CROSS_COMPILE)gcc $(lk32-flags) $(lk32-arm64) -c -o $@ $<
quiet_cmd_ld32 = LD32    $@
      cmd_ld32 = $(CROSS_COMPILE_ARM32)ld -Ttext=0x40004000 -T $(srctree)/$(src)/stage.lds -o $@ $(filter %.o,$^)
quiet_cmd_ld64 = LD64    $@
      cmd_ld64 = $(CROSS_COMPILE)ld -Ttext=0x40008000 -T $(srctree)/$(src)/stage.lds -o $@ $(filter %.o,$^)
# keep each half inside its slot, with room for the 64-bit stack
quiet_cmd_bin32 = OBJCOPY $@
      cmd_bin32 = $(CROSS_COMPILE_ARM32)objcopy -O binary $< $@ && \
	test $$(wc -c < $@) -lt 12288
quiet_cmd_bin64 = OBJCOPY $@
      cmd_bin64 = $(CROSS_COMPILE)objcopy -O binary $< $@ && \
	test $$(wc -c < $@) -lt 26624
quiet_cmd_blob = AS      $@
      cmd_blob = $(CROSS_COMPILE)gcc -nostdlib -c -o $@ $<
quiet_cmd_wrap = LK32    $@
      cmd_wrap = $(CROSS_COMPILE)objcopy -O binary -j .blob $< $@

$(addprefix $(obj)/,head32.o): $(src)/head32.S FORCE
	$(call if_changed,cc32)
$(addprefix $(obj)/,main32.o): $(src)/main32.c $(src)/common.h FORCE
	$(call if_changed,cc32)
$(addprefix $(obj)/,head64.o): $(src)/head64.S FORCE
	$(call if_changed,cc64)
$(addprefix $(obj)/,main64.o): $(src)/main64.c $(src)/common.h FORCE
	$(call if_changed,cc64)
$(obj)/stage32.elf: $(addprefix $(obj)/,$(lk32-obj32)) $(src)/stage.lds FORCE
	$(call if_changed,ld32)
$(obj)/stage64.elf: $(addprefix $(obj)/,$(lk32-obj64)) $(src)/stage.lds FORCE
	$(call if_changed,ld64)
$(obj)/stage32.bin: $(obj)/stage32.elf FORCE
	$(call if_changed,bin32)
$(obj)/stage64.bin: $(obj)/stage64.elf FORCE
	$(call if_changed,bin64)
$(obj)/blob.o: $(src)/blob.S $(obj)/stage32.bin $(obj)/stage64.bin $(objtree)/arch/arm64/boot/Image.gz FORCE
	$(call if_changed,blob)
$(objtree)/arch/arm64/boot/Image.gz-lk32: $(obj)/blob.o FORCE
	$(call if_changed,wrap)
