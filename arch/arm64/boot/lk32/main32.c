#include "common.h"

static void fill(u32 base, u32 c1, u32 c2)
{
	volatile u32 *p = (volatile u32 *)(unsigned long)base;
	u32 i, n = FB_BYTES * FB_PAGES / 4;

	for (i = 0; i < n; i++)
		p[i] = (i / (544 * 64)) & 1 ? c2 : c1;
}

void stage32(const u8 *dtb)
{
	u32 vram = 0, fb = find_fb(dtb, &vram);

	wdt_kick();
	if (fb)
		fill(fb, C_MAGENTA, C_MAGENTA);
	wdt_kick();
}

/* black / grey stripes: SMC 0x82000200 returned */
void refused(const u8 *dtb)
{
	u32 vram = 0, fb = find_fb(dtb, &vram);

	if (fb)
		fill(fb, C_BLACK, C_GREY);
}
