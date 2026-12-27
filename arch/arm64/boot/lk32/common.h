/* Shared by the AArch32 and AArch64 halves of the grandpplte boot shim. */
#ifndef COMMON_H
#define COMMON_H
typedef unsigned char u8; typedef unsigned int u32; typedef unsigned long long u64;

/* memory layout; the stock LK loads us at a fixed 0x40004000 */
#define SHIM32_BASE	0x40004000u
#define SHIM64_BASE	0x40008000u
#define SHIM_END	0x40010000u	/* stack of the 64-bit half grows down from here */
#define PAYLOAD_BASE	0x40010000u	/* u32 magic, u32 gzip size, then gzip data at +16 */
#define PAYLOAD_MAGIC	0x34364b47u
#define KERNEL_BASE	0x40080000u
#define KERNEL_MAX	0x01d80000u	/* keep clear of 0x41e00000 (LK) */
#define DTB_COPY	0x45e00000u
#define DTB_MAX		0x00080000u
#define PAYLOAD_COPY	0x46000000u

/* All colours read the same if red and blue are swapped. */
#define C_MAGENTA	0xffff00ffu
#define C_WHITE		0xffffffffu
#define C_GREEN		0xff00ff00u
#define C_GREY		0xff808080u
#define C_BLACK		0xff000000u

#define FB_BYTES	(544u * 960u * 4u)
#define FB_PAGES	3u

#ifndef LK32_DELAY_MS
#define LK32_DELAY_MS	0
#endif

#define WDT_RESTART	0x10212008u
static inline void wdt_kick(void)
{
#ifndef NO_WDT
	*(volatile u32 *)(unsigned long)WDT_RESTART = 0x1971;
#endif
}

static inline u32 be32(const u8 *p)
{
	return (u32)p[0] << 24 | (u32)p[1] << 16 | (u32)p[2] << 8 | p[3];
}

static int fdt_ok(const u8 *f)
{
	return f && !((unsigned long)f & 3) && be32(f) == 0xd00dfeedu &&
	       be32(f + 4) < DTB_MAX;
}

/* LK describes its framebuffer in "atag,videolfb": u64 fb_base, lcm, fps, vram */
static u32 find_fb(const u8 *f, u32 *vram)
{
	static const char want[] = "atag,videolfb";
	const u8 *p, *end, *str;

	if (!fdt_ok(f))
		return 0;
	p = f + be32(f + 8);
	str = f + be32(f + 12);
	end = f + be32(f + 4);
	while (p + 4 <= end) {
		u32 t = be32(p);

		p += 4;
		if (t == 1) {				/* BEGIN_NODE */
			while (p < end && *p)
				p++;
			p = (const u8 *)(((unsigned long)p + 4) & ~3ul);
		} else if (t == 3) {			/* PROP */
			u32 len = be32(p), i;
			const u8 *n = str + be32(p + 4), *d = p + 8;

			for (i = 0; i < sizeof(want) && n[i] == (u8)want[i]; i++)
				;
			if (i == sizeof(want) && len >= 20) {
				u32 base = d[0] | d[1] << 8 | d[2] << 16 | (u32)d[3] << 24;

				*vram = d[16] | d[17] << 8 | d[18] << 16 | (u32)d[19] << 24;
				if (base < 0x44000000u || base > 0xbf000000u || (base & 0xfff))
					return 0;
				return base;
			}
			p = d + ((len + 3) & ~3u);
		} else if (t == 9) {
			break;
		}
	}
	return 0;
}
#endif
