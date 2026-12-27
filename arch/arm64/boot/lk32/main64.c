#include "common.h"

void flush_all_c(void);
void flush(u64 start, u64 end);
void mmu_on(u64 ttbr);

static u32 fb;				/* .data, so it survives in the blob area */
static u64 l1[512] __attribute__((aligned(4096), section(".page")));
static u64 l2[512] __attribute__((aligned(4096), section(".page")));

static void fill(u32 c1, u32 c2)
{
	volatile u64 *p = (volatile u64 *)(unsigned long)fb;
	u32 i, n = FB_BYTES * FB_PAGES / 8;

	if (!fb)
		return;
	for (i = 0; i < n; i++) {
		u32 c = (i / (272 * 64)) & 1 ? c2 : c1;

		p[i] = (u64)c << 32 | c;
	}
	asm volatile("dsb sy");
}

void paint_error(void)
{
	fill(C_WHITE, C_BLACK);
}

/*
 * Hold each colour on screen for LK32_DELAY_MS. Zero for normal use; set it to
 * a few hundred to follow the boot by eye when there is no UART.
 * The generic timer runs at 13 MHz; the loop bound covers a stopped one.
 */
static void wait_ms(u32 ms)
{
	u64 a, b;
	u32 guard = 0;

	asm volatile("isb; mrs %0, cntpct_el0" : "=r"(a));
	do {
		asm volatile("isb; mrs %0, cntpct_el0" : "=r"(b));
		if (!(guard & 0xffff))
			wdt_kick();
	} while (b - a < (u64)ms * 13000 && ++guard < 20000000);
}

/* ---- inflate (RFC 1951) ---- */
struct in { const u8 *p, *end; u64 hold; u32 bits; int err; };
struct huff { unsigned short count[16], sym[288]; };

static u32 getbits(struct in *s, u32 n)
{
	u32 v;

	while (s->bits < n) {
		if (s->p >= s->end) {
			s->err = 1;
			return 0;
		}
		s->hold |= (u64)*s->p++ << s->bits;
		s->bits += 8;
	}
	v = (u32)(s->hold & ((1ull << n) - 1));
	s->hold >>= n;
	s->bits -= n;
	return v;
}

static int decode(struct in *s, const struct huff *h)
{
	int code = 0, first = 0, index = 0, len;

	for (len = 1; len < 16; len++) {
		int count = h->count[len];

		code |= (int)getbits(s, 1);
		if (s->err)
			return -1;
		if (code - count < first)
			return h->sym[index + (code - first)];
		index += count;
		first = (first + count) << 1;
		code <<= 1;
	}
	return -1;
}

static int build(struct huff *h, const u8 *len, int n)
{
	unsigned short off[16];
	int i, left = 1;

	for (i = 0; i < 16; i++)
		h->count[i] = 0;
	for (i = 0; i < n; i++)
		h->count[len[i]]++;
	h->count[0] = 0;
	for (i = 1; i < 16; i++) {
		left = (left << 1) - h->count[i];
		if (left < 0)
			return -1;
	}
	off[1] = 0;
	for (i = 1; i < 15; i++)
		off[i + 1] = off[i] + h->count[i];
	for (i = 0; i < n; i++)
		if (len[i])
			h->sym[off[len[i]]++] = (unsigned short)i;
	return 0;
}

static const unsigned short lbase[29] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15,
	17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258 };
static const u8 lext[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
	3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };
static const unsigned short dbase[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33,
	49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097,
	6145, 8193, 12289, 16385, 24577 };
static const u8 dext[30] = { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
	7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13 };
static const u8 order[19] = { 16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3,
	13, 2, 14, 1, 15 };

static long inflate(struct in *s, u8 *out, u64 max)
{
	struct huff lh, dh;
	u8 len[320];
	u64 o = 0;
	u32 last;

	do {
		u32 type;
		int i;

		wdt_kick();
		last = getbits(s, 1);
		type = getbits(s, 2);
		if (s->err || type == 3)
			return -1;
		if (type == 0) {
			u32 n;

			getbits(s, s->bits & 7);
			n = getbits(s, 16);
			if ((n ^ 0xffff) != getbits(s, 16) || o + n > max)
				return -1;
			while (n--)
				out[o++] = (u8)getbits(s, 8);
			if (s->err)
				return -1;
			continue;
		}
		if (type == 1) {
			for (i = 0; i < 144; i++) len[i] = 8;
			for (; i < 256; i++) len[i] = 9;
			for (; i < 280; i++) len[i] = 7;
			for (; i < 288; i++) len[i] = 8;
			build(&lh, len, 288);
			for (i = 0; i < 30; i++) len[i] = 5;
			build(&dh, len, 30);
		} else {
			int nl = getbits(s, 5) + 257, nd = getbits(s, 5) + 1;
			int nc = getbits(s, 4) + 4;

			if (nl > 286 || nd > 30)
				return -1;
			for (i = 0; i < 19; i++) len[i] = 0;
			for (i = 0; i < nc; i++) len[order[i]] = (u8)getbits(s, 3);
			if (s->err || build(&lh, len, 19))
				return -1;
			for (i = 0; i < nl + nd;) {
				int sym = decode(s, &lh), prev = 0, rep;

				if (sym < 0)
					return -1;
				if (sym < 16) {
					len[i++] = (u8)sym;
					continue;
				}
				if (sym == 16) {
					if (!i)
						return -1;
					prev = len[i - 1];
					rep = 3 + getbits(s, 2);
				} else if (sym == 17) {
					rep = 3 + getbits(s, 3);
				} else {
					rep = 11 + getbits(s, 7);
				}
				if (i + rep > nl + nd)
					return -1;
				while (rep--)
					len[i++] = (u8)prev;
			}
			if (build(&lh, len, nl) || build(&dh, len + nl, nd))
				return -1;
		}
		for (;;) {
			int sym = decode(s, &lh);
			u32 n, d;

			if (sym < 0)
				return -1;
			if (sym < 256) {
				if (o >= max)
					return -1;
				out[o++] = (u8)sym;
				continue;
			}
			if (sym == 256)
				break;
			sym -= 257;
			if (sym >= 29)
				return -1;
			n = lbase[sym] + getbits(s, lext[sym]);
			sym = decode(s, &dh);
			if (sym < 0 || sym >= 30)
				return -1;
			d = dbase[sym] + getbits(s, dext[sym]);
			if (s->err || d > o || o + n > max)
				return -1;
			for (; n; n--, o++)
				out[o] = out[o - d];
		}
	} while (!last);
	return (long)o;
}

static u32 crc32(const u8 *p, u64 n)
{
	static u32 t[256];
	u32 c, i, k;

	for (i = 0; i < 256; i++) {
		for (c = i, k = 0; k < 8; k++)
			c = c & 1 ? 0xedb88320u ^ (c >> 1) : c >> 1;
		t[i] = c;
	}
	for (c = ~0u; n; n--)
		c = t[(c ^ *p++) & 255] ^ (c >> 8);
	return ~c;
}

static u32 le32(const u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

static void map2m(u32 start, u32 end)
{
	for (; start < end; start += 0x200000)
		l2[(start - 0x40000000u) >> 21] = start | 0x705;	/* AF, ISH, attr1 */
}

/* Returns the relocated dtb (caches still on), or 0 after painting an error. */
u64 stage64(const u8 *dtb)
{
	const u32 *hdr = (const u32 *)(unsigned long)PAYLOAD_BASE;
	const u8 *gz = (const u8 *)(unsigned long)PAYLOAD_COPY;
	u8 *out = (u8 *)(unsigned long)KERNEL_BASE;
	struct in s;
	u32 i, size, vram = 0;
	long n;

	fb = find_fb(dtb, &vram);
	wait_ms(LK32_DELAY_MS);
	fill(C_WHITE, C_WHITE);
	wait_ms(LK32_DELAY_MS);

	if (!fdt_ok(dtb) || hdr[0] != PAYLOAD_MAGIC || hdr[1] > 0xff0000)
		goto bad;
	size = hdr[1];

	/* The dtb may sit where the kernel goes: move it first, then the payload. */
	for (i = 0; i < (be32(dtb + 4) + 3) / 4; i++)
		((volatile u32 *)(unsigned long)DTB_COPY)[i] = ((const u32 *)dtb)[i];
	for (i = 0; i < (size + 7) / 8; i++)
		((volatile u64 *)(unsigned long)PAYLOAD_COPY)[i] =
			((const u64 *)(unsigned long)(PAYLOAD_BASE + 16))[i];

	for (i = 0; i < 512; i++)
		l1[i] = l2[i] = 0;
	l1[0] = 0x401;				/* 0-1 GiB: device */
	l1[1] = (u64)(unsigned long)l2 | 3;
	map2m(0x40000000, 0x41e00000);
	map2m(DTB_COPY, 0x47000000);
	flush_all_c();
	mmu_on((u64)(unsigned long)l1);

	if (gz[0] != 0x1f || gz[1] != 0x8b || gz[2] != 8 || gz[3])
		goto bad_cached;
	s.p = gz + 10;
	s.end = gz + size - 8;
	s.hold = 0;
	s.bits = 0;
	s.err = 0;
	n = inflate(&s, out, KERNEL_MAX);
	if (n < 64 || (u32)n != le32(gz + size - 4))
		goto bad_cached;
	wdt_kick();
	if (crc32(out, n) != le32(gz + size - 8) || le32(out + 56) != 0x644d5241)
		goto bad_cached;
	wdt_kick();
	return DTB_COPY;

bad_cached:
	asm volatile("svc #0");			/* vector paints with caches off */
bad:
	paint_error();
	return 0;
}

void stage64_done(void)
{
	fill(C_GREEN, C_GREEN);
	wait_ms(LK32_DELAY_MS);
	wdt_kick();
}
